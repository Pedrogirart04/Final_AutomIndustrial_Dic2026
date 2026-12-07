"""
Control del Dobot Magician E6 con DobotTCP.
Con DRY_RUN=True no se envía nada al robot: solo se imprimen los comandos.

Utilidades de taller:
  python robot.py --api    lista los métodos disponibles en DobotTCP (verificar Sync, GetPose, DI, ToolDO...)
  python robot.py --pose   lee e imprime la pose del robot cada vez que apretás Enter (sin habilitarlo,
                           para medir referencias moviendo el brazo desde DobotStudio Pro)
"""
import math
import re
import sys
import time

import config as cfg


class RobotError(Exception):
    pass


class Robot:
    def __init__(self, dry_run=None):
        self.dry = cfg.DRY_RUN if dry_run is None else dry_run
        self.r = None
        self.pose = None      # (x, y, z) del último movimiento; None = desconocida
        self.rz = 0.0
        self.en_reposo = False
        self._vent_on = False     # estado de la ventosa (para el sensor simulado)
        self._agarre_sim = False
        self._fallas_sim = cfg.SIM_FALLAS_VENTOSA

    def __enter__(self):
        self.conectar()
        return self

    def __exit__(self, *exc):
        if exc[0] is not None:
            self.emergencia()
        self.desconectar()
        return False

    # -------------------------------------------------------------- bajo nivel
    def _cmd(self, nombre, *args, silencioso=False):
        """Ejecuta un comando de DobotTCP revisando el código de error (como check() del profe)."""
        if self.dry:
            print(f"[DRY]   {nombre}{args}")
            return "0"
        err, rsp, _ = getattr(self.r, nombre)(*args)
        if not silencioso:
            print(f"[ROBOT] {nombre}{args} err={err} rsp={rsp}")
        if not self._exito(err):
            raise RobotError(f"{nombre}{args} devolvió err={err} rsp={rsp}")
        return rsp

    @staticmethod
    def _exito(err):
        """DobotTCP devuelve 'No error: The command has been delivered successfully' (o '0') si salió bien."""
        e = str(err).strip().lower()
        return e in ("0", "") or e.startswith("no error")

    @staticmethod
    def _numeros(rsp, nombre=""):
        """Extrae los números de una respuesta, con o sin llaves: '{1,2,3}' o '1,2,3'."""
        m = re.search(r"\{([^}]*)\}", str(rsp))
        txt = m.group(1) if m else str(rsp)
        try:
            return [float(v) for v in txt.strip().strip(";").split(",")]
        except ValueError:
            raise RobotError(f"No pude interpretar la respuesta de {nombre}: {rsp!r}")

    def _leer(self, nombre):
        """GetPose / GetAngle -> lista de floats (sin imprimir, se usa en la espera)."""
        return self._numeros(self._cmd(nombre, silencioso=True), nombre)

    def _esperar(self, xyz=None, joints=None):
        """
        DobotTCP no tiene Sync(): los movimientos se encolan y el comando vuelve enseguida.
        Esperamos leyendo la pose (xyz) o los ángulos (joints) hasta llegar al destino y quedar quietos.
        """
        if self.dry:
            return
        if xyz is None and joints is None:
            time.sleep(3.0)
            return
        t0, ok_seguidos = time.time(), 0
        while time.time() - t0 < cfg.TIMEOUT_MOV_S:
            time.sleep(0.15)
            if xyz is not None:
                p = self._leer("GetPose")
                err = max(abs(p[i] - xyz[i]) for i in range(3)) - cfg.TOL_POS_MM
            else:
                a = self._leer("GetAngle")
                err = max(abs(a[i] - joints[i]) for i in range(6)) - cfg.TOL_ANG_DEG
            ok_seguidos = ok_seguidos + 1 if err <= 0 else 0
            if ok_seguidos >= 2:
                return
        raise RobotError(f"El movimiento no terminó en {cfg.TIMEOUT_MOV_S:.0f} s "
                         f"(destino {xyz or joints}). ¿Alarma, colisión o punto inalcanzable?")

    def conectar(self, habilitar=True):
        if self.dry:
            print("[DRY]   Connect / ClearError / EnableRobot")
            return
        from DobotTCP import Dobot
        for intento in (1, 2):
            try:
                self.r = Dobot(ip=cfg.ROBOT_IP, port=cfg.PORT)
                self.r.Connect()
                break
            except Exception as e:
                if intento == 2:
                    raise RobotError(f"No pude conectar con {cfg.ROBOT_IP}:{cfg.PORT}: {e}")
                time.sleep(1)
        if habilitar:
            self._cmd("ClearError")
            self._cmd("EnableRobot")
            time.sleep(2)
            self._cmd("SpeedFactor", cfg.SPEED_FACTOR)

    def desconectar(self):
        for f in (lambda: self.ventosa(False), lambda: self._cmd("DisableRobot")):
            try:
                f()
            except Exception as e:
                print(f"[aviso] al desconectar: {e}")
        if not self.dry and self.r is not None:
            try:
                self.r.Disconnect()
            except Exception:
                pass

    def emergencia(self):
        """Ante un error: sube a Z segura y apaga la ventosa. Nunca lanza excepciones."""
        print("[EMERGENCIA] subiendo a Z segura y apagando ventosa")
        try:
            p = self._pose_actual()
            if p is not None:
                self._cmd("SpeedFactor", cfg.SPEED_FINO)
                self.mov_l(p[0], p[1], cfg.Z_SEGURA)
        except Exception as e:
            print(f"[EMERGENCIA] no pude subir: {e}")
        try:
            self.ventosa(False)
        except Exception as e:
            print(f"[EMERGENCIA] no pude apagar la ventosa: {e}")

    # -------------------------------------------------------------- lectura
    def obtener_pose(self):
        """Pose cartesiana real (x, y, z, rx, ry, rz) leída del robot."""
        return tuple(self._numeros(self._cmd("GetPose"), "GetPose"))

    def _pose_actual(self):
        if self.pose is not None:
            return self.pose
        if self.dry or self.r is None:
            return None
        p = self.obtener_pose()[:3]
        return (p[0], p[1], p[2] - getattr(cfg, "Z_OFFSET_AIRE", 0.0))

    # -------------------------------------------------------------- movimientos
    def alcanzable(self, x, y):
        return cfg.R_MIN <= math.hypot(x, y) <= cfg.R_MAX

    def _pose_str(self, x, y, z, rz):
        rx, ry, rz0 = cfg.ORIENTACION
        return "pose={%.1f,%.1f,%.1f,%.1f,%.1f,%.1f}" % (x, y, z, rx, ry, rz0 + cfg.SIGNO_RZ * rz)

    def mov_l(self, x, y, z, rz=None):
        rz = self.rz if rz is None else rz
        zr = z + getattr(cfg, "Z_OFFSET_AIRE", 0.0)
        self._cmd("MovL", self._pose_str(x, y, zr, rz))
        self._esperar(xyz=(x, y, zr))
        self.pose, self.rz, self.en_reposo = (x, y, z), rz, False

    def mov_j(self, x, y, z, rz=None):
        rz = self.rz if rz is None else rz
        zr = z + getattr(cfg, "Z_OFFSET_AIRE", 0.0)
        self._cmd("MovJ", self._pose_str(x, y, zr, rz))
        self._esperar(xyz=(x, y, zr))
        self.pose, self.rz, self.en_reposo = (x, y, z), rz, False

    def ir_a_reposo(self):
        """Posición de reposo (en ángulos), fuera del campo de la cámara. Antes sube a Z segura."""
        if self.en_reposo:
            return
        p = self._pose_actual()
        if p is not None and p[2] < cfg.Z_SEGURA - 0.5:
            self.mov_l(p[0], p[1], cfg.Z_SEGURA)
        self._cmd("MovJ", "joint={%s}" % ",".join(f"{a:.1f}" for a in cfg.REPOSO_JOINTS))
        self._esperar(joints=cfg.REPOSO_JOINTS)
        self.pose, self.en_reposo = None, True   # la pose real se lee del robot cuando haga falta

    def _transito(self, x, y, rz):
        """Sube vertical a Z segura (si hace falta) y se desplaza por arriba hasta sobre (x, y)."""
        p = self._pose_actual()
        if p is not None and p[2] < cfg.Z_SEGURA - 0.5:
            self.mov_l(p[0], p[1], cfg.Z_SEGURA)
        if p is None:
            self.mov_j(x, y, cfg.Z_SEGURA, rz)   # desde reposo (todo en alto)
        else:
            self.mov_l(x, y, cfg.Z_SEGURA, rz)

    # -------------------------------------------------------------- ventosa
    def ventosa(self, on):
        self._cmd(cfg.DO_TIPO, cfg.DO_VENTOSA, 1 if on else 0)
        self._vent_on = on
        if not on:
            self._agarre_sim = False

    def ventosa_ok(self):
        """True = hay agarre, False = no hay, None = no se puede saber (sin sensor)."""
        if self.dry and self._fallas_sim > 0:
            self._fallas_sim -= 1
            print("[DRY]   (simulando falla de agarre)")
            return False
        if cfg.DI_VACIO is None:
            return None
        if self.dry:   # simulación: hay agarre desde que la ventosa encendida llega a la cara superior, y se mantiene
            if self._vent_on and (self._agarre_sim or (self.pose is not None
                                                       and self.pose[2] <= cfg.Z_MESA + cfg.SIM_ALTURA_CAJA + 0.1)):
                self._agarre_sim = True
                return True
            return False
        rsp = self._cmd(cfg.DI_TIPO, cfg.DI_VACIO)
        return int(self._numeros(rsp, "DI")[0]) == cfg.VALOR_VACIO_OK

    # -------------------------------------------------------------- pick & place
    def pick(self, x, y, rz):
        """
        Agarra la caja que está en (x, y) SIN conocer su altura. Devuelve (ok, altura_mm):
          - Con sensor de vacío (cfg.DI_VACIO): baja de a PASO_BUSQUEDA_MM con la ventosa encendida hasta que
            el sensor confirma el agarre. Esa Z es la cara superior: altura = Z - Z_MESA.
          - Sin sensor: baja hasta cfg.ALTURA_FIJA y devuelve ok=None (no se pudo verificar).
        ok: True = agarró, False = no agarró, None = no verificable.
        """
        if not self.alcanzable(x, y):
            raise RobotError(f"Punto fuera de alcance ({x:.0f}, {y:.0f})")
        self.ventosa(False)
        self._transito(x, y, rz)
        z_busq = cfg.Z_MESA + cfg.ALTURA_MAX_CAJA + cfg.CONTACTO_EXTRA_MM + 3.0   # justo sobre la caja más alta posible
        self.mov_l(x, y, z_busq + cfg.Z_APROX_MM, rz)
        self._cmd("SpeedFactor", cfg.SPEED_FINO)

        if cfg.DI_VACIO is None:                       # sin sensor: altura fija
            altura = cfg.ALTURA_FIJA
            z = cfg.Z_MESA + altura + cfg.CONTACTO_EXTRA_MM
            self.mov_l(x, y, z, rz)
            self.ventosa(True)
            time.sleep(cfg.T_AGARRE)
            ok = None
        else:                                          # con sensor: buscar el contacto bajando de a poco
            self.ventosa(True)
            z, z_min, ok, altura = z_busq, cfg.Z_MESA + cfg.ALTURA_MIN_CAJA, False, None
            while z >= z_min:
                self.mov_l(x, y, z, rz)
                time.sleep(0.15)
                if self.ventosa_ok():
                    time.sleep(cfg.T_AGARRE)           # ¿se sostiene el vacío?
                    if self.ventosa_ok():
                        ok, altura = True, z - cfg.Z_MESA - cfg.CONTACTO_EXTRA_MM
                        print(f"[PICK] contacto a Z={z:.1f} -> altura de la caja ≈ {altura:.1f} mm")
                        break
                z -= cfg.PASO_BUSQUEDA_MM
            if not ok:
                print(f"[PICK] sin contacto hasta Z={z_min:.0f}: no hay caja o el vacío no se hace")

        self.mov_l(x, y, (z if ok is not False else z_busq) + cfg.Z_APROX_MM, rz)
        self._cmd("SpeedFactor", cfg.SPEED_FACTOR)
        self.mov_l(x, y, cfg.Z_SEGURA, rz)
        if ok and self.ventosa_ok() is False:          # ¿se soltó al subir?
            ok = False
        if ok is False:
            self.ventosa(False)
        return ok, altura

    def place(self, x, y, altura_pila, altura_caja):
        """Apoya la caja (altura_caja mm) sobre una pila de altura_pila mm. Gira a rz=0 (alinea la pila)."""
        zr = cfg.Z_MESA + altura_pila + altura_caja + cfg.MARGEN_SOLTAR_MM
        self._transito(x, y, 0.0)
        self.mov_l(x, y, zr + cfg.Z_APROX_MM, 0.0)
        self._cmd("SpeedFactor", cfg.SPEED_FINO)
        self.mov_l(x, y, zr, 0.0)
        self.ventosa(False)
        time.sleep(cfg.T_SOLTAR)
        self.mov_l(x, y, zr + cfg.Z_APROX_MM, 0.0)
        self._cmd("SpeedFactor", cfg.SPEED_FACTOR)
        self.mov_l(x, y, cfg.Z_SEGURA, 0.0)


if __name__ == "__main__":
    if "--api" in sys.argv:
        from DobotTCP import Dobot
        print([m for m in dir(Dobot) if not m.startswith("_")])
    elif "--pose" in sys.argv:
        rb = Robot(dry_run=False)
        rb.conectar(habilitar=False)
        try:
            while input("Enter = leer pose (q = salir): ").strip().lower() != "q":
                print("x, y, z, rx, ry, rz =", rb.obtener_pose())
        finally:
            rb.r.Disconnect()
    else:
        print(__doc__)
