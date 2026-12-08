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
        self.en_reposo = False
        self._vent_on = False     # estado de la ventosa
        self._retener = False     # tras un error con la ventosa prendida: no apagarla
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
        if self._retener:
            print("[ATENCIÓN] La ventosa quedó PRENDIDA. Con el brazo quieto, sostener el disco por debajo y "
                  "apagarla con probar_ventosa.py o DobotStudio.")
        else:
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
        """Ante un error: sube a Z segura SIN soltar lo que tenga. Nunca lanza excepciones."""
        print("[EMERGENCIA] subiendo a Z segura")
        self._retener = self._vent_on
        try:
            if not self.dry:
                self.pose = None          # leer dónde está de verdad (el movimiento pudo quedar a medias)
            p = self._pose_actual()
            if p is not None:
                self._cmd("SpeedFactor", cfg.SPEED_FINO)
                self.mov_l(p[0], p[1], cfg.Z_SEGURA)
        except Exception as e:
            print(f"[EMERGENCIA] no pude subir: {e}")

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

    def _pose_str(self, x, y, z):
        rx, ry, rz = cfg.ORIENTACION
        return "pose={%.1f,%.1f,%.1f,%.1f,%.1f,%.1f}" % (x, y, z, rx, ry, rz)

    @staticmethod
    def _z_real(z):
        """--aire: sube los puntos bajos, sin pasar nunca de la altura segura."""
        return min(z + getattr(cfg, "Z_OFFSET_AIRE", 0.0), max(z, cfg.Z_SEGURA))

    def _mover(self, comando, x, y, z):
        zr = self._z_real(z)
        self._cmd(comando, self._pose_str(x, y, zr))
        self._esperar(xyz=(x, y, zr))
        self.pose, self.en_reposo = (x, y, z), False

    def mov_l(self, x, y, z):
        self._mover("MovL", x, y, z)

    def mov_j(self, x, y, z):
        self._mover("MovJ", x, y, z)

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

    @staticmethod
    def ruta(a, b):
        """Puntos (x, y) para ir de a hasta b. Si la recta pasa a menos de R_MIN del eje de la base, la rodea."""
        dx, dy = b[0] - a[0], b[1] - a[1]
        largo2 = dx * dx + dy * dy
        t = 0.0 if largo2 == 0 else max(0.0, min(1.0, -(a[0] * dx + a[1] * dy) / largo2))
        if math.hypot(a[0] + t * dx, a[1] + t * dy) >= cfg.R_MIN - 2:
            return [(b[0], b[1])]
        ra, rb = max(math.hypot(a[0], a[1]), cfg.R_MIN), max(math.hypot(b[0], b[1]), cfg.R_MIN)
        ta = math.atan2(a[1], a[0])
        giro = (math.atan2(b[1], b[0]) - ta + math.pi) % (2 * math.pi) - math.pi
        n = max(1, math.ceil(abs(giro) / math.radians(20)))
        pts = [((ra + (rb - ra) * i / n) * math.cos(ta + giro * i / n),
                (ra + (rb - ra) * i / n) * math.sin(ta + giro * i / n)) for i in range(1, n)]
        return pts + [(b[0], b[1])]

    def _transito(self, x, y):
        """Sube vertical a Z segura (si hace falta) y se desplaza por arriba hasta sobre (x, y)."""
        p = None if self.en_reposo else self._pose_actual()
        if p is None:                      # desde reposo (en alto): articular, una línea recta puede fallar
            self.mov_j(x, y, cfg.Z_SEGURA)
            return
        if p[2] < cfg.Z_SEGURA - 0.5:
            self.mov_l(p[0], p[1], cfg.Z_SEGURA)
        for px, py in self.ruta(p[:2], (x, y)):
            self.mov_l(px, py, cfg.Z_SEGURA)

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
            if self._vent_on and (self._agarre_sim or self.pose is not None):
                self._agarre_sim = True
                return True
            return False
        rsp = self._cmd(cfg.DI_TIPO, cfg.DI_VACIO)
        return int(self._numeros(rsp, "DI")[0]) == cfg.VALOR_VACIO_OK

    # -------------------------------------------------------------- pick & place
    def pick(self, x, y, altura):
        """
        Agarra el disco de altura `altura` centrado en (x, y).
        Devuelve True = agarró, False = no agarró, None = sin sensor (no se sabe).
        """
        if not self.alcanzable(x, y):
            raise RobotError(f"Punto fuera de alcance ({x:.0f}, {y:.0f})")
        z = cfg.Z_MESA + altura + cfg.CONTACTO_EXTRA_MM
        self.ventosa(False)
        self._transito(x, y)
        self.mov_l(x, y, z + cfg.Z_APROX_MM)
        self._cmd("SpeedFactor", cfg.SPEED_FINO)
        self.mov_l(x, y, z)
        self.ventosa(True)
        time.sleep(cfg.T_AGARRE)
        ok = self.ventosa_ok()
        bajada = 0.0
        while ok is False and bajada < cfg.BUSQUEDA_MM:      # con sensor: buscar un poco más abajo
            bajada += cfg.PASO_BUSQUEDA_MM
            self.mov_l(x, y, z - bajada)
            time.sleep(cfg.T_AGARRE)
            ok = self.ventosa_ok()
        self.mov_l(x, y, z + cfg.Z_APROX_MM)
        self._cmd("SpeedFactor", cfg.SPEED_FACTOR)
        self.mov_l(x, y, cfg.Z_SEGURA)
        if ok and self.ventosa_ok() is False:                # ¿se soltó al subir?
            ok = False
        if ok is False:
            self.ventosa(False)
        return ok

    def place(self, x, y, altura_pila, altura):
        """Apoya el disco (altura mm) sobre una pila de altura_pila mm."""
        z = cfg.Z_MESA + altura_pila + altura + cfg.MARGEN_SOLTAR_MM
        self._transito(x, y)
        self.mov_l(x, y, z + cfg.Z_APROX_MM)
        self._cmd("SpeedFactor", cfg.SPEED_FINO)
        self.mov_l(x, y, z)
        self.ventosa(False)
        time.sleep(cfg.T_SOLTAR)
        self.mov_l(x, y, z + cfg.Z_APROX_MM)
        self._cmd("SpeedFactor", cfg.SPEED_FACTOR)
        self.mov_l(x, y, cfg.Z_SEGURA)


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
