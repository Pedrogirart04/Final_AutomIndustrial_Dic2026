"""
Prueba de la ventosa SIN mover el brazo (el robot tiene que estar en modo TCP).

  python probar_ventosa.py

Comandos:
  on / off        enciende / apaga la salida de la ventosa
  tipo DO|ToolDO  elige la salida: DO (controlador) o ToolDO (extremo del brazo)
  n <número>      elige el número de salida (ej. n 2)
  barrer          prueba AUTOMÁTICAMENTE todas las salidas (DO 1-8 y ToolDO 1-2), una por una, 3 s cada una
  di              lee TODAS las entradas (DI 1-16 y ToolDI 1-2) y muestra cuáles CAMBIARON desde la última lectura
  q               salir (apaga la ventosa)

Para encontrar el sensor de vacío: encendé la ventosa, hacé 'di' con la ventosa libre en el aire,
después apoyala sobre una caja (que haga vacío) y hacé 'di' otra vez: la entrada que cambió es el sensor.
"""
import config as cfg
from robot import Robot, RobotError


def leer_todo(rb):
    est = {}
    for tipo, rango in (("DI", range(1, 17)), ("ToolDI", range(1, 3))):
        for i in rango:
            try:
                est[f"{tipo}{i}"] = int(rb._numeros(rb._cmd(tipo, i, silencioso=True), tipo)[0])
            except Exception:
                pass
    return est


def barrer(rb):
    """Enciende cada salida 3 s y pregunta si la ventosa succionó."""
    import time
    print("Mirá/sentí la ventosa. Se prueba cada salida 3 segundos. Respondé 's' si succiona, Enter si no.")
    for tipo, rango in (("DO", range(1, 9)), ("ToolDO", range(1, 3))):
        for i in rango:
            try:
                print(f"\n>>> Probando {tipo} {i} ...")
                rb._cmd(tipo, i, 1, silencioso=True)
                time.sleep(3)
                r = input("    ¿Succiona? (s = sí / Enter = no): ").strip().lower()
                rb._cmd(tipo, i, 0, silencioso=True)
                if r == "s":
                    print(f"\n*** ENCONTRADA: la ventosa se enciende con  {tipo} {i}  ***")
                    return tipo, i
            except RobotError as e:
                print(f"    [ERROR] {e}")
    print("\nNinguna salida encendió la ventosa.")


def main():
    print(__doc__)
    rb = Robot(dry_run=False)
    rb.conectar(habilitar=False)
    tipo, idx, previo = cfg.DO_TIPO, cfg.DO_VENTOSA, None
    try:
        while True:
            cmd = input(f"\n[{tipo} {idx}] on/off/tipo/n/di/q > ").strip().split()
            if not cmd:
                continue
            try:
                if cmd[0] == "on":
                    rb._cmd(tipo, idx, 1)
                elif cmd[0] == "off":
                    rb._cmd(tipo, idx, 0)
                elif cmd[0] == "tipo" and len(cmd) > 1:
                    tipo = cmd[1]
                elif cmd[0] == "n" and len(cmd) > 1:
                    idx = int(cmd[1])
                elif cmd[0] == "barrer":
                    barrer(rb)
                elif cmd[0] == "di":
                    est = leer_todo(rb)
                    print("  entradas en 1:", [k for k, v in est.items() if v == 1] or "ninguna")
                    if previo is not None:
                        cambios = [f"{k}: {previo[k]}->{v}" for k, v in est.items() if k in previo and previo[k] != v]
                        print("  CAMBIARON desde la lectura anterior:", cambios or "nada")
                    previo = est
                elif cmd[0] == "q":
                    break
            except (RobotError, ValueError) as e:
                print(f"  [ERROR] {e}")
    finally:
        try:
            rb._cmd(tipo, idx, 0)
        except Exception:
            pass
        rb.r.Disconnect()


if __name__ == "__main__":
    main()
