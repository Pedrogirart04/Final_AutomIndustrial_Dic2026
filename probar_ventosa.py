"""
Prueba de la ventosa SIN mover el brazo (el robot tiene que estar en modo TCP).

  python probar_ventosa.py

Comandos:
  on / off            enciende / apaga la salida elegida
  tipo DOInstant      salida de la base          (tipo ToolDOInstant = extremo del brazo)
  n <número>          elige el número de salida (ej. n 2)
  barrer              prueba una por una DO 1-16 y ToolDO 1-2 (3 s cada una)
  estado              lee las salidas ToolDO 1-2 y DO elegida
  firma <Comando>     muestra qué argumentos pide (ej. firma SetSucker)
  cmd <Comando> ...   manda cualquier comando con números (ej. cmd SetToolPower 1)
  di                  lee las entradas y muestra cuáles cambiaron (para buscar un sensor de vacío)
  q                   salir (apaga la salida elegida)
"""
import inspect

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
    for tipo, rango in (("ToolDOInstant", range(1, 3)), ("DOInstant", range(1, 17))):
        for i in rango:
            try:
                print(f"\n>>> Probando {tipo} {i} ...")
                rb._cmd(tipo, i, 1, silencioso=True)
                time.sleep(3)
                r = input("    ¿Succiona? (s = sí / Enter = no): ").strip().lower()
                rb._cmd(tipo, i, 0, silencioso=True)
                if r == "s":
                    print(f'\n*** ENCONTRADA. En config.py:  DO_TIPO = "{tipo}"   DO_VENTOSA = {i} ***')
                    return tipo, i
            except RobotError as e:
                print(f"    [ERROR] {e}")
    print("\nNinguna salida encendió la ventosa. Probar:  cmd SetToolPower 1   y repetir 'barrer'.")


def main():
    print(__doc__)
    rb = Robot(dry_run=False)
    rb.conectar(habilitar=False)
    tipo, idx, previo = cfg.DO_TIPO, cfg.DO_VENTOSA, None
    try:
        while True:
            cmd = input(f"\n[{tipo} {idx}] > ").strip().split()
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
                    encontrada = barrer(rb)
                    if encontrada:
                        tipo, idx = encontrada
                elif cmd[0] == "estado":
                    for i in (1, 2):
                        print("  ToolDO", i, "->", rb._cmd("GetToolDO", i, silencioso=True))
                    if not tipo.startswith("Tool"):
                        print("  DO", idx, "->", rb._cmd("GetDO", idx, silencioso=True))
                elif cmd[0] == "firma" and len(cmd) > 1:
                    f = getattr(rb.r, cmd[1])
                    print(f"  {cmd[1]}{inspect.signature(f)}\n  {f.__doc__ or ''}")
                elif cmd[0] == "cmd" and len(cmd) > 1:
                    print("  respuesta:", getattr(rb.r, cmd[1])(*[int(a) for a in cmd[2:]]))
                elif cmd[0] == "di":
                    est = leer_todo(rb)
                    print("  entradas en 1:", [k for k, v in est.items() if v == 1] or "ninguna")
                    if previo is not None:
                        cambios = [f"{k}: {previo[k]}->{v}" for k, v in est.items() if k in previo and previo[k] != v]
                        print("  CAMBIARON desde la lectura anterior:", cambios or "nada")
                    previo = est
                elif cmd[0] == "q":
                    break
            except Exception as e:
                print(f"  [ERROR] {e}")
    finally:
        try:
            rb._cmd(tipo, idx, 0)
        except Exception:
            pass
        rb.r.Disconnect()


if __name__ == "__main__":
    main()
