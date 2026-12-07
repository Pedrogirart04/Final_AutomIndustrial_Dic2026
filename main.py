"""
Pick & place de bloques con apilado.

Uso:
  python main.py --foto foto.jpg          # simulación (DRY_RUN): usa siempre esa foto
  python main.py                          # DRY_RUN, pide la foto (o usa la cámara según FUENTE_FOTO)
  python main.py --real                   # manda comandos al robot (exige CONFIG_VERIFICADA=True)
"""
import argparse
import os
import time
import traceback

import cv2

import config as cfg
import vision
from robot import Robot, RobotError


def obtener_foto():
    if cfg.FUENTE_FOTO == "camara" and not cfg.ARCHIVO_FOTO:
        from camara import capturar
        return capturar()
    ruta = cfg.ARCHIVO_FOTO or input("Ruta de la foto de la mesa: ").strip().strip('"')
    img = cv2.imread(ruta)
    if img is None:
        raise vision.VisionError(f"No pude abrir la imagen: {ruta}")
    return img


def detectar(tag):
    """Foto -> bloques. Guarda original y anotada en CARPETA_SALIDA."""
    img = obtener_foto()
    os.makedirs(cfg.CARPETA_SALIDA, exist_ok=True)
    base = os.path.join(cfg.CARPETA_SALIDA, time.strftime("%Y%m%d_%H%M%S") + "_" + tag)
    cv2.imwrite(base + "_orig.jpg", img)
    info, bloques = vision.procesar(img, cfg.HOMOGRAFIA_ARCHIVO)
    vision.anotar(img, bloques, base + "_anot.jpg")
    print(f"[VISION:{tag}] homografía de {info['n']} puntos, error máx. {info['residuo_max']:.2f} mm, "
          f"{len(bloques)} manchas")
    for n, b in enumerate(bloques):
        estado = "PILA" if b["en_pila"] else ("ok" if b["confiable"] else "DUDOSO: " + b["motivo"])
        print(f"   bloque {n}: robot=({b['x_r']:.1f}, {b['y_r']:.1f}) ang={b['ang_r']:.0f} "
              f"tam≈{b['tam_mm'][0]:.0f}x{b['tam_mm'][1]:.0f} mm (área {b['area_mm2']:.0f}) -> {estado}")
    return bloques


def filtrar_alcanzables(robot, cand):
    ok = []
    for b in cand:
        if robot.alcanzable(b["x_r"], b["y_r"]):
            ok.append(b)
        else:
            print(f"[AVISO] bloque en ({b['x_r']:.0f}, {b['y_r']:.0f}) fuera de alcance: se omite")
    return ok


def correr():
    robot = Robot()
    objetivo = None if cfg.AUTO_APILAR else cfg.N_BLOQUES
    tope = cfg.MAX_BLOQUES_AUTO if cfg.AUTO_APILAR else cfg.N_BLOQUES
    pila, intentos, altura_pila = 0, 0, 0.0

    with robot:
        robot.ir_a_reposo()
        bloques = detectar("inicial")
        cand = filtrar_alcanzables(robot, vision.candidatos(bloques))
        if objetivo is not None and len(cand) < objetivo:
            print(f"[AVISO] pediste {objetivo} bloques y solo hay {len(cand)} utilizables: sigo con esos.")

        while pila < tope and cand:
            b = cand[0]
            if altura_pila + 2 * cfg.ALTURA_MAX_CAJA + 20 > cfg.Z_SEGURA - cfg.Z_MESA:
                raise RobotError(f"La pila ({altura_pila:.0f} mm) más una caja en mano no entra bajo Z_SEGURA="
                                 f"{cfg.Z_SEGURA}. Subir Z_SEGURA o apilar menos.")
            print(f"[TAREA] pila={pila} (altura {altura_pila:.0f} mm) -> pick en ({b['x_r']:.1f}, {b['y_r']:.1f}) "
                  f"ang {b['ang_r']:.0f}")
            ok, altura = robot.pick(b["x_r"], b["y_r"], b["ang_r"])
            if ok is False:
                intentos += 1
                print(f"[AVISO] agarre fallido (intento {intentos}/{cfg.MAX_REINTENTOS})")
                if intentos >= cfg.MAX_REINTENTOS:
                    raise RobotError("Demasiados agarres fallidos seguidos.")
                robot.ir_a_reposo()
                time.sleep(cfg.ESPERA_REINTENTO_S)
                bloques = detectar(f"reintento{intentos}")
                cand = filtrar_alcanzables(robot, vision.candidatos(bloques))
                continue
            if ok is None:
                print("[AVISO] sin sensor de vacío: no se verificó el agarre.")
            robot.place(cfg.PILA_XY[0], cfg.PILA_XY[1], altura_pila, altura)
            altura_pila += altura
            pila += 1
            intentos = 0
            robot.ir_a_reposo()
            if cfg.FOTO_CADA_PICK and pila < tope:
                bloques = detectar(f"pila{pila}")
                cand = filtrar_alcanzables(robot, vision.candidatos(bloques))
            else:
                cand = cand[1:]

        robot.ir_a_reposo()
        bloques = detectar("final")
        dudosos = [b for b in bloques if not b["confiable"] and not b["en_pila"]]
        print(f"[FIN] bloques apilados: {pila}. Restan {len(dudosos)} no confiables (revisar a mano).")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--foto", help="usar siempre esta foto (pruebas)")
    ap.add_argument("--real", action="store_true", help="enviar comandos al robot")
    ap.add_argument("--aire", type=float, metavar="MM", help="PRUEBA SEGURA: todos los movimientos MM milímetros más "
                    "arriba (ej. 100), sin tocar cajas ni mesa; no usa el sensor de vacío")
    ap.add_argument("--homografia", help="archivo de homografía distinto del de config (pruebas)")
    args = ap.parse_args()
    if args.aire:
        cfg.Z_OFFSET_AIRE, cfg.DI_VACIO = args.aire, None
        print(f"[PRUEBA EN EL AIRE] todos los movimientos {args.aire:.0f} mm más arriba; no se toca nada.")
    if args.homografia:
        cfg.HOMOGRAFIA_ARCHIVO = args.homografia
    if args.foto:
        cfg.ARCHIVO_FOTO, cfg.FUENTE_FOTO, cfg.FOTO_CADA_PICK = args.foto, "archivo", False
    if args.real:
        cfg.DRY_RUN = False
    try:
        cfg.validar_config(real=args.real)
        correr()
    except (ValueError, vision.VisionError, RobotError) as e:
        print(f"\n[ABORTADO] {e}")
        raise SystemExit(1)
    except Exception:
        traceback.print_exc()
        raise SystemExit(1)
