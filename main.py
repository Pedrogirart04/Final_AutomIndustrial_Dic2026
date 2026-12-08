"""
Pick & place de discos con apilado.

Uso:
  python main.py --foto foto.jpg          # simulación (DRY_RUN): usa siempre esa foto
  python main.py                          # DRY_RUN con la cámara
  python main.py --real --aire 100        # mueve el robot sin tocar nada
  python main.py --real                   # corrida real (exige CONFIG_VERIFICADA=True)
"""
import argparse
import math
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


def detectar(tag, calib, pila=None, elegido=None):
    """Foto -> (discos, obstáculos). Guarda original y anotada en CARPETA_SALIDA."""
    img = obtener_foto()
    os.makedirs(cfg.CARPETA_SALIDA, exist_ok=True)
    base = os.path.join(cfg.CARPETA_SALIDA, time.strftime("%Y%m%d_%H%M%S") + "_" + tag)
    cv2.imwrite(base + "_orig.jpg", img)
    tabla, discos, obstaculos = vision.procesar(img, calib, pila)
    vision.anotar(img, tabla, discos, obstaculos, base + "_anot.jpg", elegido)
    print(f"[VISION:{tag}] {len(discos)} discos, {len(obstaculos)} obstáculos")
    print(vision.describir(discos, obstaculos))
    return discos, obstaculos


def filtrar_alcanzables(robot, cand):
    ok = []
    for d in cand:
        if robot.alcanzable(d["x_r"], d["y_r"]):
            ok.append(d)
        else:
            print(f"[AVISO] disco en ({d['x_r']:.0f}, {d['y_r']:.0f}) fuera de alcance: se omite")
    return ok


def sigue_ahi(d, discos):
    return any(o["diam"] == d["diam"] and math.hypot(o["x_r"] - d["x_r"], o["y_r"] - d["y_r"]) < 25 for o in discos)


def correr(calib):
    robot = Robot()
    pila, intentos, altura_pila = 0, 0, 0.0

    with robot:
        robot.ir_a_reposo()
        discos, obstaculos = detectar("inicial", calib)
        cand = filtrar_alcanzables(robot, vision.candidatos(discos))
        if not cand:
            print("[FIN] no hay ningún disco para levantar.")
            return
        if len(cand) < cfg.MAX_DISCOS:
            print(f"[AVISO] hay {len(cand)} discos utilizables (máximo configurado {cfg.MAX_DISCOS}).")
        n, lugar, cfg.PILA_XY = vision.elegir_pila(cand[0], discos, obstaculos, calib["A"])
        print(f"[TAREA] torre en T{n + 1}: col {lugar[0] / 10:.1f} fila {lugar[1] / 10:.1f}, "
              f"robot=({cfg.PILA_XY[0]:.0f}, {cfg.PILA_XY[1]:.0f})")

        while pila < cfg.MAX_DISCOS and cand:
            d = cand[0]
            if pila and any(vision.distancia(o, lugar) < 60 + cfg.DIST_OBSTACULO_MM for o in obstaculos):
                raise RobotError("Apareció un obstáculo junto a la torre.")
            print(f"[TAREA] disco Ø{d['diam']:.0f} en ({d['x_r']:.1f}, {d['y_r']:.1f}); torre={altura_pila:.0f} mm")
            ok = robot.pick(d["x_r"], d["y_r"], d["altura"])
            if ok is not False:
                robot.place(cfg.PILA_XY[0], cfg.PILA_XY[1], altura_pila, d["altura"])
            robot.ir_a_reposo()
            if cfg.FOTO_CADA_PICK:
                hay_torre = pila > 0 or ok is not False
                discos, obstaculos = detectar(f"pila{pila}", calib, lugar if hay_torre else None, n)
                # si el disco ya estaba sobre el lugar de la torre, la foto no puede distinguirlo
                lejos = math.hypot(d["p"][0] - lugar[0], d["p"][1] - lugar[1]) >= cfg.PILA_RADIO_MM
                if ok is None and cfg.VERIFICAR_CON_FOTO and lejos and sigue_ahi(d, discos):
                    ok = False
            if ok is False:
                intentos += 1
                print(f"[AVISO] agarre fallido (intento {intentos}/{cfg.MAX_REINTENTOS})")
                if intentos >= cfg.MAX_REINTENTOS:
                    raise RobotError("Demasiados agarres fallidos seguidos.")
                time.sleep(cfg.ESPERA_REINTENTO_S)
            else:
                altura_pila += d["altura"]
                pila += 1
                intentos = 0
            if cfg.FOTO_CADA_PICK:
                cand = filtrar_alcanzables(robot, vision.candidatos(discos))
            elif ok is not False:
                cand = cand[1:]

        quedan = [d for d in discos if not d["confiable"]]
        print(f"[FIN] discos apilados: {pila}. Discos sin levantar por obstáculos: {len(quedan)}.")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--foto", help="usar siempre esta foto (pruebas)")
    ap.add_argument("--real", action="store_true", help="enviar comandos al robot")
    ap.add_argument("--aire", type=float, metavar="MM", help="PRUEBA SEGURA: los puntos bajos se suben MM "
                    "milímetros (ej. 100), sin tocar discos ni mesa; no usa el sensor de vacío")
    ap.add_argument("--calibracion", help="archivo de calibración distinto del de config (pruebas)")
    args = ap.parse_args()
    if args.aire:
        cfg.Z_OFFSET_AIRE, cfg.DI_VACIO, cfg.VERIFICAR_CON_FOTO = args.aire, None, False
        cfg.FOTO_CADA_PICK = False
        print(f"[PRUEBA EN EL AIRE] puntos bajos {args.aire:.0f} mm más arriba; no se toca nada.")
    if args.foto:
        cfg.ARCHIVO_FOTO, cfg.FUENTE_FOTO, cfg.FOTO_CADA_PICK = args.foto, "archivo", False
    if args.real:
        cfg.DRY_RUN = False
    try:
        calib = vision.cargar_calibracion(args.calibracion)
        cfg.aplicar_calibracion(calib["z_mesa"])
        cfg.validar_config(real=args.real)
        correr(calib)
    except (ValueError, vision.VisionError, RobotError) as e:
        print(f"\n[ABORTADO] {e}")
        raise SystemExit(1)
    except Exception:
        traceback.print_exc()
        raise SystemExit(1)
