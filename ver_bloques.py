"""
Muestra qué ve la cámara: cada disco, su posición y diámetro. NO mueve el robot.

  python ver_bloques.py                      # saca una foto
  python ver_bloques.py foto.jpg             # usa una foto guardada
  python ver_bloques.py foto.jpg tabla_robot_sim.json

Guarda la foto anotada en salidas/ (amarillo = borde detectado de la tabla, verde = disco, naranja = disco que no se levanta, rojo = obstáculo).
"""
import math
import os
import sys
import time

import cv2

import config as cfg
import vision


def main():
    if len(sys.argv) > 1:
        img = cv2.imread(sys.argv[1])
        if img is None:
            sys.exit(f"No pude abrir {sys.argv[1]}")
    else:
        from camara import capturar
        img = capturar()
    calib = vision.cargar_calibracion(sys.argv[2] if len(sys.argv) > 2 else None)
    tabla, discos, obstaculos = vision.procesar(img, calib)
    print(f"Cámara a ~{tabla['altura_cam']:.0f} mm de la mesa. Discos: {len(discos)}  obstáculos: {len(obstaculos)}")
    print(vision.describir(discos, obstaculos))
    elegido = None
    cand = [d for d in vision.candidatos(discos) if cfg.R_MIN <= math.hypot(d["x_r"], d["y_r"]) <= cfg.R_MAX]
    if cand:
        try:
            elegido = vision.elegir_pila(cand[0], discos, obstaculos, calib["A"])[0]
            print(f"La torre iría en T{elegido + 1} (col/fila {cfg.PILA_LUGARES_CM[elegido]})")
        except vision.VisionError as e:
            print(f"[AVISO] {e}")
    os.makedirs(cfg.CARPETA_SALIDA, exist_ok=True)
    ruta = os.path.join(cfg.CARPETA_SALIDA, time.strftime("%H%M%S") + "_ver.jpg")
    vision.anotar(img, tabla, discos, obstaculos, ruta, elegido)
    print(f"Foto anotada: {ruta}")


if __name__ == "__main__":
    try:
        main()
    except vision.VisionError as e:
        sys.exit(f"[ERROR] {e}")
