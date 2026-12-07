"""
Muestra qué ve la cámara: cada caja detectada y su posición (x, y) en mm del sistema del ROBOT.
NO mueve el robot ni usa la ventosa. Sirve para verificar la calibración.

  python ver_bloques.py            # saca una foto con la cámara
  python ver_bloques.py foto.jpg   # usa una foto guardada

Guarda la foto anotada en la carpeta salidas/ (verde = ok, rojo = dudosa).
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
    os.makedirs(cfg.CARPETA_SALIDA, exist_ok=True)
    info, bloques = vision.procesar(img)
    ruta = os.path.join(cfg.CARPETA_SALIDA, time.strftime("%H%M%S") + "_ver.jpg")
    vision.anotar(img, bloques, ruta)
    print(f"Calibración de {info['n']} puntos. Cajas detectadas: {len(bloques)}")
    for n, b in enumerate(bloques):
        estado = "ok" if b["confiable"] else "DUDOSA: " + b["motivo"]
        print(f"  caja {n}: x={b['x_r']:.1f}  y={b['y_r']:.1f}  (radio {math.hypot(b['x_r'], b['y_r']):.0f} mm)  "
              f"ángulo={b['ang_r']:.0f}°  tamaño≈{b['tam_mm'][0]:.0f}x{b['tam_mm'][1]:.0f} mm  -> {estado}")
    print(f"Foto anotada: {ruta}")


if __name__ == "__main__":
    try:
        main()
    except vision.VisionError as e:
        sys.exit(f"[ERROR] {e}")
