"""
Cámara USB (Logitech C920).

  python camara.py          # vista en vivo: ESPACIO guarda foto_N.jpg, Q sale
Desde otros módulos:  from camara import capturar;  img = capturar()
"""
import os
import sys

import cv2

import config as cfg


def abrir():
    cap = cv2.VideoCapture(cfg.CAMARA_ID, cv2.CAP_DSHOW) if os.name == "nt" else cv2.VideoCapture(cfg.CAMARA_ID)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, cfg.RESOLUCION[0])
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, cfg.RESOLUCION[1])
    if not cap.isOpened():
        raise RuntimeError(f"No pude abrir la cámara {cfg.CAMARA_ID}. Cerrar la app Cámara de Windows y "
                           "probar otro CAMARA_ID (1, 2).")
    return cap


def capturar(descartar=15):
    """Saca una foto. Descarta los primeros cuadros para que se estabilicen exposición y balance de blancos."""
    cap = abrir()
    try:
        img = None
        for _ in range(descartar):
            ok, img = cap.read()
        ok, img = cap.read()
        if not ok:
            raise RuntimeError("La cámara no entregó imagen.")
    finally:
        cap.release()
    if (img.shape[1], img.shape[0]) != tuple(cfg.RESOLUCION):
        print(f"[AVISO] La cámara entregó {img.shape[1]}x{img.shape[0]} y cfg.RESOLUCION es {cfg.RESOLUCION}.")
    return img


if __name__ == "__main__":
    cap = abrir()
    n = 0
    print("ESPACIO = guardar foto, Q = salir")
    while True:
        ok, img = cap.read()
        if not ok:
            sys.exit("La cámara dejó de entregar imagen.")
        cv2.imshow("ESPACIO = guardar, Q = salir", cv2.resize(img, None, fx=0.5, fy=0.5))
        k = cv2.waitKey(1) & 0xFF
        if k == ord(" "):
            cv2.imwrite(f"foto_{n}.jpg", img)
            print(f"Guardada foto_{n}.jpg ({img.shape[1]}x{img.shape[0]})")
            n += 1
        elif k == ord("q"):
            break
    cap.release()
    cv2.destroyAllWindows()
