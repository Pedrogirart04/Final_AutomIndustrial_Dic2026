"""
Calibración de la cámara del celular con el tablero de ajedrez (se hace UNA vez).

1) Sacar ~15 fotos del tablero impreso (9x6 esquinas internas, cuadrados de 25 mm) desde distintos
   ángulos y distancias, ocupando buena parte de la imagen. Misma resolución y zoom que se usará
   para fotografiar la mesa; foco y exposición bloqueados.
2) Ponerlas en la carpeta  calib/
3) python calibrar_camara.py     ->  genera camara.npz (lo usa vision.py automáticamente)
"""
import os
import sys

import cv2
import numpy as np

CARPETA = "calib"
PATRON = (9, 6)         # esquinas internas
CUADRADO_MM = 25.0
MIN_VALIDAS = 8

objp = np.zeros((PATRON[0] * PATRON[1], 3), np.float32)
objp[:, :2] = np.mgrid[0:PATRON[0], 0:PATRON[1]].T.reshape(-1, 2) * CUADRADO_MM

if not os.path.isdir(CARPETA):
    sys.exit(f"No existe la carpeta '{CARPETA}'. Creala y poné ahí las fotos del tablero.")

objpts, imgpts, size = [], [], None
archivos = sorted(f for f in os.listdir(CARPETA) if f.lower().endswith((".jpg", ".jpeg", ".png")))
for nombre in archivos:
    img = cv2.imread(os.path.join(CARPETA, nombre))
    if img is None:
        continue
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    if size is None:
        size = g.shape[::-1]
    elif g.shape[::-1] != size:
        print(f"  {nombre}: tamaño distinto ({g.shape[::-1]} vs {size}), se omite")
        continue
    try:
        ok, c = cv2.findChessboardCornersSB(g, PATRON)
    except Exception:
        ok, c = cv2.findChessboardCorners(g, PATRON)
        if ok:
            c = cv2.cornerSubPix(g, c, (11, 11), (-1, -1),
                                 (cv2.TERM_CRITERIA_EPS + cv2.TERM_CRITERIA_MAX_ITER, 30, 0.001))
    print(f"  {nombre}: {'OK' if ok else 'no detecté el tablero'}")
    if ok:
        objpts.append(objp)
        imgpts.append(c.astype(np.float32))

if len(objpts) < MIN_VALIDAS:
    sys.exit(f"Solo {len(objpts)} fotos válidas; se necesitan al menos {MIN_VALIDAS} (ideal ~15).")

rms, K, dist, _, _ = cv2.calibrateCamera(objpts, imgpts, size, None, None)
np.savez("camara.npz", K=K, dist=dist, size=np.array(size), rms=rms)
print(f"\nGuardado camara.npz con {len(objpts)} fotos. Error RMS = {rms:.2f} px "
      f"({'bien' if rms < 1.0 else 'alto: repetir con más variedad de ángulos / mejor foco'})")
print("K =\n", K)
