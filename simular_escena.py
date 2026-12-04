"""
Genera una foto sintética de la mesa (4 marcadores + 3 bloques) con una cámara virtual inclinada,
usando los valores de config.py. Sirve para probar visión y main.py SIN robot ni fotos reales.
Importante: la foto usa la cámara APROXIMADA; si ya existe camara.npz, borrarlo/renombrarlo para esta prueba.

  python simular_escena.py                      # crea foto_sim.jpg y compara contra la verdad
  python main.py --foto foto_sim.jpg            # corrida completa en DRY_RUN
"""
import math

import cv2
import numpy as np

import config as cfg
import vision

W, H = 2000, 1500
f = cfg.FOCAL_FALLBACK_REL * W
K = np.array([[f, 0, W / 2], [0, f, H / 2], [0, 0, 1]], float)
VERDAD = [(60.0, 50.0, 15.0), (110.0, 100.0, -25.0), (140.0, 45.0, 40.0)]   # x, y (mesa), ángulo
CAMARA = np.array([140.0, 40.0, 560.0])   # posición de la cámara en el sistema de la mesa
OBJETIVO = np.array([100.0, 70.0, 0.0])


def pose_look_at(C, objetivo):
    z = objetivo - C
    z /= np.linalg.norm(z)
    up = np.array([0.0, 1.0, 0.0])
    down = -(up - (up @ z) * z)
    down /= np.linalg.norm(down)
    x = np.cross(down, z)
    R = np.vstack([x, down, z])
    return cv2.Rodrigues(R)[0], -R @ C


rvec, tvec = pose_look_at(CAMARA, OBJETIVO)


def proy(pts3d):
    return cv2.projectPoints(np.array(pts3d, np.float64), rvec, tvec, K, None)[0].reshape(-1, 2)


img = np.full((H, W, 3), (175, 182, 186), np.uint8)   # mesa gris claro

# marcadores (con margen blanco)
d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg.ARUCO_DICT))
h = cfg.ARUCO_LADO_MM / 2
S = 240
for i, (cx, cy) in cfg.REF_MESA.items():
    q = 1.4 * h
    cv2.fillConvexPoly(img, proy([(cx - q, cy + q, 0), (cx + q, cy + q, 0), (cx + q, cy - q, 0), (cx - q, cy - q, 0)]).astype(np.int32), (255, 255, 255))
    mk = cv2.cvtColor(cv2.aruco.generateImageMarker(d, i, S), cv2.COLOR_GRAY2BGR)
    dst = proy([(cx - h, cy + h, 0), (cx + h, cy + h, 0), (cx + h, cy - h, 0), (cx - h, cy - h, 0)]).astype(np.float32)
    M = cv2.getPerspectiveTransform(np.float32([[0, 0], [S, 0], [S, S], [0, S]]), dst)
    warp = cv2.warpPerspective(mk, M, (W, H))
    m = cv2.warpPerspective(np.full((S, S), 255, np.uint8), M, (W, H)) > 0
    img[m] = warp[m]

# bloques: caras laterales oscuras, cara superior de color
top_bgr = tuple(int(v) for v in cv2.cvtColor(np.uint8([[[110, 200, 220]]]), cv2.COLOR_HSV2BGR)[0, 0])
side_bgr = tuple(int(v) for v in cv2.cvtColor(np.uint8([[[110, 200, 90]]]), cv2.COLOR_HSV2BGR)[0, 0])
for (x, y, a) in VERDAD:
    c, s = math.cos(math.radians(a)), math.sin(math.radians(a))
    base = [(x + c * dx - s * dy, y + s * dx + c * dy)
            for dx, dy in [(-cfg.BLOQUE_L / 2, -cfg.BLOQUE_A / 2), (cfg.BLOQUE_L / 2, -cfg.BLOQUE_A / 2),
                           (cfg.BLOQUE_L / 2, cfg.BLOQUE_A / 2), (-cfg.BLOQUE_L / 2, cfg.BLOQUE_A / 2)]]
    b0 = proy([(px, py, 0) for px, py in base]).astype(np.int32)
    b1 = proy([(px, py, cfg.BLOQUE_H) for px, py in base]).astype(np.int32)
    for j in range(4):
        k = (j + 1) % 4
        cv2.fillConvexPoly(img, np.array([b0[j], b0[k], b1[k], b1[j]]), side_bgr)
    cv2.fillConvexPoly(img, b1, top_bgr)

img = cv2.GaussianBlur(img, (3, 3), 0)
img = np.clip(img.astype(np.int16) + np.random.default_rng(0).normal(0, 3, img.shape), 0, 255).astype(np.uint8)
cv2.imwrite("foto_sim.jpg", img)
print("Creada foto_sim.jpg")

# autoevaluación: ¿cuánto se equivoca la visión contra la verdad?
pose, T, bloques = vision.procesar(img)
print(f"Reproyección: {pose['err']:.2f} px. Bloques detectados: {len(bloques)} (reales: {len(VERDAD)})")
for (x, y, a) in VERDAD:
    mejor = min(bloques, key=lambda b: math.hypot(b["x"] - x, b["y"] - y))
    e = math.hypot(mejor["x"] - x, mejor["y"] - y)
    da = (mejor["ang"] - a + 45) % 90 - 45
    print(f"  real ({x:.0f},{y:.0f}, {a:.0f}°) -> error de posición {e:.2f} mm, de ángulo {da:.1f}°")
