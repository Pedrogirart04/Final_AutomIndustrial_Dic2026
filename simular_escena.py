"""
Prueba de TODO el flujo (calibración + detección + main) sin robot ni cámara.

  python simular_escena.py [foto_alfombra_vacia.jpg]

Si se pasa una foto real de la alfombra vacía, se dibujan bloques sobre ella (prueba más realista).
Si no, se dibuja una alfombra sintética. Pasos:
  1) Simula 6 fotos de calibración (un bloque por foto, posición robot conocida), calcula la homografía
     con el MISMO código que calibrar_homografia.py y la guarda en homografia_sim.npz.
  2) Dibuja una escena con 3 bloques de colores y mide el error de la detección contra la verdad.
  3) Guarda foto_sim.jpg para correr:  python main.py --foto foto_sim.jpg --homografia homografia_sim.npz
Los bloques se dibujan con caras laterales visibles (paralaje), como en la cámara real.
"""
import math
import sys

import cv2
import numpy as np

import config as cfg
import vision

W, H = cfg.RESOLUCION
CENTRO_IMG = np.array([W / 2, H / 2])
MM_PX = 0.526                  # mm por píxel (≈19 px/cm como en la foto real)
BASE_PX = np.array([350.0, 1000.0])   # píxel donde estaría la base del robot (abajo a la izquierda)


def px_a_robot_verdad(u, v):
    """Verdad del simulador: x del robot hacia arriba de la imagen, y hacia la izquierda (sistema derecho)."""
    return (BASE_PX[1] - v) * MM_PX, (BASE_PX[0] - u) * MM_PX


def robot_a_px_verdad(x, y):
    return BASE_PX[0] - y / MM_PX, BASE_PX[1] - x / MM_PX


def fondo(ruta):
    if ruta:
        img = cv2.imread(ruta)
        assert img is not None, f"no pude abrir {ruta}"
        return cv2.resize(img, (W, H))
    img = np.full((H, W, 3), (200, 200, 205), np.uint8)
    x0, y0, x1, y1 = 480, 150, 1650, 960
    cv2.rectangle(img, (x0, y0), (x1, y1), (110, 120, 20), -1)     # BGR teal
    for x in range(x0, x1, 19):
        cv2.line(img, (x, y0), (x, y1), (200, 215, 150), 2)
    for y in range(y0, y1, 19):
        cv2.line(img, (x0, y), (x1, y), (200, 215, 150), 2)
    return img


def dibujar_bloque(img, centro, ang, color, L=95.0, A=50.0, alto=50.0):
    """Cara superior cuadrada + cara lateral visible (desplazada hacia el centro de la imagen)."""
    c = np.array(centro, float)
    a = math.radians(ang)
    R = np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
    top = np.array([(-1, -1), (1, -1), (1, 1), (-1, 1)]) * np.array([L, A]) / MM_PX / 2 @ R.T + c
    k = alto / (670.0 - alto)                       # h/(D-h) con la cámara a ~67 cm
    base = top - (top - CENTRO_IMG) * k            # la base se ve más cerca del centro
    lateral = cv2.convexHull(np.vstack([top, base]).astype(np.float32)).astype(np.int32)
    oscuro = tuple(int(v * 0.6) for v in color)
    cv2.fillConvexPoly(img, lateral, oscuro)
    cv2.fillConvexPoly(img, top.astype(np.int32), color)


def main():
    bg = fondo(sys.argv[1] if len(sys.argv) > 1 else None)
    rng = np.random.default_rng(0)

    # 1) calibración simulada: 6 puntos repartidos, un bloque por foto
    calib_robot = [(60, -120), (60, -420), (230, -150), (230, -430), (400, -150), (400, -430)]
    pares = []
    for (x, y) in calib_robot:
        u, v = robot_a_px_verdad(x, y)
        img = bg.copy()
        dibujar_bloque(img, (u, v), rng.uniform(-40, 40), (240, 240, 240))
        c = vision.centro_unico(img)
        pares.append((c, (x, y)))
    Hm, res, loo = vision.calcular_homografia(pares)
    cfg.HOMOGRAFIA_ARCHIVO = "homografia_sim.npz"
    vision.guardar_homografia(Hm, (W, H), float(max(loo)), len(pares))
    print(f"Calibración simulada: error del ajuste {res.max():.2f} mm, dejando uno afuera {max(loo):.2f} mm")

    # 2) escena de prueba con 3 bloques de colores
    verdad = [((150, -200), 15.0, (240, 240, 240), (95, 50, 50)),     # caja 1: blanca 95x50x50
              ((200, -330), -25.0, (235, 235, 235), (95, 50, 50)),    # caja 2: blanca 95x50x50
              ((320, -250), 40.0, (245, 245, 245), (120, 50, 37.5))]  # caja 3: blanca 120x50x37.5
    img = bg.copy()
    for (x, y), a, col, (L, A, Hh) in verdad:
        dibujar_bloque(img, robot_a_px_verdad(x, y), a, col, L, A, Hh)
    cv2.imwrite("foto_sim.jpg", img)
    info, bloques = vision.procesar(img, "homografia_sim.npz")
    print(f"Manchas detectadas: {len(bloques)} (reales: {len(verdad)})")
    for (x, y), a, _, _ in verdad:
        if not bloques:
            break
        b = min(bloques, key=lambda b: math.hypot(b["x_r"] - x, b["y_r"] - y))
        e = math.hypot(b["x_r"] - x, b["y_r"] - y)
        da = (b["ang_r"] + a + 45) % 90 - 45   # en el sistema robot (x arriba, y izq.) el giro de imagen se invierte
        print(f"  real ({x},{y}, {a:.0f}°) -> error {e:.2f} mm, ángulo {da:.1f}°, tamaño≈{b['tam_mm'][0]:.0f}x{b['tam_mm'][1]:.0f}, "
              f"{'ok' if b['confiable'] else 'DUDOSO: ' + b['motivo']}")
    vision.anotar(img, bloques, "foto_sim_anot.jpg")


if __name__ == "__main__":
    main()
