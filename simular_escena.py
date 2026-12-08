"""
Prueba sin robot ni cámara: dibuja discos ocre (con volumen) sobre una foto de la tabla y mide el error.

  python simular_escena.py [foto_tabla_vacia.jpg] [--ocupar] [--obstaculo]
      --ocupar      pone un disco chico en T1      --obstaculo   pone una pared de 12 cm junto a un disco
  python main.py --foto foto_sim.jpg --calibracion tabla_robot_sim.json
"""
import json
import math
import sys

import cv2
import numpy as np

import config as cfg
import vision

A_SIM = [[-1.0, 0.0, 60.0], [0.0, 1.0, 143.0]]      # grilla -> robot (parecida a la del taller)
DISCOS_SIM = [((250, 70), 120.0), ((100, 200), 60.0), ((230, 180), 60.0)]   # (centro en grilla mm, diámetro)


def camara(img):
    """Pose de la cámara (rvec, tvec) respecto de la grilla."""
    K = vision.matriz_camara(img.shape)
    obj = np.c_[np.array(cfg.MARCO_MM), np.zeros(4)].astype(float)
    px = vision.esquinas_tabla(img).astype(float)
    _, rvec, tvec = cv2.solvePnP(obj, px, K, None, flags=cv2.SOLVEPNP_ITERATIVE)
    return K, rvec, tvec


def tabla_sintetica():
    img = np.full((1080, 1920, 3), (200, 200, 205), np.uint8)
    K = vision.matriz_camara(img.shape)
    obj = np.c_[np.array(cfg.MARCO_MM), np.zeros(4)].astype(float)
    px = cv2.projectPoints(obj, np.zeros(3), np.array([-285.0, -205.0, 670.0]), K, None)[0]
    cv2.fillConvexPoly(img, px.astype(np.int32), (110, 120, 20))
    return img


def _proyectar(K, rvec, tvec, xy, z):                      # z negativo = hacia la cámara
    return cv2.projectPoints(np.c_[xy, np.full(len(xy), -z)].astype(float), rvec, tvec, K, None)[0].reshape(-1, 2)


def dibujar_disco(img, K, rvec, tvec, centro, diam, base=0.0):
    t = np.linspace(0, 2 * math.pi, 120, endpoint=False)
    aro = np.c_[centro[0] + diam / 2 * np.cos(t), centro[1] + diam / 2 * np.sin(t)]
    capas = [_proyectar(K, rvec, tvec, aro, z) for z in (base, base + cfg.DISCOS[diam])]
    cv2.fillConvexPoly(img, cv2.convexHull(np.vstack(capas).astype(np.int32)), (30, 105, 150))
    cv2.fillConvexPoly(img, capas[1].astype(np.int32), (40, 140, 200))


def dibujar_pared(img, K, rvec, tvec, x, y, ancho=20.0, largo=100.0, alto=120.0):
    esquinas = np.array([(x, y), (x + ancho, y), (x + ancho, y + largo), (x, y + largo)], float)
    capas = [_proyectar(K, rvec, tvec, esquinas, z) for z in (0.0, alto)]
    cv2.fillConvexPoly(img, cv2.convexHull(np.vstack(capas).astype(np.int32)), (190, 190, 190))
    cv2.fillConvexPoly(img, capas[1].astype(np.int32), (225, 225, 225))


def main():
    fotos = [a for a in sys.argv[1:] if not a.startswith("--")]
    if fotos:
        img = cv2.imread(fotos[0])
        assert img is not None, f"no pude abrir {fotos[0]}"
    else:
        img = tabla_sintetica()
    K, rvec, tvec = camara(img)
    escena = list(DISCOS_SIM)
    if "--ocupar" in sys.argv:
        escena[2] = ((65, 65), 60.0)
    if "--obstaculo" in sys.argv:
        dibujar_pared(img, K, rvec, tvec, 140, 150)          # junto al disco de (100, 200)
    for c, d in escena:
        dibujar_disco(img, K, rvec, tvec, c, d)
    cv2.imwrite("foto_sim.jpg", img)
    with open("tabla_robot_sim.json", "w") as f:
        json.dump(dict(A=A_SIM, z_mesa=60.0), f)
    calib = vision.cargar_calibracion("tabla_robot_sim.json")
    tabla, discos, obstaculos = vision.procesar(img, calib)
    print(f"Discos {len(discos)} (reales {len(escena)}), obstáculos {len(obstaculos)}; cámara a {tabla['altura_cam']:.0f} mm")
    for c, d in escena:
        if not discos:
            break
        real = vision.grilla_a_robot(A_SIM, c)
        o = min(discos, key=lambda o: math.hypot(o["x_r"] - real[0], o["y_r"] - real[1]))
        print(f"  Ø{d:.0f} en {c}: error {math.hypot(o['x_r'] - real[0], o['y_r'] - real[1]):.1f} mm, "
              f"clasificado Ø{o['diam']:.0f}, {'ok' if o['confiable'] else 'NO: ' + o['motivo']}")
    elegido = None
    cand = vision.candidatos(discos)
    if cand:
        elegido = vision.elegir_pila(cand[0], discos, obstaculos, calib["A"])[0]
        print(f"Torre en T{elegido + 1}")
    vision.anotar(img, tabla, discos, obstaculos, "foto_sim_anot.jpg", elegido)


if __name__ == "__main__":
    main()
