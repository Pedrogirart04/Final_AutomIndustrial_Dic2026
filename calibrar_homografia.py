"""
Calibración píxel -> robot con la cámara FIJA (se hace una vez, y de nuevo si se mueve el soporte).

Por cada punto de calibración:
  1) Poné UN solo bloque sobre la alfombra (sin otros objetos ni manos en la zona).
  2) Se saca la foto (cámara, o una ruta de archivo) y el programa mide el centro del bloque en píxeles.
  3) Llevá la ventosa al CENTRO de la cara superior del bloque (apenas tocando) y pasá la pose:
     escribila ("x y z", de DobotStudio) o dejá vacío para leerla del robot.
Usá 6 o más puntos repartidos por toda la zona de trabajo (esquinas + centro).

    python calibrar_homografia.py

Comandos del menú:  Enter = agregar punto | l = listar | b N = borrar el punto N | g = calcular y guardar | q = salir
"""
import json
import os

import cv2
import numpy as np

import config as cfg
import vision


def cargar_puntos():
    if os.path.exists(cfg.CALIB_PUNTOS_ARCHIVO):
        return json.load(open(cfg.CALIB_PUNTOS_ARCHIVO))
    return []


def guardar_puntos(pts):
    json.dump(pts, open(cfg.CALIB_PUNTOS_ARCHIVO, "w"), indent=1)


def listar(pts):
    if not pts:
        print("  (sin puntos todavía)")
    for i, p in enumerate(pts):
        print(f"  {i}: píxel=({p['px'][0]:.1f}, {p['px'][1]:.1f})  robot=({p['robot'][0]:.1f}, {p['robot'][1]:.1f}, z={p['z']:.1f})")


def foto():
    ruta = input("  Ruta de la foto (Enter = sacar con la cámara): ").strip().strip('"')
    if ruta:
        img = cv2.imread(ruta)
        if img is None:
            raise vision.VisionError(f"No pude abrir {ruta}")
        return img
    from camara import capturar
    return capturar()


def pose_robot():
    txt = input("  Pose x y z (Enter = leerla del robot): ").strip().replace(",", " ")
    if txt:
        v = [float(t) for t in txt.split()]
        if len(v) < 3:
            raise ValueError("Escribí al menos x y z.")
        return v[0], v[1], v[2]
    from robot import Robot
    rb = Robot(dry_run=False)
    rb.conectar(habilitar=False)
    try:
        p = rb.obtener_pose()
    finally:
        rb.r.Disconnect()
    print(f"  leído del robot: x={p[0]:.1f} y={p[1]:.1f} z={p[2]:.1f}")
    return p[0], p[1], p[2]


def agregar(pts):
    img = foto()
    c = vision.centro_unico(img)
    print(f"  Centro del bloque en la foto: ({c[0]:.1f}, {c[1]:.1f}) px")
    os.makedirs(cfg.CARPETA_SALIDA, exist_ok=True)
    marca = img.copy()
    cv2.circle(marca, (int(c[0]), int(c[1])), 8, (0, 0, 255), -1)
    cv2.imwrite(os.path.join(cfg.CARPETA_SALIDA, f"calib_{len(pts)}.jpg"), marca)
    x, y, z = pose_robot()
    if abs(x) > 700 or abs(y) > 700 or not (0 < z < 700):
        raise ValueError(f"Pose imposible x={x} y={y} z={z} (¿typo? el alcance del robot es ~450 mm). No se guardó el punto.")
    zs = [p["z"] for p in pts]
    if zs and abs(z - float(np.median(zs))) > 5.0:
        if input(f"  [AVISO] z={z:.1f} difiere más de 5 mm de los puntos anteriores (~{np.median(zs):.1f}). "
                 "¿Es correcto? (s/n): ").strip().lower() != "s":
            raise ValueError("Punto descartado; repetirlo.")
    pts.append(dict(px=[c[0], c[1]], robot=[x, y], z=z, size=[img.shape[1], img.shape[0]]))
    guardar_puntos(pts)


def calcular(pts):
    pares = [((p["px"][0], p["px"][1]), (p["robot"][0], p["robot"][1])) for p in pts]
    H, res, loo = vision.calcular_homografia(pares)
    print("\nError del ajuste por punto (mm):", " ".join(f"{r:.2f}" for r in res))
    if loo is not None:
        print("Error dejando cada punto afuera (mm):", " ".join(f"{r:.2f}" for r in loo))
        peor = int(np.argmax(loo))
        print(f"  -> el punto más dudoso es el {peor} ({loo[peor]:.2f} mm)")
        err = max(loo)
    else:
        print("  (con 4 puntos el ajuste siempre da 0; agregá más para poder validar)")
        err = float(res.max())
    px = np.array([p["px"] for p in pts], np.float32)
    area = cv2.contourArea(cv2.convexHull(px))
    area_roi = cv2.contourArea(np.array(cfg.ROI_PX, np.float32))
    if area < 0.3 * area_roi:
        print("[AVISO] Los puntos cubren poca superficie de la zona de trabajo: repartirlos más hacia las esquinas.")
    zs = [p["z"] for p in pts]
    try:
        h = float(input("Altura de la caja usada para calibrar, en mm (Enter = omitir): ").replace(",", "."))
        print(f"Z al tocar las caras superiores: promedio {np.mean(zs):.1f} mm (dispersión {np.ptp(zs):.1f} mm)."
              f"\n  -> Z_MESA sugerido = {np.mean(zs) - h - cfg.CONTACTO_EXTRA_MM:.1f}")
    except ValueError:
        print(f"Z al tocar las caras superiores: promedio {np.mean(zs):.1f} mm (dispersión {np.ptp(zs):.1f} mm).")
    if err > cfg.RESIDUO_HOMOGRAFIA_MAX_MM:
        print(f"[AVISO] Error {err:.1f} mm > {cfg.RESIDUO_HOMOGRAFIA_MAX_MM}. Revisar el punto dudoso o agregar más puntos.")
    size = pts[-1]["size"]
    if input("¿Guardar esta calibración? (s/n): ").strip().lower() == "s":
        vision.guardar_homografia(H, size, err, len(pts), cv2.convexHull(px).reshape(-1, 2))
        print(f"Guardado {cfg.HOMOGRAFIA_ARCHIVO}")


def main():
    pts = cargar_puntos()
    print(__doc__)
    print(f"Puntos cargados: {len(pts)}")
    while True:
        cmd = input("\n[Enter=agregar, l, b N, g, q] > ").strip().lower()
        try:
            if cmd == "":
                print(f"Punto {len(pts)}:")
                agregar(pts)
            elif cmd == "l":
                listar(pts)
            elif cmd.startswith("b"):
                pts.pop(int(cmd.split()[1]))
                guardar_puntos(pts)
                listar(pts)
            elif cmd == "g":
                calcular(pts)
            elif cmd == "q":
                break
        except (vision.VisionError, ValueError, IndexError, RuntimeError, OSError) as e:
            print(f"  [ERROR] {e}")


if __name__ == "__main__":
    main()
