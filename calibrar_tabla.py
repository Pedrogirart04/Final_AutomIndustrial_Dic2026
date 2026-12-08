"""
Calibración tabla -> robot. Se hace una vez (y de nuevo SOLO si se mueve la tabla o el robot).
No usa la cámara.

Por cada punto: llevá la punta de la ventosa (centro) hasta tocar apenas un cruce de la grilla,
indicá qué cruce es (columna y fila, los números impresos) y se lee la pose.

    python calibrar_tabla.py
"""
import json

import numpy as np

import config as cfg
import vision

SUGERIDOS = [(3, 5), (40, 5), (30, 20), (3, 25)]


def leer_pose():
    txt = input("  Pose x y z (Enter = leerla del robot): ").strip().replace(",", " ")
    if txt:
        v = [float(t) for t in txt.split()]
        return v[0], v[1], v[2]
    from robot import Robot
    rb = Robot(dry_run=False)
    rb.conectar(habilitar=False)
    try:
        p = rb.obtener_pose()
    finally:
        rb.r.Disconnect()
    print(f"  leído: x={p[0]:.1f} y={p[1]:.1f} z={p[2]:.1f}")
    return p[0], p[1], p[2]


def main():
    print(__doc__)
    puntos = []
    for i, (col, fila) in enumerate(SUGERIDOS):
        while True:
            try:
                txt = input(f"\nPunto {i + 1}/4 - columna fila (Enter = {col} {fila}): ").split()
                c, f = (float(txt[0]), float(txt[1])) if txt else (col, fila)
                x, y, z = leer_pose()
                puntos.append(dict(grilla_mm=[c * 10, f * 10], robot=[x, y], z=z))
                break
            except Exception as e:
                print(f"  [ERROR] {e}")

    A, err, escalas = vision.ajustar_afin([p["grilla_mm"] for p in puntos], [p["robot"] for p in puntos])
    zs = [p["z"] for p in puntos]
    print("\nError por punto (mm):", " ".join(f"{e:.1f}" for e in err))
    print(f"Escala (debe ser ~1.00): {escalas[0]:.3f} / {escalas[1]:.3f}")
    print(f"Z_MESA = {np.mean(zs):.1f} mm (dispersión {np.ptp(zs):.1f} mm)")
    if err.max() > 4 or np.abs(escalas - 1).max() > 0.03 or np.ptp(zs) > 5:
        print("[AVISO] Algo no cierra (cruce mal anotado o punta mal apoyada). Conviene repetir.")
    for i, c in enumerate(cfg.PILA_LUGARES_CM):
        r = np.hypot(*vision.grilla_a_robot(A, np.array(c) * 10))
        estado = "ok" if cfg.R_MIN <= r <= cfg.R_MAX else "FUERA DE ALCANCE"
        print(f"Lugar de torre T{i + 1} {c}: r={r:.0f} mm  {estado}")
    if input("¿Guardar? (s/n): ").strip().lower() == "s":
        with open(cfg.CALIB_ARCHIVO, "w") as f:
            json.dump(dict(A=A.tolist(), z_mesa=float(np.mean(zs)), puntos=puntos), f, indent=1)
        print(f"Guardado {cfg.CALIB_ARCHIVO}")


if __name__ == "__main__":
    main()
