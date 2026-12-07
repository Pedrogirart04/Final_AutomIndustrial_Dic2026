"""
Visión con cámara FIJA: foto -> bloques en mm del sistema del robot, usando una homografía
píxel -> (x, y) robot calculada una sola vez (calibrar_homografia.py).

La homografía se calibra con bloques puestos sobre la alfombra, así que ya incluye el efecto de
la altura de la cara superior (paralaje). Por eso solo vale para bloques apoyados sobre la mesa.
Si el soporte de la cámara se mueve o cambia la resolución, hay que recalibrar.
"""
import math
import os

import cv2
import numpy as np

import config as cfg


class VisionError(Exception):
    pass


# ------------------------------------------------------------------ Homografía
def calcular_homografia(pares):
    """
    pares: lista de ((u, v), (x, y)) con el centro de la mancha del bloque en píxeles y la posición
    del centro del bloque en mm del robot. Devuelve (H, residuos_ajuste, residuos_leave_one_out) en mm.
    """
    if len(pares) < 4:
        raise VisionError("Se necesitan al menos 4 puntos de calibración (ideal 6 o más).")
    src = np.array([p[0] for p in pares], np.float64)
    dst = np.array([p[1] for p in pares], np.float64)

    def ajustar(s, d):
        H, _ = cv2.findHomography(s, d, 0)
        if H is None:
            raise VisionError("No se pudo calcular la homografía (¿puntos alineados?).")
        return H

    def aplicar(H, s):
        return cv2.perspectiveTransform(s.reshape(-1, 1, 2), H).reshape(-1, 2)

    H = ajustar(src, dst)
    res = np.linalg.norm(aplicar(H, src) - dst, axis=1)
    loo = None
    if len(pares) >= 5:     # con 4 puntos el ajuste es exacto y no dice nada: se valida dejando uno afuera
        loo = []
        for i in range(len(pares)):
            m = np.arange(len(pares)) != i
            Hi = ajustar(src[m], dst[m])
            loo.append(float(np.linalg.norm(aplicar(Hi, src[i:i + 1])[0] - dst[i])))
    return H, res, loo


def guardar_homografia(H, size, residuo_max, n, hull_px=None):
    """hull_px: casco convexo (en píxeles) de los puntos de calibración: define la zona donde la calibración vale."""
    hull = np.zeros((0, 2)) if hull_px is None else np.array(hull_px, np.float64).reshape(-1, 2)
    np.savez(cfg.HOMOGRAFIA_ARCHIVO, H=H, size=np.array(size), residuo_max=residuo_max, n=n, hull=hull)


def cargar_homografia(shape, archivo=None):
    archivo = archivo or cfg.HOMOGRAFIA_ARCHIVO
    if not os.path.exists(archivo):
        raise VisionError(f"No existe {archivo}. Hay que correr calibrar_homografia.py primero.")
    d = np.load(archivo)
    w, h = (int(v) for v in d["size"])
    if (w, h) != (shape[1], shape[0]):
        raise VisionError(f"La foto es {shape[1]}x{shape[0]} y la calibración {w}x{h}. "
                          "Usar la misma resolución (cfg.RESOLUCION) o recalibrar.")
    hull = d["hull"] if "hull" in d.files and len(d["hull"]) >= 3 else None
    if hull is not None:     # se agranda un poco alrededor de su centro: tolera cajas apenas fuera del último punto
        c = hull.mean(0)
        hull = (c + (hull - c) * cfg.HULL_EXPANSION).astype(np.float32)
    return dict(H=d["H"].astype(np.float64), residuo_max=float(d["residuo_max"]), n=int(d["n"]), hull=hull)


def px_a_robot(H, pts):
    """Puntos (u, v) en píxeles -> array Nx2 de (x, y) en mm del robot."""
    p = np.array(pts, np.float64).reshape(-1, 1, 2)
    return cv2.perspectiveTransform(p, H).reshape(-1, 2)


# ------------------------------------------------------------------ Segmentación
def _roi_mask(shape):
    m = np.zeros(shape[:2], np.uint8)
    cv2.fillPoly(m, [np.array(cfg.ROI_PX, np.int32)], 255)
    return m


def mascara_bloques(img):
    """Todo lo que NO es alfombra dentro de la zona de trabajo (sin las líneas finas de la cuadrícula)."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    alfombra = cv2.inRange(hsv, np.array(cfg.ALFOMBRA_HSV[0], np.uint8), np.array(cfg.ALFOMBRA_HSV[1], np.uint8))
    m = cv2.bitwise_and(cv2.bitwise_not(alfombra), _roi_mask(img.shape))
    ap = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (cfg.APERTURA_PX, cfg.APERTURA_PX))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, ap)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
    return m


def _manchas(img):
    """Contornos (con área suficiente) de la máscara. Cada uno: (contorno, centroide_px)."""
    cnts, _ = cv2.findContours(mascara_bloques(img), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    out = []
    for c in cnts:
        if cv2.contourArea(c) < cfg.MIN_AREA_PX:
            continue
        M = cv2.moments(c)
        out.append((c, (M["m10"] / M["m00"], M["m01"] / M["m00"])))
    return out


def centro_unico(img):
    """Para calibrar: la foto debe tener UN solo bloque. Devuelve su centroide en píxeles (el mismo que se usa luego)."""
    m = _manchas(img)
    if len(m) != 1:
        raise VisionError(f"Veo {len(m)} manchas en la zona de trabajo y necesito exactamente 1 bloque. "
                          "Revisar que no haya otros objetos ni manos, y el rango de color.")
    return m[0][1]


# ------------------------------------------------------------------ Bloques
def _reducir_angulo(a, cuadrado):
    return (a + 45) % 90 - 45 if cuadrado else (a + 90) % 180 - 90


def detectar_bloques(img, H, hull=None):
    """Cada mancha dentro de la zona de trabajo es una figura candidata; se levanta por su centroide."""
    roi_int = cv2.erode(_roi_mask(img.shape), np.ones((5, 5), np.uint8))
    bloques = []
    for cnt, (cu, cv_) in _manchas(img):
        rect = cv2.minAreaRect(cnt)
        box = cv2.boxPoints(rect)                           # 4x2 en píxeles
        solidez = cv2.contourArea(cnt) / max(rect[1][0] * rect[1][1], 1.0)

        boxr = px_a_robot(H, box)
        l1, l2 = np.linalg.norm(boxr[1] - boxr[0]), np.linalg.norm(boxr[2] - boxr[1])
        lado_c, lado_l = sorted((l1, l2))
        area_mm2 = float(cv2.contourArea(px_a_robot(H, cnt.reshape(-1, 2)).astype(np.float32)))
        cuadrado = lado_l / max(lado_c, 1e-6) < 1.15
        # ángulo en el sistema del robot: dirección del lado largo (cualquiera si es casi cuadrado)
        v = (boxr[1] - boxr[0]) if (cuadrado or l1 >= l2) else (boxr[2] - boxr[1])
        ang = _reducir_angulo(math.degrees(math.atan2(v[1], v[0])), cuadrado)
        xr, yr = px_a_robot(H, [(cu, cv_)])[0]

        blob = np.zeros(img.shape[:2], np.uint8)
        cv2.drawContours(blob, [cnt], -1, 255, -1)
        motivo = ""
        if (blob > 0)[roi_int == 0].any():
            motivo = "toca el borde de la zona de trabajo (puede estar cortada)"
        elif hull is not None and cv2.pointPolygonTest(hull.reshape(-1, 1, 2), (float(cu), float(cv_)), False) < 0:
            motivo = "fuera de la zona calibrada (la posición puede tener error grande: agregar puntos de calibración ahí)"
        elif lado_c < cfg.LADO_MIN_MM:
            motivo = f"muy chica ({lado_c:.0f}x{lado_l:.0f} mm): ruido o marca"
        elif lado_l > cfg.LADO_MAX_MM or area_mm2 > cfg.AREA_MAX_MM2:
            motivo = (f"muy grande ({lado_c:.0f}x{lado_l:.0f} mm, {area_mm2:.0f} mm2): "
                      "cajas pegadas u objeto ajeno")
        elif solidez < cfg.SOLIDEZ_MIN:
            motivo = f"forma irregular (solidez {solidez:.2f})"

        bloques.append(dict(
            x_r=float(xr), y_r=float(yr), ang_r=float(ang),
            confiable=(motivo == ""), motivo=motivo,
            en_pila=math.hypot(xr - cfg.PILA_XY[0], yr - cfg.PILA_XY[1]) < cfg.PILA_RADIO,
            px=(int(cu), int(cv_)), cnt=cnt, tam_mm=(float(l1), float(l2)), area_mm2=area_mm2))
    return bloques


def candidatos(bloques):
    """Figuras que se pueden pickear: confiables y fuera de la pila, en el orden de cfg.ORDEN_PICK."""
    c = [b for b in bloques if b["confiable"] and not b["en_pila"]]
    if cfg.ORDEN_PICK == "grande":
        return sorted(c, key=lambda b: -b["area_mm2"])
    return sorted(c, key=lambda b: math.hypot(b["x_r"], b["y_r"]))


def procesar(img, archivo_homografia=None):
    info = cargar_homografia(img.shape, archivo_homografia)
    if info["residuo_max"] > cfg.RESIDUO_HOMOGRAFIA_MAX_MM:
        print(f"[AVISO] La calibración guardada tiene error máx. {info['residuo_max']:.1f} mm "
              f"(> {cfg.RESIDUO_HOMOGRAFIA_MAX_MM}). Conviene recalibrar.")
    return info, detectar_bloques(img, info["H"], info["hull"])


def anotar(img, bloques, ruta):
    out = img.copy()
    cv2.polylines(out, [np.array(cfg.ROI_PX, np.int32)], True, (255, 200, 0), 2)
    for n, b in enumerate(bloques):
        col = (0, 200, 255) if b["en_pila"] else ((0, 255, 0) if b["confiable"] else (0, 0, 255))
        cv2.drawContours(out, [b["cnt"]], -1, col, 3)
        cv2.circle(out, b["px"], 6, col, -1)
        txt = f"{n}: ({b['x_r']:.0f},{b['y_r']:.0f}) {b['ang_r']:.0f}deg"
        if b["en_pila"]:
            txt += " PILA"
        cv2.putText(out, txt, (b["px"][0] - 70, b["px"][1] - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
    cv2.imwrite(ruta, out)
