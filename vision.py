"""
Visión: foto -> pose de la cámara (solvePnP con marcadores ArUco) -> bloques en mm.

Flujo: procesar(img) devuelve (pose, T, bloques).
  - pose:    cámara respecto de la mesa (se recalcula en CADA foto)
  - T:       transformación mesa -> robot (ajuste 2D con REF_MESA / REF_ROBOT)
  - bloques: lista de dicts con posición en mesa (x, y) y en robot (x_r, y_r), ángulo, nivel, etc.
"""
import math
import os

import cv2
import numpy as np

import config as cfg


class VisionError(Exception):
    pass


# ------------------------------------------------------------------ Calibración de cámara
def cargar_calibracion(shape):
    """Devuelve (K, dist, origen). Usa camara.npz si existe; si no, una cámara aproximada."""
    h, w = shape[:2]
    if os.path.exists(cfg.CALIB_ARCHIVO):
        d = np.load(cfg.CALIB_ARCHIVO)
        K, dist = d["K"].astype(float).copy(), d["dist"].astype(float)
        cw, ch = (int(v) for v in d["size"])
        if (cw, ch) != (w, h):
            if abs(cw / ch - w / h) > 0.01:
                raise VisionError(f"La foto es {w}x{h} y la calibración {cw}x{ch}: distinta relación "
                                  "de aspecto. Sacar las fotos con la misma configuración.")
            s = w / cw
            K[0] *= s
            K[1] *= s
        return K, dist, "calibrada"
    f = cfg.FOCAL_FALLBACK_REL * max(w, h)
    K = np.array([[f, 0, w / 2], [0, f, h / 2], [0, 0, 1]], float)
    return K, np.zeros(5), "APROXIMADA (sin camara.npz: menos precisión)"


# ------------------------------------------------------------------ Marcadores y pose
def detectar_marcadores(img):
    """Devuelve {id: esquinas 4x2 (TL, TR, BR, BL)} solo de IDs presentes en REF_MESA."""
    d = cv2.aruco.getPredefinedDictionary(getattr(cv2.aruco, cfg.ARUCO_DICT))
    det = cv2.aruco.ArucoDetector(d, cv2.aruco.DetectorParameters())
    corners, ids, _ = det.detectMarkers(cv2.cvtColor(img, cv2.COLOR_BGR2GRAY))
    if ids is None:
        return {}
    return {int(i): c.reshape(4, 2) for i, c in zip(ids.flatten(), corners) if int(i) in cfg.REF_MESA}


def estimar_pose(img, K, dist):
    marc = detectar_marcadores(img)
    if len(marc) < cfg.MIN_MARCADORES:
        raise VisionError(f"Solo veo {len(marc)} marcadores (IDs {sorted(marc)}); "
                          f"se necesitan {cfg.MIN_MARCADORES}.")
    h = cfg.ARUCO_LADO_MM / 2
    obj, im = [], []
    for i, c in marc.items():
        cx, cy = cfg.REF_MESA[i]
        obj += [(cx - h, cy + h, 0), (cx + h, cy + h, 0), (cx + h, cy - h, 0), (cx - h, cy - h, 0)]
        im += c.tolist()
    obj, im = np.array(obj, np.float64), np.array(im, np.float64)
    ok, rvec, tvec = cv2.solvePnP(obj, im, K, dist, flags=cv2.SOLVEPNP_IPPE)
    if not ok:
        raise VisionError("solvePnP no convergió.")
    rvec, tvec = cv2.solvePnPRefineLM(obj, im, K, dist, rvec, tvec)
    proj, _ = cv2.projectPoints(obj, rvec, tvec, K, dist)
    err = float(np.sqrt(np.mean(np.sum((proj.reshape(-1, 2) - im) ** 2, axis=1))))
    if err > cfg.ERROR_REPROY_MAX_PX:
        raise VisionError(f"Error de reproyección {err:.1f} px > {cfg.ERROR_REPROY_MAX_PX}. "
                          "Revisar REF_MESA, ARUCO_LADO_MM, orientación de los marcadores o la calibración.")
    return dict(rvec=rvec, tvec=tvec, K=K, dist=dist, err=err, ids=sorted(marc), marcadores=marc)


def pixel_a_plano(px, pose, z=0.0):
    """Pixel (u, v) -> (x, y) en mm de la mesa, intersectando el rayo con el plano a altura z."""
    R, _ = cv2.Rodrigues(pose["rvec"])
    t = pose["tvec"].reshape(3)
    xn = cv2.undistortPoints(np.array([[px]], np.float64), pose["K"], pose["dist"]).reshape(2)
    d = R.T @ np.array([xn[0], xn[1], 1.0])
    C = -R.T @ t
    if abs(d[2]) < 1e-9:
        raise VisionError("Rayo paralelo al plano.")
    s = (z - C[2]) / d[2]
    if s <= 0:
        raise VisionError("El rayo no corta el plano delante de la cámara.")
    P = C + s * d
    return float(P[0]), float(P[1])


# ------------------------------------------------------------------ Transformación mesa -> robot
class TMesaRobot:
    """Rotación + traslación 2D (mínimos cuadrados) entre REF_MESA y REF_ROBOT."""

    def __init__(self):
        ids = sorted(set(cfg.REF_MESA) & set(cfg.REF_ROBOT))
        A = np.array([cfg.REF_MESA[i] for i in ids], float)
        B = np.array([cfg.REF_ROBOT[i][:2] for i in ids], float)
        ca, cb = A.mean(0), B.mean(0)
        a, b = A - ca, B - cb
        th = math.atan2((a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0]).sum(), (a * b).sum())
        c, s = math.cos(th), math.sin(th)
        self.R = np.array([[c, -s], [s, c]])
        self.t = cb - self.R @ ca
        self.theta_deg = math.degrees(th)
        res = B - (A @ self.R.T + self.t)
        self.residuo = float(np.sqrt((res ** 2).sum(1).mean()))
        if self.residuo > cfg.RESIDUO_TRANSF_MAX_MM:
            raise VisionError(f"Las referencias mesa/robot no cierran (residuo {self.residuo:.1f} mm). "
                              "Probable medida mal tomada o ejes de la mesa espejados.")

    def mesa_a_robot(self, x, y):
        p = self.R @ np.array([x, y]) + self.t
        return float(p[0]), float(p[1])

    def robot_a_mesa(self, x, y):
        p = self.R.T @ (np.array([x, y]) - self.t)
        return float(p[0]), float(p[1])


# ------------------------------------------------------------------ Bloques
def _reducir_angulo(a, cuadrado):
    return (a + 45) % 90 - 45 if cuadrado else (a + 90) % 180 - 90


def _mascara(img, marcadores):
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = np.zeros(img.shape[:2], np.uint8)
    for lo, hi in cfg.HSV_RANGOS:
        m |= cv2.inRange(hsv, np.array(lo, np.uint8), np.array(hi, np.uint8))
    k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, k)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, k)
    # los marcadores no son bloques
    mk = np.zeros_like(m)
    for c in marcadores.values():
        cv2.fillConvexPoly(mk, c.astype(np.int32), 255)
    mk = cv2.dilate(mk, np.ones((25, 25), np.uint8))
    m[mk > 0] = 0
    return m


def detectar_bloques(img, pose, T):
    H, W = img.shape[:2]
    L, A = cfg.BLOQUE_L, cfg.BLOQUE_A
    cuadrado = abs(L - A) < 2.0
    pila_mesa = T.robot_a_mesa(*cfg.PILA_XY)
    cnts, _ = cv2.findContours(_mascara(img, pose["marcadores"]), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    bloques = []
    for cnt in cnts:
        area = cv2.contourArea(cnt)
        if area < cfg.MIN_AREA_PX:
            continue
        x0, y0, w0, h0 = cv2.boundingRect(cnt)
        peri = cv2.arcLength(cnt, True)
        ap = cv2.approxPolyDP(cnt, 0.04 * peri, True)
        rect = cv2.minAreaRect(cnt)
        pts = ap.reshape(-1, 2).astype(float) if len(ap) == 4 else cv2.boxPoints(rect).astype(float)
        solidez = area / max(rect[1][0] * rect[1][1], 1.0)

        # probar los niveles posibles (altura de la cara superior) y quedarse con el que mejor da
        mejor = None
        for k in range(1, cfg.NIVEL_MAX_INICIAL + 1):
            P = np.array([pixel_a_plano(p, pose, k * cfg.BLOQUE_H) for p in pts])
            l1, l2 = np.linalg.norm(P[1] - P[0]), np.linalg.norm(P[2] - P[1])
            lo, hi = sorted((l1, l2))
            err = max(abs(lo - min(L, A)), abs(hi - max(L, A)))
            if mejor is None or err < mejor[0]:
                mejor = (err, k, P, l1, l2)
        err, k, P, l1, l2 = mejor

        motivo = ""
        if x0 <= 1 or y0 <= 1 or x0 + w0 >= W - 1 or y0 + h0 >= H - 1:
            motivo = "toca el borde de la imagen"
        elif err > cfg.TOL_DIM_MM:
            motivo = (f"mide {l1:.0f}x{l2:.0f} mm (esperado {L:.0f}x{A:.0f}): posible bloque apilado, "
                      "inclinado o varios pegados")
        elif solidez < cfg.SOLIDEZ_MIN:
            motivo = f"forma irregular (solidez {solidez:.2f})"

        cx, cy = P.mean(0)
        borde = P[1] - P[0] if (cuadrado or l1 >= l2) else P[2] - P[1]
        ang = _reducir_angulo(math.degrees(math.atan2(borde[1], borde[0])), cuadrado)
        xr, yr = T.mesa_a_robot(cx, cy)
        ang_r = _reducir_angulo(ang + T.theta_deg, cuadrado)
        M = cv2.moments(cnt)
        bloques.append(dict(
            x=float(cx), y=float(cy), ang=float(ang), x_r=xr, y_r=yr, ang_r=float(ang_r),
            nivel=k, z_top=k * cfg.BLOQUE_H, confiable=(motivo == ""), motivo=motivo,
            en_pila=math.hypot(cx - pila_mesa[0], cy - pila_mesa[1]) < cfg.PILA_RADIO,
            px=(int(M["m10"] / max(M["m00"], 1)), int(M["m01"] / max(M["m00"], 1))),
            pts_px=pts))
    return bloques


def candidatos(bloques):
    """Bloques que se pueden pickear: confiables y fuera de la pila. Más altos primero, luego más cercanos."""
    c = [b for b in bloques if b["confiable"] and not b["en_pila"]]
    return sorted(c, key=lambda b: (-b["nivel"], math.hypot(b["x_r"], b["y_r"])))


def procesar(img):
    K, dist, origen = cargar_calibracion(img.shape)
    pose = estimar_pose(img, K, dist)
    T = TMesaRobot()
    bloques = detectar_bloques(img, pose, T)
    pose["calibracion"] = origen
    return pose, T, bloques


def anotar(img, pose, bloques, ruta):
    out = img.copy()
    for i, c in pose["marcadores"].items():
        cv2.polylines(out, [c.astype(np.int32)], True, (0, 255, 0), 3)
        cv2.putText(out, f"ID{i}", tuple(c[0].astype(int)), cv2.FONT_HERSHEY_SIMPLEX, 1.2, (0, 255, 0), 3)
    for n, b in enumerate(bloques):
        col = (0, 200, 255) if b["en_pila"] else ((0, 255, 0) if b["confiable"] else (0, 0, 255))
        cv2.polylines(out, [b["pts_px"].astype(np.int32)], True, col, 3)
        txt = f"{n}: ({b['x_r']:.0f},{b['y_r']:.0f}) {b['ang_r']:.0f}deg n{b['nivel']}"
        if b["en_pila"]:
            txt += " PILA"
        cv2.putText(out, txt, (b["px"][0] - 60, b["px"][1]), cv2.FONT_HERSHEY_SIMPLEX, 0.9, col, 2)
    cv2.imwrite(ruta, out)
