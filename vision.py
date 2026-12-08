"""
Visión: foto -> discos en mm del sistema del robot.

1) Detecta las 4 esquinas de la tabla de corte en CADA foto (la cámara puede moverse).
2) Con ellas: píxel -> mm de la grilla, y posición de la cámara (para corregir la altura de los discos).
3) grilla -> robot con la calibración de calibrar_tabla.py (vale mientras la tabla no se mueva).
La foto debe tener la base del robot arriba (cámara girada menos de ~30° respecto de la tabla).
"""
import json
import math
import os

import cv2
import numpy as np

import config as cfg


class VisionError(Exception):
    pass


# ------------------------------------------------------------------ Calibración grilla -> robot
def ajustar_afin(grilla_mm, robot_mm):
    """Mínimos cuadrados. Devuelve (A de 2x3, errores por punto en mm, escalas)."""
    g = np.array(grilla_mm, float)
    r = np.array(robot_mm, float)
    if len(g) < 3:
        raise VisionError("Se necesitan al menos 3 puntos (ideal 4).")
    M = np.c_[g, np.ones(len(g))]
    if np.linalg.matrix_rank(M) < 3:
        raise VisionError("Los puntos están alineados.")
    A = np.linalg.lstsq(M, r, rcond=None)[0].T
    return A, np.linalg.norm(M @ A.T - r, axis=1), np.linalg.svd(A[:, :2])[1]


def grilla_a_robot(A, p):
    return np.array(A) @ np.array([p[0], p[1], 1.0])


def cargar_calibracion(archivo=None):
    archivo = archivo or cfg.CALIB_ARCHIVO
    if not os.path.exists(archivo):
        raise VisionError(f"No existe {archivo}. Correr calibrar_tabla.py primero.")
    with open(archivo) as f:
        d = json.load(f)
    d["A"] = np.array(d["A"])
    return d


# ------------------------------------------------------------------ Tabla
def esquinas_tabla(img):
    """Esquinas exteriores de la tabla en píxeles: arriba-izq, arriba-der, abajo-der, abajo-izq."""
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    m = cv2.inRange(hsv, np.array(cfg.TABLA_HSV[0]), np.array(cfg.TABLA_HSV[1]))
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((15, 15), np.uint8))
    cnts, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    if not cnts or cv2.contourArea(max(cnts, key=cv2.contourArea)) < 0.15 * m.size:
        raise VisionError("No encuentro la tabla de corte en la foto.")
    p = max(cnts, key=cv2.contourArea).reshape(-1, 2).astype(float)
    s, d = p[:, 0] + p[:, 1], p[:, 0] - p[:, 1]
    q = [p[s.argmin()], p[d.argmax()], p[s.argmax()], p[d.argmin()]]      # aproximadas

    lineas = []
    for i in range(4):                       # una recta por lado, descartando lo que tape el borde
        a, b = q[i], q[(i + 1) % 4]
        u = (b - a) / np.linalg.norm(b - a)
        t = (p - a) @ u / np.linalg.norm(b - a)
        dist = np.abs((p - a) @ np.array([-u[1], u[0]]))
        lado = p[(t > 0.08) & (t < 0.92) & (dist < 30)].astype(np.float32)
        if len(lado) < 50:
            raise VisionError("No se ve bien un borde de la tabla (¿tapado o fuera de la foto?).")
        rng, mejor = np.random.default_rng(0), None          # RANSAC: la recta con más puntos
        for i1, i2 in rng.integers(0, len(lado), (300, 2)):
            v = lado[i2] - lado[i1]
            if np.linalg.norm(v) < 100:
                continue
            v = v / np.linalg.norm(v)
            dentro = np.abs((lado - lado[i1]) @ np.array([-v[1], v[0]])) < 2.5
            if mejor is None or dentro.sum() > mejor.sum():
                mejor = dentro
        if mejor is None:
            raise VisionError("No se pudo ajustar un borde de la tabla.")
        vx, vy, x0, y0 = cv2.fitLine(lado[mejor], cv2.DIST_L2, 0, 0.01, 0.01).ravel()
        lineas.append((np.array([x0, y0], float), np.array([vx, vy], float)))

    def cruce(l1, l2):
        (p1, v1), (p2, v2) = l1, l2
        t = np.linalg.solve(np.c_[v1, -v2], p2 - p1)[0]
        return p1 + t * v1

    return np.array([cruce(lineas[i - 1], lineas[i]) for i in range(4)], np.float32)


def matriz_camara(shape):
    f = cfg.F_PX * shape[1] / 1920
    return np.array([[f, 0, shape[1] / 2], [0, f, shape[0] / 2], [0, 0, 1]], float)


def ver_tabla(img):
    """Devuelve dict con H (píxel -> grilla mm), nadir (mm de grilla bajo la cámara) y altura de la cámara."""
    px = esquinas_tabla(img)
    marco = np.array(cfg.MARCO_MM, np.float32)
    H = cv2.getPerspectiveTransform(px, marco)
    obj = np.c_[marco, np.zeros(4)].astype(float)
    K = matriz_camara(img.shape)
    ok, rvec, tvec = cv2.solvePnP(obj, px.astype(float), K, None, flags=cv2.SOLVEPNP_ITERATIVE)
    err = np.linalg.norm(cv2.projectPoints(obj, rvec, tvec, K, None)[0].reshape(-1, 2) - px, axis=1).max()
    if not ok or err > 8:
        raise VisionError(f"Las esquinas detectadas no corresponden a la tabla (error {err:.0f} px).")
    C = -cv2.Rodrigues(rvec)[0].T @ tvec.ravel()
    return dict(H=H, nadir=C[:2], altura_cam=float(abs(C[2])), esquinas=px, error_px=float(err))


def _transformar(M, pts):
    return cv2.perspectiveTransform(np.array(pts, np.float64).reshape(-1, 1, 2), M).reshape(-1, 2)


def poligono_grilla(tabla, margen=3.0):
    w, h = cfg.GRILLA_MM
    g = [(-margen, -margen), (w + margen, -margen), (w + margen, h + margen), (-margen, h + margen)]
    return _transformar(np.linalg.inv(tabla["H"]), g).astype(np.int32)


# ------------------------------------------------------------------ Discos y obstáculos
def detectar_objetos(img, tabla, A, pila=None):
    """
    Devuelve (discos, obstaculos). `pila` = centro de la torre en mm de grilla cuando ya está empezada:
    lo que se vea ahí es la torre (no es disco a levantar ni obstáculo).
    """
    roi = np.zeros(img.shape[:2], np.uint8)
    cv2.fillPoly(roi, [poligono_grilla(tabla)], 255)
    hsv = cv2.cvtColor(img, cv2.COLOR_BGR2HSV)
    fondo = cv2.inRange(hsv, np.array(cfg.ALFOMBRA_HSV[0]), np.array(cfg.ALFOMBRA_HSV[1]))
    m = cv2.bitwise_and(cv2.bitwise_not(fondo), roi)
    ap = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (cfg.APERTURA_PX, cfg.APERTURA_PX))
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, ap)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (7, 7)))
    roi_int = cv2.erode(roi, np.ones((5, 5), np.uint8))
    color = None
    if cfg.DISCO_HSV:
        color = cv2.inRange(hsv, np.array(cfg.DISCO_HSV[0]), np.array(cfg.DISCO_HSV[1]))

    Hc, nadir = tabla["altura_cam"], tabla["nadir"]
    discos, obstaculos = [], []
    for cnt in cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]:
        if cv2.contourArea(cnt) < cfg.MIN_AREA_PX:
            continue
        M = cv2.moments(cnt)
        centro_px = (M["m10"] / M["m00"], M["m01"] / M["m00"])
        t = _transformar(tabla["H"], cnt.reshape(-1, 2)).astype(np.float32)   # contorno en mm de la mesa
        corto, largo = sorted(cv2.minAreaRect(t)[1])
        area = cv2.contourArea(t)
        convexo = area / max(cv2.contourArea(cv2.convexHull(t)), 1.0)
        lleno = area / max(corto * largo, 1.0)          # disco ≈ 0.79-0.85, rectángulo ≈ 1

        # el ancho de la mancha es el diámetro visto "agrandado" por estar más cerca de la cámara
        diam = min(cfg.DISCOS, key=lambda d: abs(corto - d * Hc / (Hc - cfg.DISCOS[d])))
        altura = cfg.DISCOS[diam]
        # la mancha incluye tapa y costado: su centro corresponde a la media altura
        p = nadir + (_transformar(tabla["H"], [centro_px])[0] - nadir) * (Hc - altura / 2) / Hc
        if pila is not None and float(np.linalg.norm(p - pila)) < cfg.PILA_RADIO_MM:
            continue

        blob = np.zeros(img.shape[:2], np.uint8)
        cv2.drawContours(blob, [cnt], -1, 255, -1)
        motivo = ""
        if (blob > 0)[roi_int == 0].any():
            motivo = "sale de la grilla"
        elif color is not None and float((color[blob > 0] > 0).mean()) < cfg.FRACCION_COLOR:
            motivo = "no es del color de los discos"
        elif abs(corto - diam * Hc / (Hc - altura)) > cfg.TOL_DIAM_MM:
            motivo = f"tamaño que no coincide con ningún disco (ancho {corto:.0f} mm)"
        elif largo / max(corto, 1.0) > 1.35 or convexo < 0.93 or not 0.70 <= lleno <= 0.90:
            motivo = "forma que no es de disco (¿dos pegados, una mano, otro objeto?)"

        comun = dict(cnt=cnt, px=(int(centro_px[0]), int(centro_px[1])), motivo=motivo)
        if motivo:          # no es un disco: obstáculo. Se usa la huella vista (incluye los costados: de más)
            q = _transformar(tabla["H"], [centro_px])[0]
            obstaculos.append(dict(cnt_mm=t, grilla_cm=(float(q[0]) / 10, float(q[1]) / 10), **comun))
        else:
            x, y = grilla_a_robot(A, p)
            discos.append(dict(x_r=float(x), y_r=float(y), diam=diam, altura=altura, ancho=float(corto),
                               p=p, grilla_cm=(float(p[0]) / 10, float(p[1]) / 10), confiable=True, **comun))

    for d in discos:        # discos demasiado pegados a un obstáculo: no se levantan
        if any(distancia(o, d["p"]) < d["diam"] / 2 + cfg.DIST_OBSTACULO_MM for o in obstaculos):
            d["confiable"], d["motivo"] = False, "pegado a un obstáculo"
    return discos, obstaculos


def distancia(obstaculo, p):
    """mm desde el punto p (grilla) hasta el borde del obstáculo (0 si está adentro)."""
    return max(0.0, -cv2.pointPolygonTest(obstaculo["cnt_mm"], (float(p[0]), float(p[1])), True))


def candidatos(discos):
    """Discos que se pueden levantar: primero los más grandes (van abajo), a igual tamaño el más cercano."""
    c = [d for d in discos if d["confiable"]]
    return sorted(c, key=lambda d: (-d["diam"], math.hypot(d["x_r"], d["y_r"])))


# ------------------------------------------------------------------ Lugar de la torre
def estorbo(lugar, base, discos, obstaculos):
    """Por qué no se puede armar la torre en `lugar` (mm de grilla). "" = está libre."""
    radio = base["diam"] / 2
    for d in discos:
        if d is not base and np.linalg.norm(d["p"] - lugar) < radio + d["diam"] / 2 + cfg.PILA_HOLGURA_MM:
            return f"hay un disco Ø{d['diam']:.0f}"
    if any(distancia(o, lugar) < radio + cfg.DIST_OBSTACULO_MM for o in obstaculos):
        return "hay un obstáculo"
    return ""


def elegir_pila(base, discos, obstaculos, A):
    """Primer lugar de cfg.PILA_LUGARES_CM libre y alcanzable. Devuelve (nº, mm grilla, (x, y) robot)."""
    motivos = []
    for i, c in enumerate(cfg.PILA_LUGARES_CM):
        lugar = np.array(c) * 10
        xy = grilla_a_robot(A, lugar)
        r = math.hypot(*xy)
        m = estorbo(lugar, base, discos, obstaculos)
        if not cfg.R_MIN <= r <= cfg.R_MAX:
            m = f"fuera de alcance (r={r:.0f} mm)"
        if not m:
            return i, lugar, (float(xy[0]), float(xy[1]))
        motivos.append(f"T{i + 1}: {m}")
    raise VisionError("No hay lugar libre para la torre. " + "; ".join(motivos))


def procesar(img, calib, pila=None):
    tabla = ver_tabla(img)
    discos, obstaculos = detectar_objetos(img, tabla, calib["A"], pila)
    return tabla, discos, obstaculos


def describir(discos, obstaculos):
    lineas = []
    for n, d in enumerate(discos):
        lineas.append(f"   disco {n}: Ø{d['diam']:.0f} (ancho visto {d['ancho']:.0f})  col {d['grilla_cm'][0]:.1f} "
                      f"fila {d['grilla_cm'][1]:.1f}  robot=({d['x_r']:.1f}, {d['y_r']:.1f}) "
                      f"r={math.hypot(d['x_r'], d['y_r']):.0f} -> " + ("ok" if d["confiable"] else "NO: " + d["motivo"]))
    for n, o in enumerate(obstaculos):
        lineas.append(f"   obstáculo {n}: col {o['grilla_cm'][0]:.1f} fila {o['grilla_cm'][1]:.1f} ({o['motivo']})")
    return "\n".join(lineas)


def anotar(img, tabla, discos, obstaculos, ruta, elegido=None):
    out = img.copy()
    cv2.polylines(out, [tabla["esquinas"].astype(np.int32)], True, (0, 255, 255), 2)
    cv2.polylines(out, [poligono_grilla(tabla, 0)], True, (255, 200, 0), 2)
    ang = np.linspace(0, 2 * math.pi, 90)
    for i, c in enumerate(cfg.PILA_LUGARES_CM):
        aro = np.c_[c[0] * 10 + 60 * np.cos(ang), c[1] * 10 + 60 * np.sin(ang)]
        q = _transformar(np.linalg.inv(tabla["H"]), aro).astype(np.int32)
        cv2.polylines(out, [q], True, (255, 255, 255), 4 if i == elegido else 1)
        cv2.putText(out, f"T{i + 1}", tuple(map(int, q.mean(0) - (20, -45))), cv2.FONT_HERSHEY_SIMPLEX, 0.8,
                    (255, 255, 255), 2)
    for n, d in enumerate(discos):
        col = (0, 255, 0) if d["confiable"] else (0, 165, 255)
        cv2.drawContours(out, [d["cnt"]], -1, col, 3)
        cv2.circle(out, d["px"], 6, col, -1)
        cv2.putText(out, f"{n}: D{d['diam']:.0f}", (d["px"][0] - 50, d["px"][1] - 14),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.8, col, 2)
    for o in obstaculos:
        cv2.drawContours(out, [o["cnt"]], -1, (0, 0, 255), 3)
        cv2.putText(out, "OBSTACULO", (o["px"][0] - 70, o["px"][1]), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 255), 2)
    cv2.imwrite(ruta, out)
