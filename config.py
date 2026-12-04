"""
Configuración central del TP. Todo lo que hay que ajustar en el taller está acá.

Los valores marcados [MEDIR] son PLACEHOLDERS: hay que reemplazarlos con medidas reales.
Cuando estén todos verificados, poner CONFIG_VERIFICADA = True (sin eso, --real no corre).

Convención del sistema de la MESA (importante para los marcadores ArUco):
  - Pegar los 4 marcadores con la MISMA orientación (todos "derechos").
  - El eje +X de la mesa va hacia la derecha del marcador y +Y hacia ARRIBA del marcador
    (visto desde arriba, sistema derecho). REF_MESA da el centro de cada marcador en ese sistema.
"""
import math

# ------------------------------------------------------------------ Modo
DRY_RUN = True              # True: no manda nada al robot, solo imprime los comandos
CONFIG_VERIFICADA = False   # pasar a True recién cuando todo [MEDIR] esté medido

# ------------------------------------------------------------------ Robot
ROBOT_IP = "192.168.5.1"    # del ejemplo del profe; confirmar con ping
PORT = 29999
SPEED_FACTOR = 20           # velocidad normal (empezar bajo, subir de a poco)
SPEED_FINO = 10             # velocidad en el descenso final al bloque
TIMEOUT_MOV_S = 30.0        # tiempo máximo esperando que termine un movimiento
TOL_POS_MM = 1.5            # tolerancia para dar por llegado a un punto (mm)
TOL_ANG_DEG = 1.0           # tolerancia para dar por llegado a una pose en ángulos (grados)

# ------------------------------------------------------------------ Ventosa
DO_TIPO = "DO"              # "DO" (base), "ToolDO" (End IO) o "SetSucker": probar cuál acciona   [MEDIR]
DO_VENTOSA = 1              # número de salida digital de la ventosa                         [MEDIR]
DI_TIPO = "DI"              # "DI" o "ToolDI"
DI_VACIO = None             # entrada del sensor de vacío/presión. None = sin sensor         [MEDIR]
VALOR_VACIO_OK = 1          # valor de la entrada cuando HAY agarre                          [MEDIR]
T_AGARRE = 0.5              # s de espera tras prender la ventosa                            [MEDIR]
T_SOLTAR = 0.3              # s de espera tras apagarla                                      [MEDIR]
SIM_FALLAS_VENTOSA = 0      # solo DRY_RUN: cuántos agarres simular como fallidos (probar reintentos)

# ------------------------------------------------------------------ Bloques y visión
BLOQUE_L = 40.0             # mm                                                              [MEDIR]
BLOQUE_A = 40.0             # mm                                                              [MEDIR]
BLOQUE_H = 25.0             # mm (altura)                                                     [MEDIR]
# Rangos HSV (OpenCV: H 0-179, S 0-255, V 0-255). Lista de (min, max); rojo necesita dos.
# Poner V mínimo alto para no tomar las caras laterales (más oscuras) del bloque.          [MEDIR]
HSV_RANGOS = [((100, 120, 120), (130, 255, 255))]
MIN_AREA_PX = 400           # ignora manchas más chicas que esto
TOL_DIM_MM = 6.0            # tolerancia entre medida detectada y BLOQUE_L/A
NIVEL_MAX_INICIAL = 1       # 1 = todos los bloques arrancan sobre la mesa (caso de la consigna)
SOLIDEZ_MIN = 0.85          # área / área del rectángulo mínimo; menos = forma irregular

ARUCO_DICT = "DICT_4X4_50"
ARUCO_LADO_MM = 50.0        # lado exterior (negro) del marcador impreso
# Centro de cada marcador en el sistema de la MESA (mm), medido con regla                  [MEDIR]
REF_MESA = {0: (0.0, 0.0), 1: (200.0, 0.0), 2: (200.0, 140.0), 3: (0.0, 140.0)}
# Mismo centro, pero en el sistema del ROBOT (mm): tocar cada marcador con la ventosa      [MEDIR]
REF_ROBOT = {0: (170.0, -70.0), 1: (370.0, -70.0), 2: (370.0, 70.0), 3: (170.0, 70.0)}
MIN_MARCADORES = 3          # mínimo de marcadores visibles para aceptar la foto
ERROR_REPROY_MAX_PX = 3.0   # si solvePnP reproyecta peor que esto, se aborta
RESIDUO_TRANSF_MAX_MM = 3.0 # si mesa->robot no cierra mejor que esto, hay una medida mal

CALIB_ARCHIVO = "camara.npz"  # lo genera calibrar_camara.py
FOCAL_FALLBACK_REL = 0.72     # si no hay calibración: f = 0.72 * lado mayor de la imagen (aprox. celular)

# ------------------------------------------------------------------ Movimiento
Z_MESA = 0.0                # Z (sistema robot) con la punta de la ventosa tocando la mesa    [MEDIR]
Z_SEGURA = 200.0            # Z de desplazamiento, mayor que la pila + margen                 [MEDIR]
Z_APROX_MM = 30.0           # altura de aproximación sobre el punto de contacto
CONTACTO_EXTRA_MM = 0.0     # negativo = aprieta un poco más (compresión de la ventosa)
MARGEN_SOLTAR_MM = 2.0      # al apilar, suelta a esta altura sobre la pila
ORIENTACION = (180.0, 0.0, 0.0)  # rx, ry, rz con el efector apuntando hacia abajo (ejemplo profe) [MEDIR]
SIGNO_RZ = 1                # poner -1 si el bloque se alinea girando para el lado contrario
R_MIN = 120.0               # radio mínimo alcanzable desde la base (mm)                      [MEDIR]
R_MAX = 430.0               # máx. según ficha: 450 mm; dejar margen
REPOSO_JOINTS = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)  # grados J1..J6, fuera del campo de la cámara [MEDIR]
PILA_XY = (420.0, 0.0)      # x, y de la pila en el sistema ROBOT                             [MEDIR]
PILA_RADIO = 60.0           # mm: bloques detectados dentro de este radio se consideran "pila"

# ------------------------------------------------------------------ Tarea
AUTO_APILAR = True          # True: apila todos los bloques que detecte
N_BLOQUES = 3               # si AUTO_APILAR = False, cuántos apilar
MAX_BLOQUES_AUTO = 5        # tope de seguridad en modo automático (condiciona Z_SEGURA)
MAX_REINTENTOS = 3          # reintentos de agarre por bloque
ESPERA_REINTENTO_S = 3.0
FOTO_CADA_PICK = True       # volver a fotografiar después de cada pila

# ------------------------------------------------------------------ Cámara / salida
FUENTE_FOTO = "archivo"     # "archivo": te pide la ruta de la foto; "camara": cv2.VideoCapture
ARCHIVO_FOTO = None         # si se fija, siempre usa esa foto (pruebas)
CAMARA_ID = 0               # índice o URL (ej: app tipo IP Webcam del celular)
CARPETA_SALIDA = "salidas"  # fotos originales y anotadas de cada corrida


def validar_config(real=False):
    """Chequeos de coherencia antes de arrancar. Lanza ValueError con todos los problemas."""
    errs = []
    n_max = MAX_BLOQUES_AUTO if AUTO_APILAR else N_BLOQUES
    z_min = Z_MESA + (n_max + 1) * BLOQUE_H + 30.0
    if Z_SEGURA < z_min:
        errs.append(f"Z_SEGURA={Z_SEGURA} es baja: con {n_max} bloques debe ser >= {z_min:.0f} "
                    "(el bloque colgado de la ventosa no debe rozar la pila).")
    if set(REF_MESA) != set(REF_ROBOT):
        errs.append("REF_MESA y REF_ROBOT deben tener los mismos IDs.")
    if len(REF_MESA) < MIN_MARCADORES:
        errs.append("Hay menos referencias que MIN_MARCADORES.")
    r = math.hypot(*PILA_XY)
    if not (R_MIN <= r <= R_MAX):
        errs.append(f"La pila ({PILA_XY}) está a r={r:.0f} mm, fuera de [{R_MIN}, {R_MAX}].")
    if real and not CONFIG_VERIFICADA:
        errs.append("CONFIG_VERIFICADA=False: hay valores [MEDIR] sin confirmar. "
                    "No se corre en modo real así.")
    if errs:
        raise ValueError("Configuración inválida:\n - " + "\n - ".join(errs))
