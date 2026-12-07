"""
Configuración central del TP. Todo lo que hay que ajustar en el taller está acá.

Los valores marcados [MEDIR] son PLACEHOLDERS: hay que reemplazarlos con medidas reales.
Cuando estén todos verificados, poner CONFIG_VERIFICADA = True (sin eso, --real no corre).

Sistema de coordenadas: TODO se trabaja en el sistema del ROBOT (mm). La homografía
(calibrar_homografia.py) lleva directo píxel -> (x, y) del robot, con la cámara fija.
"""
import math

# ------------------------------------------------------------------ Modo
DRY_RUN = True              # True: no manda nada al robot, solo imprime los comandos
CONFIG_VERIFICADA = False   # pasar a True recién cuando todo [MEDIR] esté medido

# ------------------------------------------------------------------ Robot
ROBOT_IP = "192.168.5.1"    # confirmado en el taller (puerto 29999)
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

# ------------------------------------------------------------------ Cajas (el código NO depende de un tamaño exacto)
# Cualquier figura simple (rectángulo) dentro de estos rangos se levanta por su centroide.
# Las medidas de la mancha vienen infladas ~10-25 mm por las caras laterales: los rangos son amplios a propósito.
LADO_MIN_MM = 20.0          # lado corto mínimo de la mancha (menos = ruido / marca)
LADO_MAX_MM = 200.0         # lado largo máximo (más = objeto ajeno)
AREA_MAX_MM2 = 11000.0      # área máxima de una mancha; más = probablemente dos cajas pegadas   [AJUSTAR]
SOLIDEZ_MIN = 0.85          # área / área del rectángulo mínimo; menos = forma irregular
MIN_AREA_PX = 800           # ignora manchas más chicas que esto
ORDEN_PICK = "grande"       # "grande": la de mayor área primero (queda abajo en la pila, más estable); "cerca": la más cercana a la base

# Alturas: la foto cenital no las da. Con sensor de vacío se miden al agarrar (ver robot.pick).
ALTURA_MAX_CAJA = 55.0      # altura de la caja más alta esperada (mm), con margen              [MEDIR]
ALTURA_MIN_CAJA = 15.0      # no se baja de acá buscando contacto (protege la alfombra)
ALTURA_FIJA = 50.0          # SOLO si no hay sensor (DI_VACIO=None): altura que se asume para todas
PASO_BUSQUEDA_MM = 2.0      # bajada de a este paso mientras se busca el contacto
SIM_ALTURA_CAJA = 50.0      # solo DRY_RUN con sensor: altura simulada de la caja a agarrar

# ------------------------------------------------------------------ Visión (cámara fija + homografía)
# Color de la alfombra (OpenCV: H 0-179, S 0-255, V 0-255). Medido en la foto del taller: H~91, S~118, V~129.
# Todo lo que NO sea de este color, dentro de la zona de trabajo, se considera bloque.
ALFOMBRA_HSV = ((75, 50, 20), (105, 255, 255))
APERTURA_PX = 11            # borra detalles finos (líneas de la cuadrícula, números); debe ser < ancho de un bloque
# Zona de trabajo en píxeles (polígono). Solo se buscan bloques acá; deja afuera cintas, bordes, personas.
# Valores para la foto de 1920x1080 del taller (interior de la cuadrícula).
ROI_PX = [(500, 170), (1635, 170), (1635, 950), (500, 950)]
HOMOGRAFIA_ARCHIVO = "homografia.npz"       # lo genera calibrar_homografia.py
CALIB_PUNTOS_ARCHIVO = "calib_puntos.json"  # puntos de calibración (se pueden ir agregando)
HULL_EXPANSION = 1.25                       # la zona calibrada se agranda 25% alrededor de los puntos
RESIDUO_HOMOGRAFIA_MAX_MM = 6.0             # si la calibración da peor que esto, se avisa (la ventosa tolera ~±15 mm en una cara de 50 mm)

# ------------------------------------------------------------------ Movimiento
Z_MESA = 0.0                # Z (sistema robot) con la punta de la ventosa tocando la alfombra [MEDIR] (alfombra ~2 mm)
Z_SEGURA = 260.0            # Z de desplazamiento: mayor que la pila completa + caja en mano  [MEDIR]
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
MAX_BLOQUES_AUTO = 3        # tope de seguridad en modo automático (condiciona Z_SEGURA)
MAX_REINTENTOS = 3          # reintentos de agarre por bloque
ESPERA_REINTENTO_S = 3.0
FOTO_CADA_PICK = True       # volver a fotografiar después de cada pila

# ------------------------------------------------------------------ Cámara / salida
FUENTE_FOTO = "camara"      # "camara": webcam USB (C920); "archivo": te pide la ruta de la foto
ARCHIVO_FOTO = None         # si se fija, siempre usa esa foto (pruebas)
CAMARA_ID = 1               # índice de la cámara (probar 1 o 2 si abre la webcam de la notebook)
RESOLUCION = (1920, 1080)   # la calibración vale SOLO para esta resolución
CARPETA_SALIDA = "salidas"  # fotos originales y anotadas de cada corrida


def validar_config(real=False):
    """Chequeos de coherencia antes de arrancar. Lanza ValueError con todos los problemas."""
    errs = []
    n_max = MAX_BLOQUES_AUTO if AUTO_APILAR else N_BLOQUES
    z_min = Z_MESA + (n_max + 1) * ALTURA_MAX_CAJA + 30.0
    if Z_SEGURA < z_min:
        errs.append(f"Z_SEGURA={Z_SEGURA} es baja: con {n_max} cajas de hasta {ALTURA_MAX_CAJA} mm debe ser >= "
                    f"{z_min:.0f} (la caja colgada de la ventosa no debe rozar la pila).")
    r = math.hypot(*PILA_XY)
    if not (R_MIN <= r <= R_MAX):
        errs.append(f"La pila ({PILA_XY}) está a r={r:.0f} mm, fuera de [{R_MIN}, {R_MAX}].")
    if len(ROI_PX) < 3:
        errs.append("ROI_PX necesita al menos 3 puntos.")
    if real and not CONFIG_VERIFICADA:
        errs.append("CONFIG_VERIFICADA=False: hay valores [MEDIR] sin confirmar. "
                    "No se corre en modo real así.")
    if errs:
        raise ValueError("Configuración inválida:\n - " + "\n - ".join(errs))
