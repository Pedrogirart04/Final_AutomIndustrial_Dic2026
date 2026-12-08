"""
Configuración central del TP. Todo lo que hay que ajustar en el taller está acá.

Los valores marcados [MEDIR] son PLACEHOLDERS: hay que reemplazarlos con medidas reales.
Cuando estén todos verificados, poner CONFIG_VERIFICADA = True (sin eso, --real no corre).

Sistema de coordenadas: TODO se trabaja en el sistema del ROBOT (mm). La tabla de corte es la
referencia: en cada foto se detectan sus esquinas (píxel -> mm de la grilla), y calibrar_tabla.py
(una sola vez) da la relación grilla -> robot.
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
DO_TIPO = "DOInstant"       # "DOInstant" (base) o "ToolDOInstant" (extremo del brazo)          [MEDIR]
DO_VENTOSA = 1              # número de salida digital de la ventosa                         [MEDIR]
DI_TIPO = "DI"              # "DI" o "ToolDI"
DI_VACIO = None             # entrada del sensor de vacío/presión. None = sin sensor         [MEDIR]
VALOR_VACIO_OK = 1          # valor de la entrada cuando HAY agarre                          [MEDIR]
T_AGARRE = 0.5              # s de espera tras prender la ventosa                            [MEDIR]
T_SOLTAR = 0.3              # s de espera tras apagarla                                      [MEDIR]
SIM_FALLAS_VENTOSA = 0      # solo DRY_RUN: cuántos agarres simular como fallidos (probar reintentos)

# ------------------------------------------------------------------ Discos
DISCOS = {60.0: 20.0, 120.0: 40.0}   # diámetro (mm): altura (mm). Agregar/cambiar tipos acá
TOL_DIAM_MM = 18.0          # diferencia máxima entre el diámetro medido y uno de la tabla DISCOS
MAX_DISCOS = 3              # cuántos discos se apilan como máximo
DISCO_HSV = ((8, 60, 60), (35, 255, 255))   # color ocre de los discos. None = no mirar el color      [MEDIR]
FRACCION_COLOR = 0.5        # parte de la mancha que tiene que ser de ese color
MIN_AREA_PX = 600           # ignora manchas más chicas (ruido, marcas)

# ------------------------------------------------------------------ Obstáculos (todo lo que no sea un disco)
ALTURA_OBSTACULO_MAX = 120.0   # mm: el obstáculo más alto que puede haber. CAMBIAR ACÁ
DIST_OBSTACULO_MM = 30.0       # un disco (o la torre) a menos de esto de un obstáculo no se usa

# ------------------------------------------------------------------ Tabla de corte (referencia de la cámara)
GRILLA_MM = (570.0, 410.0)  # cuadrícula impresa: 57 x 41 cm. Origen: cruce 0,0 (arriba a la izquierda en la foto)
MARCO_MM = [(-15.0, -21.6), (582.2, -20.9), (583.4, 427.9), (-15.6, 428.1)]          # esquinas exteriores de la tabla, en mm de la grilla (medidas en la foto del taller)
TABLA_HSV = ((75, 65, 20), (105, 255, 255))   # color para encontrar el borde de la tabla
ALFOMBRA_HSV = ((75, 50, 20), (105, 255, 255)) # lo que NO sea de este color, sobre la grilla, es un objeto
APERTURA_PX = 11            # borra las líneas de la cuadrícula
F_PX = 1400.0               # distancia focal aproximada de la C920 a 1920x1080 (corrige la altura de los discos)
CALIB_ARCHIVO = "tabla_robot.json"             # lo genera calibrar_tabla.py

# ------------------------------------------------------------------ Movimiento
Z_MESA = 0.0                # se completa solo desde la calibración
Z_SEGURA = 0.0              # se completa solo: Z_MESA + ALTURA_SEGURA
MARGEN_VUELO_MM = 30.0      # margen sobre el obstáculo (o la torre) al trasladarse con un disco
# mm sobre la mesa para trasladarse: lo más alto (obstáculo o torre) + disco en mano + margen
ALTURA_SEGURA = max(ALTURA_OBSTACULO_MAX, (MAX_DISCOS - 1) * max(DISCOS.values())) + max(DISCOS.values()) + MARGEN_VUELO_MM
Z_APROX_MM = 30.0           # altura de aproximación sobre el punto de contacto
CONTACTO_EXTRA_MM = 0.0     # negativo = aprieta un poco más (compresión de la ventosa)
MARGEN_SOLTAR_MM = 2.0      # al apilar, suelta a esta altura sobre la pila
BUSQUEDA_MM = 6.0           # solo con sensor: cuánto más abajo buscar el contacto
PASO_BUSQUEDA_MM = 2.0
ORIENTACION = (180.0, 0.0, 0.0)  # rx, ry, rz con el efector hacia abajo                           [MEDIR]
R_MIN = 120.0               # radio mínimo desde el eje de la base; los traslados lo rodean       [MEDIR]
R_MAX = 400.0               # radio máximo con la ventosa hacia abajo                             [MEDIR]
REPOSO_JOINTS = (0.0, 0.0, 0.0, 0.0, 0.0, 0.0)  # grados J1..J6, sin tapar la tabla                [MEDIR]
# Lugares posibles de la torre (columna, fila), en orden de preferencia: se usa el primero libre
PILA_LUGARES_CM = [(6.5, 6.5), (40.0, 6.5), (6.5, 24.0)]
PILA_HOLGURA_MM = 10.0      # espacio mínimo entre otro disco y el que va en la base de la torre
PILA_RADIO_MM = 70.0        # con la torre empezada, lo detectado a menos de esto de su centro es la torre
PILA_XY = (0.0, 0.0)        # se completa solo al elegir el lugar

# ------------------------------------------------------------------ Tarea
MAX_REINTENTOS = 3          # reintentos de agarre
ESPERA_REINTENTO_S = 3.0
FOTO_CADA_PICK = True       # foto después de cada disco (y verifica que ya no esté en su lugar)
VERIFICAR_CON_FOTO = True

# ------------------------------------------------------------------ Cámara / salida
FUENTE_FOTO = "camara"      # "camara": webcam USB (C920); "archivo": te pide la ruta de la foto
ARCHIVO_FOTO = None         # si se fija, siempre usa esa foto (pruebas)
CAMARA_ID = 1               # índice de la cámara (probar 1 o 2 si abre la webcam de la notebook)
RESOLUCION = (1920, 1080)   # la calibración vale SOLO para esta resolución
CARPETA_SALIDA = "salidas"  # fotos originales y anotadas de cada corrida


def aplicar_calibracion(z_mesa):
    global Z_MESA, Z_SEGURA
    Z_MESA, Z_SEGURA = z_mesa, z_mesa + ALTURA_SEGURA


def validar_config(real=False):
    """Chequeos de coherencia. Lanza ValueError."""
    errs = []
    if not PILA_LUGARES_CM:
        errs.append("PILA_LUGARES_CM está vacío.")
    if REPOSO_JOINTS == (0.0,) * 6 and real:
        print("[AVISO] REPOSO_JOINTS sigue en cero (brazo vertical). Conviene definir el reposo (paso 7).")
    if real and not CONFIG_VERIFICADA:
        errs.append("CONFIG_VERIFICADA=False: hay valores [MEDIR] sin confirmar. No se corre en modo real así.")
    if errs:
        raise ValueError("Configuración inválida:\n - " + "\n - ".join(errs))
