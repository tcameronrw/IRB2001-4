# Segmentación HSV
AREA_MINIMA_PX = 1
TAM_KERNEL = 3

# Formato: nombre, color de visualización BGR, umbrales HSV.
RANGOS_INICIALES = [
    ("DELANTE", (255, 0, 0), {"H": [112, 126], "S": [206, 255], "V": [202, 255]}),
    ("ATRAS", (0, 0, 255), {"H": [170, 10], "S": [85, 255], "V": [60, 255]}),
    ("BALON", (0, 255, 255), {"H": [20, 40], "S": [85, 255], "V": [90, 255]}),
]

# Distancia entre el centro de delante y el balón.
DISTANCIA_SEGURA_PX = 45.0

# Ganancias
KP_GIRO = 0.07579
KI_GIRO = 0.000
KD_GIRO = 0.00012
KP_AVANCE = 0.09049
KI_AVANCE = 0.0
KD_AVANCE = 0.00289

# Límites de velocidad de rueda (rad/s)
MAX_AVANCE = 150.0
MAX_GIRO = 50.0

# Histéresis temporal
TOLERANCIA_ANGULO_GRADOS = 1.5
FRAMES_ALINEADO = 2
VELOCIDAD_GIRO_CASI_CERO = 0.3

TOLERANCIA_DISTANCIA_PX = 1.0
FRAMES_DETENIDO = 1
VELOCIDAD_AVANCE_CASI_CERO = 0.13

# Parámetros robot
OFFSET_FRENTE_PX = 0.0
ESCALA_VELOCIDAD_FISICA = 1.0
MAX_RPM_FISICO = 100.0
RAMPA_RPM_POR_S = 45.0
INTERVALO_ENVIO_BT_S = 0.15
MAX_SIN_ACK_S = 0.9
MAX_DT_CONTROL_S = 0.5
TIEMPO_MAX_SIN_DETECCION_S = 2.0

# Geometría en unidades físicas
DIAMETRO_MARCADOR_CM = 7.2
DIAMETRO_REFERENCIA_PX = 38.0
DISTANCIA_SEGURA_CM = 5.6
FRAMES_CALIBRACION = 6
RANGO_VERDE_HSV = ((35, 35, 30), (95, 255, 255))
LADO_ARCO_PROPIO = "azul"

# Convención y control E4
SIGNO_AVANCE_E4 = 1.0
SIGNO_GIRO_E4 = -1.0
MAX_AVANCE_E4 = 2.0          # rad/s
MAX_GIRO_E4 = 1.5            # rad/s en giro amplio
MIN_GIRO_E4 = 0.38           # rad/s en ajuste fino (evita sobrepaso y oscilación)
KP_POSICION_E4 = 0.45        # rad/s por cm
KP_ANGULO_E4 = 0.07579
KP_GIRO_EMPUJE_E4 = 0.032    # rad/s por grado de corrección suave mientras empuja
MAX_GIRO_EMPUJE_E4 = 0.65    # límite de giro diferencial durante el empuje
TOL_POSICION_CM = 2.0
TOL_ANGULO_E4 = 8.0
RADIO_ROBOT_CM = 7.5
MARGEN_BORDE_CM = 1.5
SEPARACION_PREPARACION_CM = 3.5
VELOCIDAD_EMPUJE = 2.0
VELOCIDAD_GOLPE = 5.0
TIEMPO_GOLPE_S = 0.75
TIEMPO_OBSERVACION_GOLPE_S = 3.0
TIMEOUT_RUTINA_S = 35.0

# Colores de cancha
RANGO_ARCO_AZUL = {"H": [95, 140], "S": [18, 115], "V": [30, 105]}
RANGO_ARCO_ROJO = {"H": [145, 179], "S": [65, 200], "V": [40, 135]}


def rangos_colores(lado_propio=None):
    lado_propio = LADO_ARCO_PROPIO if lado_propio is None else lado_propio
    azul = ((255, 140, 70), RANGO_ARCO_AZUL)
    rojo = ((130, 65, 230), RANGO_ARCO_ROJO)
    propio, enemigo = (azul, rojo) if lado_propio == "azul" else (rojo, azul)
    bajo, alto = RANGO_VERDE_HSV
    borde = {c: [bajo[i], alto[i]] for i, c in enumerate("HSV")}
    return RANGOS_INICIALES + [
        ("ARCO_PROPIO", *propio),
        ("ARCO_ENEMIGO", *enemigo),
        ("BORDE", (65, 220, 90), borde),
    ]