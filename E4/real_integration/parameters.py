# Segmentación HSV
AREA_MINIMA_PX = 80
TAM_KERNEL = 3

# Formato: nombre, color de visualización BGR, umbrales HSV.
RANGOS_INICIALES = [
    ("DELANTE", (255, 0, 0), {"H": [112, 126], "S": [206, 255], "V": [202, 255]}),
    ("ATRAS", (0, 0, 255), {"H": [170, 10], "S": [85, 255], "V": [60, 255]}),
    ("BALON", (0, 255, 255), {"H": [20, 40], "S": [85, 255], "V": [90, 255]}),
]

# Distancia entre el centro de delante y el balón.
DISTANCIA_SEGURA_PX = 10.0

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

# Signo aplicado a la salida del PID de avance: -1.0 => u > 0 = avanzar (convención de
# comunicacion.py y del simulador Webots). Si el robot real retrocede, invertir aquí.
SIGNO_AVANCE = -1.0

# Histéresis temporal
TOLERANCIA_ANGULO_GRADOS = 1.5
FRAMES_ALINEADO = 2
VELOCIDAD_GIRO_CASI_CERO = 0.3

TOLERANCIA_DISTANCIA_PX = 1.5
FRAMES_DETENIDO = 5
VELOCIDAD_AVANCE_CASI_CERO = 0.13


# Parámetros integración física

# Distancia del centro del marcador delantero al borde REAL del robot en
# dirección de marcha, en píxeles de la imagen original.
OFFSET_FRENTE_PX = 0.0

# Escala de velocidad para pruebas. 1.0 = conversión rad/s -> RPM pura.
ESCALA_VELOCIDAD_FISICA = 1.0
MAX_RPM_FISICO = 100.0
RAMPA_RPM_POR_S = 45.0  # Limita cambios de referencia entre frames
INTERVALO_ENVIO_BT_S = 0.15  # Muy inferior al timeout Arduino (1.5 s)
MAX_SIN_ACK_S = 1.5  # Pierde habilitación si no hay respuesta del Arduino
MAX_DT_CONTROL_S = 1.0  # Ciclo de cámara demasiado lento -> frenar y rearmar

# Tolerancia de pérdida visual: motores detenidos, pero robot aún armado.
TIEMPO_MAX_SIN_DETECCION_S = 1.5


# Parámetros de rutinas E4 (valores iniciales: requieren calibración en laboratorio)

# Lado de la imagen donde está el arco ENEMIGO: "derecha", "izquierda", "arriba" o "abajo".
LADO_ARCO_ENEMIGO = "derecha"
# Distancia de la línea de arco al borde del frame, como fracción de la dimensión del eje largo.
MARGEN_ARCO_FRAC = 0.04
# Ancho de la boca del arco, como fracción de la dimensión corta del frame.
ANCHO_ARCO_FRAC = 0.35
# Tolerancia de profundidad para dar el gol por válido (px).
MARGEN_GOL_PX = 5.0

# Distancia de la superficie jugable al borde del frame (px), si la cámara encuadra más
# que la cancha. 0 = el frame es la cancha.
BORDE_CAMPO_X_PX = 0.0
BORDE_CAMPO_Y_PX = 0.0

# Navegación a un punto
TOLERANCIA_PUNTO_PX = 12.0
RADIO_RODEO_PX = 110.0  # Distancia mínima al balón al aproximarse por detrás
ANGULO_SOLO_GIRO_GRADOS = 25.0  # Sobre este error gira en el lugar; bajo la mitad vuelve a avanzar
DISTANCIA_FRENADO_PX = 80.0     # Desde esta distancia reduce la velocidad al acercarse
FRACCION_VELOCIDAD_MINIMA = 0.3
# Las velocidades de rutina están en rad/s de rueda y MAX_RPM_FISICO (100 RPM = 10.47 rad/s)
# las satura: valores mayores no aumentan la velocidad real.
VELOCIDAD_NAVEGACION = 7.0

# Mantener rumbo mientras avanza (más agresivo que el giro en el lugar)
KP_RUMBO = 0.8
KD_RUMBO = 0.0
MAX_RUMBO = 30.0

# Empuje y golpe
DISTANCIA_DETRAS_BALON_PX = 90.0  # Punto de preparación detrás del balón respecto al arco
DISTANCIA_MIRA_PX = 60.0          # Punto de mira más allá del balón sobre la línea al arco
VELOCIDAD_EMPUJE = 5.0
VELOCIDAD_GOLPE = 10.5            # ~100 RPM, el máximo permitido
VELOCIDAD_RETROCESO = 5.0
DISTANCIA_DETRAS_GOLPE_PX = 250.0  # Más carrera de impulso: la rampa limita la aceleración
DISTANCIA_CONTACTO_PX = 25.0      # Distancia centro delantero - balón que cuenta como golpe
TIEMPO_RETROCESO_S = 0.5
TIEMPO_ESPERA_GOL_S = 1.5
VELOCIDAD_BALON_MOVIENDO_PX_S = 20.0
MARGEN_FIN_CANCHA_PX = 25.0
TIEMPO_BLOQUEO_S = 6.0            # Robot sin avanzar 10 px en este tiempo: detener
MAX_REINTENTOS = 6               # Veces que puede reposicionarse antes de detenerse
TIEMPO_SIN_PROGRESO_S = 15.0      # Sin acercar el balón al arco 10 px en este tiempo: detener

# Bonus: defensa
DISTANCIA_DEFENSA_PX = 60.0       # Línea de defensa medida desde el arco propio hacia la cancha
DISTANCIA_SEGURA_BALON_PX = 90.0  # Distancia mínima al balón al interponerse (sin contacto)
FRACCION_INTERPOSICION = 0.35     # Posición entre arco propio (0) y balón (1)
TOLERANCIA_DEFENSA_PX = 15.0
VELOCIDAD_AMENAZA_PX_S = 40.0     # Velocidad del balón hacia el arco propio para predecir
