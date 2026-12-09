"""Configuración exclusiva del simulador. No escribir en parameters.py."""
import parameters as p

RANGOS = {
    'DELANTE': {'H':[112,130],'S':[155,255],'V':[185,255]},
    'ATRAS': {'H':[170,10],'S':[145,255],'V':[175,255]},
    'BALON': {'H':[18,40],'S':[85,255],'V':[75,255]},
    'ARCO_PROPIO': {'H':[112,130],'S':[145,255],'V':[60,195]},
    'ARCO_ENEMIGO': {'H':[140,165],'S':[145,255],'V':[60,195]},
    'BORDE': {'H':[45,80],'S':[130,255],'V':[100,255]},
}

def aplicar():
    # Valores propios de Webots, solo en el proceso simulado.
    p.DIAMETRO_REFERENCIA_PX *= 4.4 / p.DIAMETRO_MARCADOR_CM  # conserva px/cm de referencia
    p.DIAMETRO_MARCADOR_CM = 4.4  # textura del techo: aprox. 4.6 x 4.2 cm
    p.RADIO_ROBOT_CM = 9.0  # incluye salientes; aproximación conservadora
    p.MARGEN_BORDE_CM = 1.0
    p.SIGNO_AVANCE_E4 = 1.0  # E3 Webots: u positivo avanza
    p.SIGNO_GIRO_E4 = -1.0  # convención del controlador E3
    p.MAX_GIRO = 20.0
    p.MAX_AVANCE_E4 = 6.0
    p.MAX_GIRO_E4 = 4.0
    p.VELOCIDAD_EMPUJE = 4.0
    p.VELOCIDAD_GOLPE = 8.0
    p.TIMEOUT_RUTINA_S = 120.0  # cancha de 2.3 m, ruedas de 2 cm
    p.LADO_ARCO_PROPIO = 'azul'


def colores():
    from perception import ColorConfig
    return [ColorConfig(n, bgr, RANGOS[n]) for n,bgr,_ in p.rangos_colores('azul')]
