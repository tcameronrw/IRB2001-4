import math

from simple_pid import PID

import parameters as par
from action import control, obtener_fase, ControladorSecuencial
from geometria import (distancia,
                       vector_unitario, rumbo_robot, angulo_a_direccion)
from .tipos import Resultado, EN_CURSO, COMPLETADA, pendiente

# Convención: u > 0 = avanzar, u < 0 = retroceder (action.py aplica par.SIGNO_AVANCE
# a la salida de su PID para cumplirla).
SIGNO_AVANCE = 1.0


# ---------------------------------------------------------------------------
# Utilidades compartidas (no son rutinas). Todo el estado vive en `memoria`.
# ---------------------------------------------------------------------------

def _pid_giro(memoria):
    """PID de giro en el lugar: mismas ganancias que action.py."""
    if "pid_giro" not in memoria:
        memoria["pid_giro"] = PID(par.KP_GIRO, par.KI_GIRO, par.KD_GIRO, setpoint=0.0,
                                  sample_time=None,
                                  output_limits=(-par.MAX_GIRO, par.MAX_GIRO))
    return memoria["pid_giro"]


def _pid_rumbo(memoria):
    """PID de corrección de rumbo mientras avanza."""
    if "pid_rumbo" not in memoria:
        memoria["pid_rumbo"] = PID(par.KP_RUMBO, 0.0, par.KD_RUMBO, setpoint=0.0,
                                   sample_time=None,
                                   output_limits=(-par.MAX_RUMBO, par.MAX_RUMBO))
    return memoria["pid_rumbo"]


def _rumbo(cancha):
    if cancha.delantero is None or cancha.trasero is None:
        return None
    return rumbo_robot(cancha.delantero.centro, cancha.trasero.centro)


def _girar_hacia(memoria, dt, rumbo, direccion):
    """Gira en el lugar hasta apuntar a `direccion`. Devuelve (v, alineado)."""
    angulo = angulo_a_direccion(rumbo, direccion)
    v = _pid_giro(memoria)(angulo, dt=dt)
    if abs(angulo) <= par.TOLERANCIA_ANGULO_GRADOS and abs(v) <= par.VELOCIDAD_GIRO_CASI_CERO:
        memoria["alineados"] = memoria.get("alineados", 0) + 1
    else:
        memoria["alineados"] = 0
    if memoria["alineados"] >= par.FRAMES_ALINEADO:
        memoria["alineados"] = 0
        _pid_giro(memoria).reset()
        return 0.0, True
    return float(v), False


def _avanzar_hacia(cancha, dt, memoria, objetivo, velocidad, tolerancia, desde_centro=False):
    """Navega al punto `objetivo`: gira en el lugar si el error angular es grande y
    avanza corrigiendo rumbo si es pequeño. Devuelve (u, v, llegado)."""
    rumbo = _rumbo(cancha)
    if rumbo is None:
        return 0.0, 0.0, False
    frente = cancha.delantero.centro
    origen = cancha.posicion_robot if desde_centro else frente
    dist = distancia(origen, objetivo)
    if dist <= tolerancia:
        return 0.0, 0.0, True
    direccion = vector_unitario(origen, objetivo)
    angulo = angulo_a_direccion(rumbo, direccion)

    if memoria.get("girando"):
        memoria["girando"] = abs(angulo) > par.ANGULO_SOLO_GIRO_GRADOS / 2
    else:
        memoria["girando"] = abs(angulo) > par.ANGULO_SOLO_GIRO_GRADOS
    if memoria["girando"]:
        _pid_rumbo(memoria).reset()
        return 0.0, float(_pid_giro(memoria)(angulo, dt=dt)), False

    _pid_giro(memoria).reset()
    factor = max(par.FRACCION_VELOCIDAD_MINIMA, min(1.0, dist / par.DISTANCIA_FRENADO_PX))
    u = SIGNO_AVANCE * min(velocidad, par.MAX_AVANCE) * factor
    return u, float(_pid_rumbo(memoria)(angulo, dt=dt)), False


def _avanzar_con_rumbo(cancha, dt, memoria, direccion, velocidad):
    """Avanza en línea recta corrigiendo el rumbo hacia la dirección dada."""
    rumbo = _rumbo(cancha)
    if rumbo is None:
        return 0.0, 0.0
    angulo = angulo_a_direccion(rumbo, direccion)
    return (SIGNO_AVANCE * min(velocidad, par.MAX_AVANCE),
            float(_pid_rumbo(memoria)(angulo, dt=dt)))


def _llego_al_borde(cancha, punto, rumbo):
    """True si `punto` está junto al borde del frame hacia el que apunta el rumbo."""
    if cancha.frame is None:
        return False
    alto, ancho = cancha.frame.shape[:2]
    m = par.MARGEN_FIN_CANCHA_PX
    x, y = punto
    return ((rumbo[0] > 0.5 and x > ancho - m) or (rumbo[0] < -0.5 and x < m)
            or (rumbo[1] > 0.5 and y > alto - m) or (rumbo[1] < -0.5 and y < m))


def _velocidad_balon(cancha, dt, memoria):
    """Velocidad del balón (px/s), filtrada. Guarda la posición previa en memoria."""
    actual = cancha.posicion_balon
    anterior = memoria.get("balon_prev")
    memoria["balon_prev"] = actual
    if actual is None or anterior is None or dt <= 0:
        return memoria.get("vel_balon", (0.0, 0.0))
    instantanea = ((actual[0] - anterior[0]) / dt, (actual[1] - anterior[1]) / dt)
    previa = memoria.get("vel_balon", (0.0, 0.0))
    memoria["vel_balon"] = (0.6 * previa[0] + 0.4 * instantanea[0],
                            0.6 * previa[1] + 0.4 * instantanea[1])
    return memoria["vel_balon"]


def _datos_ataque(cancha):
    """(balón, arco enemigo, dirección balón->arco), o None si falta información."""
    balon, arco = cancha.posicion_balon, cancha.arco_enemigo
    if balon is None or arco is None:
        return None
    direccion = vector_unitario(balon, arco)
    if direccion is None:
        return None
    return balon, arco, direccion


def _ataque(cancha, dt, memoria, nombre, golpear):
    """Máquina de estados común de empujar_arco y golpear_arco.

    POSICIONAR: ir al punto detrás del balón (opuesto al arco enemigo).
    ALINEAR: girar en el lugar hasta apuntar en la dirección balón -> arco.
    EMPUJAR / GOLPEAR: avanzar hacia el arco; el golpe usa mayor velocidad y luego
    retrocede y espera el resultado (si el balón se detiene fuera del arco, reintenta).
    """
    if cancha.arco_enemigo is None or cancha.arco_propio is None:
        return pendiente(f"{nombre}: falta definir los arcos")
    if cancha.balon_en_arco_enemigo:
        return Resultado(fase="BALON EN ARCO", estado=COMPLETADA)
    datos = _datos_ataque(cancha)
    rumbo = _rumbo(cancha)
    if datos is None or rumbo is None:
        return pendiente(f"{nombre}: faltan balón o marcadores válidos")
    balon, arco, direccion = datos
    frente = cancha.delantero.centro
    fase = memoria.setdefault("fase", "POSICIONAR")

    if fase == "POSICIONAR":
        detras = par.DISTANCIA_DETRAS_GOLPE_PX if golpear else par.DISTANCIA_DETRAS_BALON_PX
        objetivo = (balon[0] - direccion[0] * detras, balon[1] - direccion[1] * detras)
        u, v, llegado = _avanzar_hacia(cancha, dt, memoria, objetivo,
                                       par.VELOCIDAD_NAVEGACION, par.TOLERANCIA_PUNTO_PX)
        if llegado:
            memoria["fase"] = "ALINEAR"
            memoria["alineados"] = 0
            return Resultado(fase=f"{nombre}: ALINEAR", estado=EN_CURSO)
        return Resultado(u, v, f"{nombre}: POSICIONAR", EN_CURSO)

    if fase == "ALINEAR":
        v, alineado = _girar_hacia(memoria, dt, rumbo, direccion)
        if alineado:
            memoria["fase"] = "GOLPEAR" if golpear else "EMPUJAR"
            _pid_rumbo(memoria).reset()
            return Resultado(fase=f"{nombre}: AVANCE", estado=EN_CURSO)
        return Resultado(0.0, v, f"{nombre}: ALINEAR", EN_CURSO)

    if fase in ("EMPUJAR", "GOLPEAR"):
        # Si el robot rebasó el balón o quedó mal orientado, rehacer la preparación.
        detras = ((frente[0] - balon[0]) * direccion[0]
                  + (frente[1] - balon[1]) * direccion[1])
        hacia_balon = vector_unitario(frente, balon)
        if detras > 0 or (hacia_balon is not None
                          and abs(angulo_a_direccion(rumbo, hacia_balon)) > 60.0):
            memoria["fase"] = "POSICIONAR"
            memoria["girando"] = False
            return Resultado(fase=f"{nombre}: REPOSICIONAR", estado=EN_CURSO)
        meta = vector_unitario(frente, arco)
        if golpear:
            if distancia(frente, balon) <= par.DISTANCIA_CONTACTO_PX:
                memoria["fase"] = "RETROCEDER"
                memoria["t"] = 0.0
                return Resultado(fase=f"{nombre}: IMPACTO", estado=EN_CURSO)
            u, v = _avanzar_con_rumbo(cancha, dt, memoria, meta, par.VELOCIDAD_GOLPE)
            return Resultado(u, v, f"{nombre}: GOLPEAR", EN_CURSO)
        u, v = _avanzar_con_rumbo(cancha, dt, memoria, meta, par.VELOCIDAD_EMPUJE)
        return Resultado(u, v, f"{nombre}: EMPUJAR", EN_CURSO)

    if fase == "RETROCEDER":  # Solo golpear_arco
        memoria["t"] += dt
        if memoria["t"] >= par.TIEMPO_RETROCESO_S:
            memoria["fase"] = "ESPERAR"
            memoria["t"] = 0.0
            return Resultado(fase=f"{nombre}: ESPERAR", estado=EN_CURSO)
        return Resultado(-SIGNO_AVANCE * par.VELOCIDAD_RETROCESO, 0.0,
                         f"{nombre}: RETROCEDER", EN_CURSO)

    # ESPERAR: ver si el balón llega al arco; si se detuvo fuera, reintentar.
    memoria["t"] += dt
    vx, vy = _velocidad_balon(cancha, dt, memoria)
    moviendose = math.hypot(vx, vy) > par.VELOCIDAD_BALON_MOVIENDO_PX_S
    if memoria["t"] >= par.TIEMPO_ESPERA_GOL_S and not moviendose:
        memoria["fase"] = "POSICIONAR"
        memoria["girando"] = False
        memoria.pop("vel_balon", None)
        memoria.pop("balon_prev", None)
        return Resultado(fase=f"{nombre}: REINTENTAR", estado=EN_CURSO)
    return Resultado(fase=f"{nombre}: ESPERAR", estado=EN_CURSO)




def orientar_balon(cancha, dt, memoria):
    u, v = control(cancha.estado_pid, dt=dt)
    fase = obtener_fase()
    if fase != ControladorSecuencial.ORIENTAR:
        return Resultado(fase="DETENIDO", estado=COMPLETADA)
    return Resultado(0.0, v, fase, EN_CURSO)


def aproximar_balon(cancha, dt, memoria):
    u, v = control(cancha.estado_pid, dt=dt)
    fase = obtener_fase()
    estado = COMPLETADA if fase == ControladorSecuencial.DETENIDO else EN_CURSO
    return Resultado(u, v, fase, estado)


def ir_centro(cancha, dt, memoria):
    """Lleva el centro del robot al centro de la pista, corrigiendo rumbo mientras avanza."""
    objetivo = cancha.centro_cancha
    if objetivo is None and cancha.linea_central is not None:
        primero, segundo = cancha.linea_central
        objetivo = ((primero[0] + segundo[0]) / 2,
                    (primero[1] + segundo[1]) / 2)
    if objetivo is None:
        return pendiente("ir_centro: falta definir la línea central")
    if _rumbo(cancha) is None:
        return pendiente("ir_centro: faltan marcadores del robot válidos")

    u, v, llegado = _avanzar_hacia(cancha, dt, memoria, objetivo,
                                   par.VELOCIDAD_NAVEGACION, par.TOLERANCIA_PUNTO_PX,
                                   desde_centro=True)
    if llegado:
        return Resultado(fase="CENTRO ALCANZADO", estado=COMPLETADA)
    return Resultado(u, v, "IR AL CENTRO", EN_CURSO)


def empujar_recto(cancha, dt, memoria):
    """Parte con el robot ya orientado: conserva ese rumbo y empuja hasta el final."""
    rumbo = _rumbo(cancha)
    if rumbo is None:
        return pendiente("empujar_recto: faltan marcadores del robot válidos")
    rumbo_inicial = memoria.setdefault("rumbo_inicial", rumbo)
    if _llego_al_borde(cancha, cancha.delantero.centro, rumbo_inicial):
        return Resultado(fase="FIN DE CANCHA", estado=COMPLETADA)
    u, v = _avanzar_con_rumbo(cancha, dt, memoria, rumbo_inicial, par.VELOCIDAD_EMPUJE)
    return Resultado(u, v, "EMPUJE RECTO", EN_CURSO)


def empujar_arco(cancha, dt, memoria):
    return _ataque(cancha, dt, memoria, "EMPUJAR ARCO", golpear=False)


def golpear_arco(cancha, dt, memoria):
    return _ataque(cancha, dt, memoria, "GOLPEAR ARCO", golpear=True)


# Bonus
def ir_arco_propio(cancha, dt, memoria):
    objetivo = cancha.arco_propio
    if objetivo is None:
        return pendiente("ir_arco_propio: falta definir el arco propio")
    if _rumbo(cancha) is None:
        return pendiente("ir_arco_propio: faltan marcadores del robot válidos")
    u, v, llegado = _avanzar_hacia(cancha, dt, memoria, objetivo,
                                   par.VELOCIDAD_NAVEGACION, par.TOLERANCIA_PUNTO_PX)
    if llegado:
        return Resultado(fase="ARCO PROPIO ALCANZADO", estado=COMPLETADA)
    return Resultado(u, v, "IR AL ARCO PROPIO", EN_CURSO)


def interponer_robot(cancha, dt, memoria):
    """Se ubica en la línea arco propio -> balón y se enfrenta al balón."""
    arco, balon = cancha.arco_propio, cancha.posicion_balon
    rumbo = _rumbo(cancha)
    if arco is None or balon is None:
        return pendiente("interponer_robot: faltan arco propio o balón")
    if rumbo is None:
        return pendiente("interponer_robot: faltan marcadores del robot válidos")
    direccion = vector_unitario(arco, balon)
    if direccion is None:
        return pendiente("interponer_robot: balón sobre el arco")
    largo = distancia(arco, balon) * par.FRACCION_INTERPOSICION
    largo = max(largo, par.DISTANCIA_DEFENSA_PX)
    objetivo = (arco[0] + direccion[0] * largo, arco[1] + direccion[1] * largo)

    if memoria.setdefault("fase", "MOVER") == "MOVER":
        u, v, llegado = _avanzar_hacia(cancha, dt, memoria, objetivo,
                                       par.VELOCIDAD_NAVEGACION, par.TOLERANCIA_PUNTO_PX)
        if llegado:
            memoria["fase"] = "ENFRENTAR"
            memoria["alineados"] = 0
        return Resultado(u, v, "INTERPONER: MOVER", EN_CURSO)

    v, alineado = _girar_hacia(memoria, dt, rumbo, direccion)
    if alineado:
        return Resultado(fase="ROBOT INTERPUESTO", estado=COMPLETADA)
    return Resultado(0.0, v, "INTERPONER: ENFRENTAR", EN_CURSO)


def defender_arco(cancha, dt, memoria):
    """Se desplaza sobre una línea frente al arco propio siguiendo (o prediciendo) el
    balón. No termina por sí sola: se mantiene hasta desarmar o cambiar de rutina."""
    arco, otro, balon = cancha.arco_propio, cancha.arco_enemigo, cancha.posicion_balon
    rumbo = _rumbo(cancha)
    if arco is None or otro is None or balon is None:
        return pendiente("defender_arco: faltan arcos o balón")
    if rumbo is None:
        return pendiente("defender_arco: faltan marcadores del robot válidos")
    afuera = vector_unitario(otro, arco)  # Hacia afuera de la cancha por el arco propio
    if afuera is None:
        return pendiente("defender_arco: arcos coincidentes")
    lateral = (-afuera[1], afuera[0])
    linea = (arco[0] - afuera[0] * par.DISTANCIA_DEFENSA_PX,
             arco[1] - afuera[1] * par.DISTANCIA_DEFENSA_PX)

    vx, vy = _velocidad_balon(cancha, dt, memoria)
    hacia_arco = vx * afuera[0] + vy * afuera[1]
    amenaza = hacia_arco > par.VELOCIDAD_AMENAZA_PX_S
    punto = balon
    if amenaza:
        # Instante en que la trayectoria rectilínea del balón cruza la línea de defensa.
        t = ((linea[0] - balon[0]) * afuera[0] + (linea[1] - balon[1]) * afuera[1]) / hacia_arco
        if t > 0:
            punto = (balon[0] + vx * t, balon[1] + vy * t)
    desplazamiento = (punto[0] - linea[0]) * lateral[0] + (punto[1] - linea[1]) * lateral[1]
    limite = max(0.0, cancha.semiancho_arco_px * 0.9)
    desplazamiento = max(-limite, min(limite, desplazamiento))
    objetivo = (linea[0] + lateral[0] * desplazamiento, linea[1] + lateral[1] * desplazamiento)

    velocidad = par.MAX_AVANCE if amenaza else par.VELOCIDAD_NAVEGACION
    u, v, llegado = _avanzar_hacia(cancha, dt, memoria, objetivo,
                                   velocidad, par.TOLERANCIA_DEFENSA_PX)
    if llegado:
        # En posición: quedar de frente al balón sin desplazarse.
        direccion = vector_unitario(cancha.delantero.centro, balon)
        if direccion is not None:
            v, _ = _girar_hacia(memoria, dt, rumbo, direccion)
        return Resultado(0.0, v, "DEFENDER: EN POSICION", EN_CURSO)
    return Resultado(u, v, "DEFENDER: AMENAZA" if amenaza else "DEFENDER: SEGUIR", EN_CURSO)


RUTINAS = {f.__name__: f for f in (
    orientar_balon, aproximar_balon, ir_centro, empujar_recto,
    empujar_arco, golpear_arco, ir_arco_propio, interponer_robot, defender_arco,
)}
