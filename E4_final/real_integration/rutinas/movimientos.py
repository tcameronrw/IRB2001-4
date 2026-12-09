import numpy as np
import parameters as p
from action import control, obtener_fase, ControladorSecuencial
from .tipos import Resultado, EN_CURSO, COMPLETADA
from .navegacion import (
    vec,
    norma,
    unidad,
    fin,
    fallo,
    pausa,
    navegar,
    orientarse,
    preparar_balon,
    empujar,
    seguro,
    error_angular,
)


def orientar_balon(cancha, dt, memoria):
    u, v = control(cancha.estado_pid, dt=dt)
    fase = obtener_fase()
    if fase != ControladorSecuencial.ORIENTAR:
        return fin()
    return Resultado(0.0, v, fase, EN_CURSO)


def aproximar_balon(cancha, dt, memoria):
    u, v = control(cancha.estado_pid, dt=dt)
    fase = obtener_fase()
    return Resultado(u, v, fase, COMPLETADA if fase == ControladorSecuencial.DETENIDO else EN_CURSO)


def _valida(c, dt, m, balon=True):
    m["tiempo"] = m.get("tiempo", 0.0) + dt
    if m["tiempo"] > p.TIMEOUT_RUTINA_S:
        return fallo("tiempo maximo")
    if c.campo is None or c.px_cm is None or c.posicion_robot is None:
        return pausa("FALTA CANCHA/ESCALA")
    if balon and c.balon is None:
        return pausa("FALTA BALON")
    return None


def ir_centro(cancha, dt, memoria):
    r = _valida(cancha, dt, memoria, False)
    if r:
        return r
    return navegar(cancha, cancha.centro_cancha, "IR AL CENTRO", mem=memoria)


def empujar_recto(cancha, dt, memoria):
    c = cancha
    m = memoria
    r = _valida(c, dt, m)
    if r:
        return r
    b = vec(c.posicion_balon)
    pos = vec(c.posicion_robot)
    if "direccion" not in m:
        d = unidad(b - pos)
        if d is None:
            return fallo("balon demasiado cerca")
        m["direccion"] = d
        m["origen"] = b.copy()
    d = m["direccion"]
    radio = max(c.balon.recuadro[2:]) / 2.0
    if c.campo.margen(b + d * (radio + 2.0 * c.px_cm)) <= 0:
        return fin("BALON AL FINAL")
    delta = b - m["origen"]
    if abs(d[0] * delta[1] - d[1] * delta[0]) > 4.0 * c.px_cm:
        return fallo("Balon desviado de la recta")
    return empujar(c, d, p.VELOCIDAD_EMPUJE, mem=m)


def empujar_arco(cancha, dt, memoria):
    c = cancha
    m = memoria
    r = _valida(c, dt, m)
    if r:
        return r
    if c.campo.en_arco(c.posicion_balon, c.lado_enemigo):
        return fin("BALON EN ARCO")

    eje_gol = 1.0 if c.lado_enemigo == "rojo" else -1.0
    objetivo_gol = vec(c.arco_enemigo) + np.array([eje_gol * 15.0 * c.px_cm, 0.0])
    b = vec(c.posicion_balon)
    pos = vec(c.posicion_robot)
    dir_balon_gol = unidad(objetivo_gol - b)

    if m.get("fase") != "EMPUJE":
        r = preparar_balon(c, m)
        if r.estado != COMPLETADA:
            return r
        m["fase"] = "EMPUJE"
        m.pop("girando", None)
        m.pop("alineando", None)
        m.pop("corrigiendo_empuje", None)
        return pausa("PREPARADO")

    # Si el balón escapó lateralmente o quedó detrás del robot, reposicionar automáticamente.
    hacia_balon = unidad(b - pos)
    dist_balon_cm = norma(b - pos) / c.px_cm
    if (
        dir_balon_gol is None
        or hacia_balon is None
        or np.dot(hacia_balon, dir_balon_gol) < 0.25
        or dist_balon_cm > 32.0
    ):
        m["fase"] = "PREPARAR"
        m.pop("rodeo_signo", None)
        m.pop("girando", None)
        m.pop("alineando", None)
        m.pop("corrigiendo_empuje", None)
        return pausa("REACOMODAR BALON")

    # En contacto con el balón (<= 14 cm), apuntar desde el robot al fondo del arco elimina jitter de detección.
    if dist_balon_cm <= 14.0:
        d = unidad(objetivo_gol - pos)
        if d is None:
            d = dir_balon_gol
    else:
        d = dir_balon_gol

    return empujar(c, d, p.VELOCIDAD_EMPUJE, mem=m)


def golpear_arco(cancha, dt, memoria):
    c = cancha
    m = memoria
    r = _valida(c, dt, m)
    if r:
        return r
    if c.campo.en_arco(c.posicion_balon, c.lado_enemigo):
        return fin("BALON EN ARCO")

    fase = m.get("fase", "PREPARAR")
    eje_gol = 1.0 if c.lado_enemigo == "rojo" else -1.0
    objetivo_gol = vec(c.arco_enemigo) + np.array([eje_gol * 15.0 * c.px_cm, 0.0])

    if fase == "PREPARAR":
        r = preparar_balon(c, m)
        if r.estado != COMPLETADA:
            return r
        d_ini = unidad(objetivo_gol - vec(c.posicion_balon))
        m.update(fase="ACERCAR", inicio_balon=vec(c.posicion_balon), dir_golpe=d_ini)
        return pausa("PREPARADO")

    d = m.get("dir_golpe")
    if d is None:
        d = unidad(objetivo_gol - vec(c.posicion_balon))

    if fase == "ACERCAR":
        distancia = norma(vec(c.posicion_balon) - vec(c.delantero.centro)) - max(c.balon.recuadro[2:]) / 2.0
        if distancia / c.px_cm > p.DIAMETRO_MARCADOR_CM / 2.0 + 1.5:
            return empujar(c, d, p.VELOCIDAD_EMPUJE, "ACERCAR PARA GOLPE", mem=m)
        d_cand = unidad(objetivo_gol - vec(c.posicion_balon))
        d_shot = d_cand if d_cand is not None else d
        m.update(fase="GOLPE", impulso=0.0, inicio_balon=vec(c.posicion_balon), dir_golpe=d_shot)
        return pausa("LISTO PARA GOLPE")

    if fase == "GOLPE":
        m["impulso"] += dt
        pos = vec(c.posicion_robot)
        h = unidad(vec(c.delantero.centro) - vec(c.trasero.centro))
        p_adelante = pos + (h if h is not None else d) * 2.5 * c.px_cm
        en_arco_enem = c.campo.en_arco(p_adelante, c.lado_enemigo) or (
            norma(p_adelante - vec(c.arco_enemigo)) <= 20.0 * c.px_cm
        )
        if not en_arco_enem and not seguro(c, p_adelante):
            m.update(fase="OBSERVAR", observacion=0.0)
            return pausa("FIN IMPULSO")
        if m["impulso"] >= 0.90 or norma(vec(c.posicion_balon) - m["inicio_balon"]) > 28.0 * c.px_cm:
            m.update(fase="OBSERVAR", observacion=0.0)
            return pausa("FIN IMPULSO")
        vel_sprint = max(p.VELOCIDAD_GOLPE, p.MAX_AVANCE_E4) * 1.25
        return Resultado(p.SIGNO_AVANCE_E4 * vel_sprint, 0.0, "GOLPE MAXIMO", EN_CURSO)

    m["observacion"] = m.get("observacion", 0.0) + dt
    if m["observacion"] >= 1.1:
        intentos = m.get("intentos_golpe", 0) + 1
        if intentos >= 3:
            return fallo("golpe sin gol")
        m.clear()
        m["intentos_golpe"] = intentos
        m["fase"] = "PREPARAR"
        return pausa("REATACAR ARCO")
    return pausa("OBSERVAR BALON")


def ir_arco_propio(cancha, dt, memoria):
    c = cancha
    r = _valida(c, dt, memoria, False)
    if r:
        return r
    x = 0.045 if c.lado_propio == "azul" else 0.955
    for delta in np.linspace(0.0, 0.045, 10):
        q = c.campo.proyectar((x + delta if c.lado_propio == "azul" else x - delta, 0.5))
        if seguro(c, q):
            return navegar(c, q, "IR ARCO PROPIO", mem=memoria)
    return fallo("arco estrecho para margen del robot")


def interponer_robot(cancha, dt, memoria):
    c = cancha
    r = _valida(c, dt, memoria)
    if r:
        return r
    b = vec(c.posicion_balon)
    g = vec(c.arco_propio)
    d = unidad(b - g)
    if d is None:
        return fallo("balon en arco propio")
    q = g + 0.45 * (b - g)
    return navegar(c, q, "INTERPONER ROBOT", mem=memoria)


def defender_arco(cancha, dt, memoria):
    c = cancha
    r = _valida(c, dt, memoria)
    if r:
        return r
    if c.arco_propio is None:
        return fallo("arco propio no visible")
    b = vec(c.posicion_balon)
    g = vec(c.arco_propio)
    d = unidad(b - g)
    if d is None:
        return fallo("balon en arco propio")
    dist_bg = norma(b - g)
    dist_min = (p.RADIO_ROBOT_CM + p.MARGEN_BORDE_CM + 2.0) * c.px_cm
    dist_def = max(dist_min, min(0.30 * dist_bg, max(dist_min, dist_bg - 14.0 * c.px_cm)))
    q = g + d * dist_def
    if not seguro(c, q):
        for frac in (0.20, 0.30, 0.40, 0.50, 0.60):
            cand = g + d * (frac * dist_bg)
            if seguro(c, cand):
                q = cand
                break
    if not seguro(c, q):
        q = vec(c.centro_cancha)
    err_pos = norma(vec(c.posicion_robot) - q) / c.px_cm
    en_puesto = memoria.get("en_puesto", False)
    if err_pos > (p.TOL_POSICION_CM + 5.5 if en_puesto else p.TOL_POSICION_CM + 1.5):
        memoria["en_puesto"] = False
        memoria["bloqueado"] = False
        return navegar(c, q, "DEFENDER: POSICION", evitar_balon=True, mem=memoria)
    memoria["en_puesto"] = True
    a_balon = error_angular(c, b - vec(c.posicion_robot))
    bloqueado = memoria.get("bloqueado", False)
    if abs(a_balon) <= (32.0 if bloqueado else 14.0):
        memoria["bloqueado"] = True
        return Resultado(0.0, 0.0, "DEFENDER: BLOQUEO LISTO", EN_CURSO)
    memoria["bloqueado"] = False
    return orientarse(c, b - vec(c.posicion_robot), "DEFENDER: CUBRIR", mem=memoria)


RUTINAS = {
    f.__name__: f
    for f in (
        orientar_balon,
        aproximar_balon,
        ir_centro,
        empujar_recto,
        empujar_arco,
        golpear_arco,
        ir_arco_propio,
        interponer_robot,
        defender_arco,
    )
}