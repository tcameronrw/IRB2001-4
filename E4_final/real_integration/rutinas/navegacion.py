import math
import numpy as np
import parameters as p
from .tipos import Resultado, EN_CURSO, COMPLETADA, FALLIDA, ESPERA, PENDIENTE


def vec(x):
    return np.asarray(x, dtype=float)


def norma(x):
    return float(np.linalg.norm(x))


def unidad(x):
    n = norma(x)
    return x / n if n > 1e-6 else None


def limitar(v, m):
    return max(-m, min(m, float(v)))


def error_angular(c, direccion):
    h = unidad(vec(c.delantero.centro) - vec(c.trasero.centro))
    d = unidad(direccion)
    if h is None or d is None:
        return 0.0
    return math.degrees(math.atan2(h[0] * d[1] - h[1] * d[0], np.dot(h, d)))


def giro_suave(theta):
    min_g = float(getattr(p, "MIN_GIRO_E4", 0.38))
    max_g = max(min_g * 1.4, float(p.MAX_GIRO_E4))
    tol_base = max(6.0, float(getattr(p, "TOL_ANGULO_E4", 8.0)))
    err = abs(theta)

    if err <= 25.0:
        # Rampa lineal hasta min_g para encajar sin rebotar entre +tol y -tol.
        frac = np.clip((err - tol_base) / max(25.0 - tol_base, 1.0), 0.0, 1.0)
        mag = min_g + frac * (0.65 * max_g - min_g)
    else:
        # Giro fluido continuo entre 25 deg y 75 deg.
        frac = min(1.0, (err - 25.0) / 50.0)
        mag = 0.65 * max_g + frac * (0.35 * max_g)

    return p.SIGNO_GIRO_E4 * (mag if theta >= 0 else -mag)


def giro(theta):
    return giro_suave(theta)


def fin(fase="COMPLETADA"):
    return Resultado(0.0, 0.0, fase, COMPLETADA)


def fallo(motivo):
    return Resultado(0.0, 0.0, f"ABORTO: {motivo}", FALLIDA)


def pausa(fase="ESPERA"):
    return Resultado(0.0, 0.0, fase, EN_CURSO)


def seguro(c, punto, extra=0.0):
    return c.campo is not None and c.campo.margen(punto) >= (p.RADIO_ROBOT_CM + p.MARGEN_BORDE_CM + extra) * c.px_cm


def orientarse(c, direccion, fase="ALINEAR", mem=None):
    if norma(direccion) < 1e-6:
        return fallo("direccion indefinida")
    a = error_angular(c, direccion)
    tol_salir = max(9.5, float(p.TOL_ANGULO_E4) + 1.5)
    tol_entrar = tol_salir + 4.5
    alineando = mem.get("alineando", True) if mem is not None else True

    if abs(a) <= tol_salir or (not alineando and abs(a) <= tol_entrar):
        if mem is not None:
            mem["alineando"] = False
        return fin()

    if mem is not None:
        mem["alineando"] = True
    return Resultado(0.0, giro_suave(a), fase, EN_CURSO)


def navegar(c, objetivo, fase="IR A PUNTO", evitar_balon=True, mem=None):
    pos = vec(c.posicion_robot)
    target = vec(objetivo)
    d = target - pos
    distancia = norma(d) / c.px_cm

    if distancia <= p.TOL_POSICION_CM:
        if mem is not None:
            mem.pop("rodeo_signo", None)
            mem.pop("girando", None)
        return fin()

    if not seguro(c, target):
        return fallo("objetivo junto al borde")

    # Rodeo alrededor del balón manteniendo lado fijo para evitar zig-zag.
    if evitar_balon and c.balon is not None:
        b = vec(c.posicion_balon)
        radio = (max(c.balon.recuadro[2:]) / 2.0) / c.px_cm
        margen = (p.RADIO_ROBOT_CM + radio + 1.0) * c.px_cm

        def libre(a, z):
            v = z - a
            t = np.clip(np.dot(b - a, v) / max(np.dot(v, v), 1e-9), 0.0, 1.0)
            return norma(a + t * v - b) >= margen

        if libre(pos, target):
            if mem is not None:
                mem.pop("rodeo_signo", None)
        else:
            radial = unidad(pos - b)
            if radial is None:
                return fallo("robot sobre balon")
            if norma(pos - b) < margen:
                candidatos = [(0, b + radial * (margen + 2.5 * c.px_cm))]
            else:
                lado_fijo = mem.get("rodeo_signo") if mem is not None else None
                signos = (lado_fijo,) if lado_fijo in (-1, 1) else (-1, 1)
                candidatos = []
                for ang in (40, 75, 110):
                    for s in signos:
                        t = math.radians(ang * s)
                        rot = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
                        candidatos.append((s, b + rot @ radial * (margen + 3.5 * c.px_cm)))
                candidatos = [(s, q) for s, q in candidatos if libre(pos, q)]
                if not candidatos and lado_fijo in (-1, 1):
                    for ang in (40, 75, 110):
                        s = -lado_fijo
                        t = math.radians(ang * s)
                        rot = np.array([[math.cos(t), -math.sin(t)], [math.sin(t), math.cos(t)]])
                        candidatos.append((s, b + rot @ radial * (margen + 3.5 * c.px_cm)))
                    candidatos = [(s, q) for s, q in candidatos if libre(pos, q)]
            candidatos = [(s, q) for s, q in candidatos if seguro(c, q) and norma(q - pos) > p.TOL_POSICION_CM * c.px_cm]
            if not candidatos:
                return fallo("sin paso seguro alrededor del balon")
            s_elegido, target = min(candidatos, key=lambda sq: norma(sq[1] - pos) + norma(sq[1] - vec(objetivo)))
            if mem is not None and s_elegido in (-1, 1):
                mem["rodeo_signo"] = s_elegido
            d = target - pos
            distancia = norma(d) / c.px_cm
            fase = "RODEAR BALON"

    # Histéresis angular amplia (entra en 17 deg, sale en 10 deg) con giro_suave().
    a = error_angular(c, d)
    tol_salir = max(10.0, float(p.TOL_ANGULO_E4) + 2.0)
    tol_entrar = max(17.0, tol_salir + 7.0)
    girando = mem.get("girando", False) if mem is not None else False
    if abs(a) > tol_entrar or (girando and abs(a) > tol_salir):
        if mem is not None:
            mem["girando"] = True
        return Resultado(0.0, giro_suave(a), fase + ": GIRO", EN_CURSO)
    if mem is not None:
        mem["girando"] = False

    h = unidad(vec(c.delantero.centro) - vec(c.trasero.centro))
    if h is None or not seguro(c, pos + h * min(3.0 * c.px_cm, norma(d))):
        return fallo("limite cancha")

    u = p.SIGNO_AVANCE_E4 * min(p.MAX_AVANCE_E4, p.KP_POSICION_E4 * distancia)
    return Resultado(u, 0.0, fase, EN_CURSO)


def preparar_balon(c, mem):
    b = vec(c.posicion_balon)
    g = vec(c.arco_enemigo)
    direccion = unidad(g - b)
    if direccion is None:
        return fallo("balon sobre arco")

    radio = max(c.balon.recuadro[2:]) / 2.0
    objetivo = b - direccion * (radio + (p.RADIO_ROBOT_CM + p.SEPARACION_PREPARACION_CM) * c.px_cm)

    if c.campo is not None and not seguro(c, objetivo):
        try:
            p0 = c.campo.proyectar((0.0, 0.0))
            p1 = c.campo.proyectar((1.0, 1.0))
            m = (p.RADIO_ROBOT_CM + p.MARGEN_BORDE_CM + 0.5) * c.px_cm
            x0, x1 = min(p0[0], p1[0]), max(p0[0], p1[0])
            y0, y1 = min(p0[1], p1[1]), max(p0[1], p1[1])
            if x1 - x0 > 2 * m and y1 - y0 > 2 * m:
                objetivo = np.array([
                    float(np.clip(objetivo[0], x0 + m, x1 - m)),
                    float(np.clip(objetivo[1], y0 + m, y1 - m)),
                ])
        except Exception:
            pass
        if not seguro(c, objetivo) and c.centro_cancha is not None:
            centro = vec(c.centro_cancha)
            for alpha in (0.15, 0.30, 0.45, 0.60, 0.75, 0.90):
                cand = objetivo * (1.0 - alpha) + centro * alpha
                if seguro(c, cand):
                    objetivo = cand
                    break

    pos = vec(c.posicion_robot)
    hacia_balon = unidad(b - pos)
    # Vector combinado hacia balón y línea de tiro para evitar salto angular al iniciar empuje.
    dir_alinear = unidad(0.65 * direccion + 0.35 * hacia_balon) if hacia_balon is not None else direccion

    if hacia_balon is not None and np.dot(hacia_balon, direccion) > 0.65 and norma(pos - objetivo) <= 6.0 * c.px_cm:
        return orientarse(c, dir_alinear, "ORIENTAR AL BALON", mem=mem)

    r = navegar(c, objetivo, "DETRAS DEL BALON", mem=mem)
    if r.estado != COMPLETADA:
        return r
    return orientarse(c, dir_alinear, "ORIENTAR AL BALON", mem=mem)


def empujar(c, direccion, velocidad, fase="EMPUJAR", mem=None):
    if direccion is None:
        return fallo("direccion indefinida")

    pos = vec(c.posicion_robot)
    b = vec(c.posicion_balon)
    h = unidad(vec(c.delantero.centro) - vec(c.trasero.centro))
    if h is None:
        return fallo("orientacion indefinida")

    p_adelante = pos + h * 2.5 * c.px_cm
    en_zona_gol = (
        c.campo is not None
        and (
            c.campo.en_arco(p_adelante, c.lado_enemigo)
            or c.campo.en_arco(b, c.lado_enemigo)
            or (
                c.arco_enemigo is not None
                and norma(p_adelante - vec(c.arco_enemigo)) <= 22.0 * c.px_cm
                and c.campo.margen(p_adelante) >= -10.0 * c.px_cm
            )
        )
    )
    if not en_zona_gol and not seguro(c, p_adelante):
        return fallo("limite cancha")

    hacia = unidad(b - pos)
    if hacia is None or np.dot(hacia, direccion) < 0.35:
        return fallo("balon fuera de alineacion")

    a = error_angular(c, direccion)
    corrigiendo = mem.get("corrigiendo_empuje", False) if mem is not None else False

    # Solo frena para girar en sitio si el desvío supera 35 deg (sale al bajar de 16 deg).
    if abs(a) > 35.0 or (corrigiendo and abs(a) > 16.0):
        if mem is not None:
            mem["corrigiendo_empuje"] = True
        return Resultado(0.0, giro_suave(a), fase + ": CORREGIR", EN_CURSO)

    if mem is not None:
        mem["corrigiendo_empuje"] = False

    # Corrección angular proporcional suave mientras avanza: mantiene el balón centrado sin frenar.
    kp_emp = float(getattr(p, "KP_GIRO_EMPUJE_E4", 0.032))
    max_g_emp = float(getattr(p, "MAX_GIRO_EMPUJE_E4", 0.65))
    v_corr = p.SIGNO_GIRO_E4 * limitar(kp_emp * a, max_g_emp)
    factor_ang = max(0.50, math.cos(math.radians(a)))
    u_cmd = p.SIGNO_AVANCE_E4 * velocidad * factor_ang
    return Resultado(u_cmd, v_corr, fase, EN_CURSO)