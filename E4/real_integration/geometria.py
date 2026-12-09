import math


def coordenadas_desde_blobs(blobs, colores=None):
    """Convierte una lista nombrada de blobs o un mapa nombre->blob en puntos."""
    if hasattr(blobs, "items"):
        detectados = blobs
    elif colores is not None:
        detectados = {color.nombre: blob for color, blob in zip(colores, blobs)}
    else:
        raise ValueError("Se requieren colores para asociar los blobs con sus nombres")
    return {
        nombre: None if blob is None else tuple(map(float, blob.centro))
        for nombre, blob in detectados.items()
    }


def error_hacia_objetivo(coordenadas, objetivo, correccion_distancia=0.0):
    """Devuelve (distancia, ángulo) desde el frente del robot al objetivo."""
    delantero = coordenadas.get("DELANTE")
    trasero = coordenadas.get("ATRAS")
    if delantero is None or trasero is None or objetivo is None:
        return None
    hx, hy = delantero[0] - trasero[0], delantero[1] - trasero[1]
    tx, ty = objetivo[0] - delantero[0], objetivo[1] - delantero[1]
    distancia = math.hypot(tx, ty)
    if math.hypot(hx, hy) < 1 or distancia < 1:
        return None
    angulo = math.degrees(math.atan2(hx * ty - hy * tx, hx * tx + hy * ty))
    distancia_libre = max(0.0, distancia - correccion_distancia)
    return distancia_libre, angulo


def estado_robot(blobs, colores, offset_frente: float = 0.0):
    """Mantiene el contrato existente: distancia y ángulo hacia el balón."""
    coordenadas = coordenadas_desde_blobs(blobs, colores)
    balon = coordenadas.get("BALON")
    blob_balon = next(
        (blob for color, blob in zip(colores, blobs)
         if color.nombre == "BALON" and blob is not None),
        None,
    )
    if balon is None or blob_balon is None:
        return None
    _, _, ancho, alto = blob_balon.recuadro
    radio_balon = max(ancho, alto) / 2.0
    return error_hacia_objetivo(
        coordenadas, balon, correccion_distancia=radio_balon + offset_frente
    )


def distancia(a, b):
    return math.hypot(b[0] - a[0], b[1] - a[1])


def vector_unitario(origen, destino):
    """Vector unitario origen -> destino, o None si los puntos coinciden."""
    dx, dy = destino[0] - origen[0], destino[1] - origen[1]
    largo = math.hypot(dx, dy)
    if largo < 1e-6:
        return None
    return dx / largo, dy / largo


def rumbo_robot(delantero, trasero):
    """Vector unitario de marcha (ATRAS -> DELANTE), o None si no hay robot válido."""
    if delantero is None or trasero is None:
        return None
    if math.hypot(delantero[0] - trasero[0], delantero[1] - trasero[1]) < 1:
        return None
    return vector_unitario(trasero, delantero)


def angulo_a_direccion(rumbo, direccion):
    """Ángulo (grados) para girar desde rumbo hasta direccion; positivo = a la derecha
    en la imagen, igual que error_hacia_objetivo."""
    hx, hy = rumbo
    tx, ty = direccion
    return math.degrees(math.atan2(hx * ty - hy * tx, hx * tx + hy * ty))
