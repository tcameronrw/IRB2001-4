"""Estrategia inicial y editable. El modo manual sigue siendo el predeterminado."""

def decidir(cancha, rutina_actual, ultima_completada):
    if cancha.campo is None or cancha.posicion_balon is None or cancha.posicion_robot is None:
        return None
    if cancha.campo.en_arco(cancha.posicion_balon, cancha.lado_enemigo):
        return None
    if cancha.campo.en_arco(cancha.posicion_balon, cancha.lado_propio):
        return None  # No intentar salir desde dentro del arco sin plan de escape.
    x, _ = cancha.campo.normalizar(cancha.posicion_balon)
    cerca_arco_propio = x < .20 if cancha.lado_propio == 'azul' else x > .80
    if cerca_arco_propio:
        return 'interponer_robot'  # Posicionamiento, no defensa dinámica.
    return 'empujar_arco'
