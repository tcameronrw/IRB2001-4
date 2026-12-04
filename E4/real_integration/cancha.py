# Datos de cada frame para las rutinas
import math
from dataclasses import dataclass
from typing import Optional

import cv2
import parameters as par
from geometria import vector_unitario
from perception import Blob

Punto = tuple[float, float]


@dataclass
class EstadoCancha:
    estado_pid: Optional[tuple[float, float]]
    delantero: Optional[Blob]
    trasero: Optional[Blob]
    balon: Optional[Blob]
    frame: object
    # Si no se entregan, los arcos se calculan desde el frame y par.LADO_ARCO_ENEMIGO.
    linea_central: Optional[tuple[Punto, Punto]] = None
    centro_cancha: Optional[Punto] = None
    arco_propio: Optional[Punto] = None
    arco_enemigo: Optional[Punto] = None

    def __post_init__(self):
        if self.linea_central is None and self.centro_cancha is None:
            self.linea_central = self.detectar_linea_central(self.frame)
        if self.centro_cancha is None and self.linea_central is not None:
            primero, segundo = self.linea_central
            self.centro_cancha = (
                (primero[0] + segundo[0]) / 2,
                (primero[1] + segundo[1]) / 2,
            )
        if self.arco_propio is None and self.arco_enemigo is None:
            arcos = self.calcular_arcos(self.frame, par.LADO_ARCO_ENEMIGO)
            if arcos is not None:
                self.arco_propio, self.arco_enemigo = arcos

    @staticmethod
    def calcular_arcos(frame, lado) -> Optional[tuple[Punto, Punto]]:
        """Devuelve (arco_propio, arco_enemigo) como centro de cada línea de arco.

        Supone que el frame encuadra la cancha completa; si no, pasar arcos calibrados.
        """
        if frame is None or len(frame.shape) < 2:
            return None
        alto, ancho = frame.shape[:2]
        m = par.MARGEN_ARCO_FRAC
        puntos = {
            "derecha": ((ancho * m, alto / 2), (ancho * (1 - m), alto / 2)),
            "izquierda": ((ancho * (1 - m), alto / 2), (ancho * m, alto / 2)),
            "abajo": ((ancho / 2, alto * m), (ancho / 2, alto * (1 - m))),
            "arriba": ((ancho / 2, alto * (1 - m)), (ancho / 2, alto * m)),
        }
        if lado not in puntos:
            raise ValueError(f"LADO_ARCO_ENEMIGO inválido: {lado}")
        return puntos[lado]

    @property
    def semiancho_arco_px(self) -> float:
        if self.frame is None or len(self.frame.shape) < 2:
            return 0.0
        return min(self.frame.shape[:2]) * par.ANCHO_ARCO_FRAC / 2

    @staticmethod
    def _punto_en_arco(punto, arco, otro_arco, semiancho) -> bool:
        if punto is None or arco is None or otro_arco is None:
            return False
        eje = vector_unitario(otro_arco, arco)  # Hacia afuera de la cancha
        if eje is None:
            return False
        rx, ry = punto[0] - arco[0], punto[1] - arco[1]
        profundidad = rx * eje[0] + ry * eje[1]
        lateral = rx * eje[1] - ry * eje[0]
        return profundidad >= -par.MARGEN_GOL_PX and abs(lateral) <= semiancho

    @property
    def balon_en_arco_enemigo(self) -> bool:
        return self._punto_en_arco(self.posicion_balon, self.arco_enemigo,
                                   self.arco_propio, self.semiancho_arco_px)

    @property
    def balon_en_arco_propio(self) -> bool:
        return self._punto_en_arco(self.posicion_balon, self.arco_propio,
                                   self.arco_enemigo, self.semiancho_arco_px)

    @staticmethod
    def detectar_linea_central(frame) -> Optional[tuple[Punto, Punto]]:
        """Busca una línea oscura transversal cerca del centro del frame."""
        if frame is None or len(frame.shape) < 2:
            return None

        alto, ancho = frame.shape[:2]
        if ancho < 2 or alto < 2:
            return None

        eje_largo = 0 if ancho >= alto else 1
        largo, corto = (ancho, alto) if eje_largo == 0 else (alto, ancho)
        bordes = cv2.Canny(cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY), 40, 100)
        lineas = cv2.HoughLinesP(
            bordes,
            rho=1,
            theta=math.pi / 180,
            threshold=max(20, int(corto * 0.2)),
            minLineLength=int(corto * 0.4),
            maxLineGap=int(corto * 0.08),
        )
        if lineas is None:
            return None

        centro_eje = largo / 2
        candidatas = []
        for linea in lineas.reshape(-1, 4):  # (N,1,4) en OpenCV 4, (N,4) en 5
            x1, y1, x2, y2 = map(float, linea)
            dx, dy = x2 - x1, y2 - y1
            longitud = math.hypot(dx, dy)
            componente_largo = abs(dx) if eje_largo == 0 else abs(dy)
            componente_corto = abs(dy) if eje_largo == 0 else abs(dx)
            posicion = (x1 + x2) / 2 if eje_largo == 0 else (y1 + y2) / 2
            if (longitud < corto * 0.4
                    or componente_corto < componente_largo * 0.8
                    or abs(posicion - centro_eje) > largo * 0.2):
                continue
            candidatas.append((longitud, abs(posicion - centro_eje), (x1, y1), (x2, y2)))

        if not candidatas:
            return None
        _, _, primero, segundo = max(candidatas, key=lambda item: (item[0], -item[1]))
        return primero, segundo

    @property
    def posicion_robot(self) -> Optional[Punto]:
        if self.delantero is None or self.trasero is None:
            return None
        f, r = self.delantero.centro, self.trasero.centro
        return ((f[0] + r[0]) / 2, (f[1] + r[1]) / 2)

    @property
    def posicion_balon(self) -> Optional[Punto]:
        return None if self.balon is None else self.balon.centro


def construir_estado(frame, blobs, colores, estado_pid):
    detectados = {c.nombre: b for c, b in zip(colores, blobs)}
    return EstadoCancha(estado_pid, detectados.get("DELANTE"),
                       detectados.get("ATRAS"), detectados.get("BALON"), frame)
