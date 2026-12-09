"""Datos físicos de cada frame, compartidos por las rutinas."""
from dataclasses import dataclass
from typing import Optional
from perception import Blob

Punto = tuple[float,float]

@dataclass
class EstadoCancha:
    estado_pid: Optional[tuple[float,float]]
    delantero: Optional[Blob]
    trasero: Optional[Blob]
    balon: Optional[Blob]
    frame: object
    linea_central: Optional[tuple[Punto,Punto]]=None
    centro_cancha: Optional[Punto]=None
    arco_propio: Optional[Punto]=None
    arco_enemigo: Optional[Punto]=None
    px_cm: Optional[float]=None
    campo: object=None
    lado_propio: str='azul'

    @property
    def posicion_robot(self):
        if self.delantero is None or self.trasero is None: return None
        f,r=self.delantero.centro,self.trasero.centro
        return ((f[0]+r[0])/2,(f[1]+r[1])/2)

    @property
    def posicion_balon(self):
        return None if self.balon is None else self.balon.centro

    @property
    def lado_enemigo(self):
        return 'rojo' if self.lado_propio=='azul' else 'azul'


def construir_estado(frame, blobs, colores, estado_pid, px_cm=None,campo=None,lado='azul'):
    detectados={c.nombre:b for c,b in zip(colores,blobs)}
    c=EstadoCancha(estado_pid,detectados.get('DELANTE'),detectados.get('ATRAS'),detectados.get('BALON'),frame,px_cm=px_cm,campo=campo,lado_propio=lado)
    if campo is not None:
        c.linea_central=(campo.proyectar((.5,0)),campo.proyectar((.5,1)))
        c.centro_cancha=campo.proyectar((.5,.5));c.arco_propio=campo.arco(lado);c.arco_enemigo=campo.arco(c.lado_enemigo)
    return c
