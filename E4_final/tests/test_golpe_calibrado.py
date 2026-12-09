"""Prueba de la transicion de impacto sin dependencias del firmware."""
import unittest
from types import SimpleNamespace
from dataclasses import dataclass
import math
from calibracion_avanzada import DatosExtra
from golpe_calibrado import instalar,IMPULSO

@dataclass
class Resultado:
    u:float=0.; v:float=0.; fase:str=''; estado:str='EN_CURSO'

def unit(a,b):
    x=b[0]-a[0]; y=b[1]-a[1]; d=math.hypot(x,y); return (x/d,y/d) if d else None

def ang(a,b): return math.degrees(math.atan2(a[0]*b[1]-a[1]*b[0],a[0]*b[0]+a[1]*b[1]))

class PruebaGolpe(unittest.TestCase):
    def setUp(self):
        self.d=DatosExtra(3,10,2,2,golpe=dict(rpm=35,gap_cm=2,alcance_cm=25,duracion_s=.4))
        self.t=SimpleNamespace(Resultado=Resultado,EN_CURSO='EN_CURSO',COMPLETADA='COMPLETADA',pendiente=lambda m:Resultado(fase=m,estado='PENDIENTE'))
        self.m=SimpleNamespace(RUTINAS={'golpear_arco':lambda c,dt,m:Resultado(fase='ORIGINAL')},vector_unitario=unit,angulo_a_direccion=ang)
        par=SimpleNamespace(ESCALA_VELOCIDAD_FISICA=1.,TOLERANCIA_ANGULO_GRADOS=4.,KP_GIRO=.1,MAX_GIRO=3.,KP_AVANCE=.1,VELOCIDAD_EMPUJE=2.)
        instalar(self.m,par,self.t,lambda:self.d); self.f=self.m.RUTINAS['golpear_arco']
        self.c=SimpleNamespace(delantero=SimpleNamespace(centro=(30,30)),trasero=SimpleNamespace(centro=(0,30)),posicion_balon=(48,30),arco_enemigo=(100,30),balon_en_arco_enemigo=False)
    def test_golpe_no_se_dispara_al_contactar(self):
        self.c.posicion_balon=(42,30); r=self.f(self.c,.1,{'fase':'GOLPEAR'}); self.assertEqual(r.estado,'PENDIENTE'); self.assertEqual(r.u,0)
    def test_reproduce_pulso_y_exige_gol(self):
        m={'fase':'GOLPEAR'}; r=None
        for _ in range(10):
            r=self.f(self.c,.1,m)
            if r.fase==IMPULSO: break
        self.assertEqual(r.fase,IMPULSO); self.assertEqual(r.v,0); self.assertGreater(r.u,0)
        for _ in range(5): r=self.f(self.c,.1,m)
        self.assertEqual(m['fase'],'GOLPE_REPOSO'); self.assertEqual(r.u,0)
        for _ in range(31): r=self.f(self.c,.1,m)
        self.assertEqual(r.estado,'PENDIENTE')
        self.c.balon_en_arco_enemigo=True; self.c.posicion_balon=(100,30); r=self.f(self.c,.1,m); self.assertEqual(r.estado,'COMPLETADA')
    def test_limita_alcance(self):
        self.c.arco_enemigo=(150,30); r=self.f(self.c,.1,{'fase':'GOLPEAR'}); self.assertEqual(r.estado,'PENDIENTE')

if __name__=='__main__': unittest.main(verbosity=2)
