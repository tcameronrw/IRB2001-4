"""Pruebas sinteticas; ejecutar junto a los archivos del proyecto E4."""
import math
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
import cv2
import numpy as np
from perception import ColorConfig
from autocalibracion import (Calibrador, Pose, Perfil, EjecutorSecuencial,
                             ControladorCorregido, aplicar_perfil, wrap)
from vision_adaptativa import VisionAdaptativa, limites_visibles, centro_por_circulo


def simular(g,a):
    c=Calibrador(3); p=Pose(60,60,0,10); c.iniciar(p,0); cmd=(0,0)
    for i in range(1,2000):
        t=i*.05; u=(cmd[0]+cmd[1])/2; v=(cmd[0]-cmd[1])/2
        p=Pose(p.x+u*a*.05*math.cos(math.radians(p.theta)),p.y+u*a*.05*math.sin(math.radians(p.theta)),wrap(p.theta+v*g*.05),10)
        cmd=c.actualizar(p,t)
        assert cmd[0]==cmd[1] or cmd[0]==-cmd[1]
        if not c.activo: break
    return c,p,cmd


def colores():
    return [ColorConfig('DELANTE',(255,0,0),{'H':[115,125],'S':[150,255],'V':[150,255]}),
            ColorConfig('ATRAS',(0,0,255),{'H':[175,5],'S':[150,255],'V':[150,255]}),
            ColorConfig('BALON',(0,255,255),{'H':[25,35],'S':[150,255],'V':[150,255]})]


def imagen(factor=1):
    im=np.zeros((240*factor,320*factor,3),np.uint8)
    for x,y,c in [(140,100,(255,0,0)),(105,100,(0,0,255)),(200,110,(0,255,255))]:
        cv2.circle(im,(x*factor,y*factor),10*factor,c,-1)
    return im


class Pruebas(unittest.TestCase):
    def test_calibracion_tres_plantas_y_signos(self):
        for g,a in [(1.5,.17),(.6,.08),(2.5,.25),(-1.5,-.17)]:
            with self.subTest(g=g,a=a):
                c,p,cmd=simular(g,a)
                self.assertEqual(c.estado,'LISTO',c.mensaje); self.assertTrue(c.perfil.validado)
                self.assertEqual(c.perfil.giro_signo,1 if g>0 else -1)
                self.assertEqual(c.perfil.avance_signo,1 if a>0 else -1)
                self.assertEqual(cmd,(0,0))
                with tempfile.TemporaryDirectory() as d:
                    r=Path(d)/'perfil.json'; c.perfil.guardar(r); self.assertEqual(Perfil.cargar(r),c.perfil)

    def test_sin_respuesta(self):
        c,p,cmd=simular(0.,0.); self.assertEqual(c.estado,'ERROR'); self.assertEqual(cmd,(0,0)); self.assertIsNone(c.perfil)

    def test_cancelacion_perdida_pose(self):
        c=Calibrador(3); c.iniciar(Pose(30,30,0,10),0)
        self.assertEqual(c.actualizar(None,.5),(0,0)); self.assertEqual(c.estado,'ERROR')

    def test_cancelacion_limites(self):
        c=Calibrador(3); p=Pose(30,30,0,10); c.iniciar(p,0)
        self.assertEqual(c.actualizar(p,.5,False),(0,0)); self.assertEqual(c.estado,'ERROR')

    def test_ordenes_puras_y_pausa(self):
        c,_,_=simular(1.5,.17); e=EjecutorSecuencial(c.perfil)
        self.assertEqual(e.actualizar(1,0,0),(15,15)); self.assertEqual(e.actualizar(1,-1,.1),(0,0))
        self.assertEqual(e.actualizar(1,-1,.2),(0,0))
        r=e.actualizar(1,-1,.7); self.assertEqual(r[0],-r[1]); self.assertGreater(r[0],0)
        self.assertEqual(e.actualizar(0,0,.8),(0,0))

    def test_reorientacion(self):
        c,_,_=simular(1.5,.17); par=SimpleNamespace(ESCALA_VELOCIDAD_FISICA=1.,FRAMES_DETENIDO=5)
        aplicar_perfil(par,c.perfil,3); ctrl=ControladorCorregido(par)
        for _ in range(par.FRAMES_ALINEADO): self.assertEqual(ctrl.actualizar((100,0)),(0,0))
        u,v=ctrl.actualizar((100,0)); self.assertGreater(u,0); self.assertEqual(v,0)
        self.assertEqual(ctrl.actualizar((100,30)),(0,0)); self.assertEqual(ctrl.fase,ctrl.ORIENTAR)
        u,v=ctrl.actualizar((100,30)); self.assertEqual(u,0); self.assertLess(v,0)

    def test_parcial_y_perdida(self):
        v=VisionAdaptativa(20); cs=colores(); im=imagen(); _,b=v.procesar(im,cs)
        self.assertTrue(all(x is not None for x in b)); self.assertEqual(b[0].area,317)
        im[90:107,130:151]=0; _,b=v.procesar(im,cs)
        self.assertIsNotNone(b[0]); self.assertLess(b[0].area,80); self.assertLess(abs(b[0].centro[1]-100),3)
        im[80:120,125:155]=0; _,b=v.procesar(im,cs)
        self.assertIsNone(b[0]); self.assertIsNone(b[1])

    def test_escala_resolucion_doble(self):
        v=VisionAdaptativa(); cs=colores(); _,b=v.procesar(imagen(2),cs)
        self.assertTrue(all(x is not None for x in b))
        self.assertAlmostEqual(v.estimar_diametro(b,cs),41,delta=1)

    def test_cancha_sin_lateral_izquierdo(self):
        m=np.zeros((240,320),np.uint8)
        cv2.line(m,(0,40),(300,40),255,3); cv2.line(m,(0,210),(300,210),255,3)
        cv2.line(m,(300,40),(300,210),255,3); cv2.line(m,(140,40),(140,210),255,2)
        cv2.circle(m,(140,125),28,255,3)
        lim=limites_visibles(m,m.shape); self.assertIsNotNone(lim); self.assertEqual(lim[0],0)
        centro=centro_por_circulo(m,lim); self.assertIsNotNone(centro)
        self.assertLess(math.hypot(centro[0]-140,centro[1]-125),5)

if __name__=='__main__': unittest.main(verbosity=2)
