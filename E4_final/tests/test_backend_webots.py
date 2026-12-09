"""Pruebas con API Robot doble de prueba. No ejecuta el motor físico de Webots."""
import math
from pathlib import Path
import tempfile
import unittest
import cv2
import numpy as np
from backend_webots import BackendWebots
from autocalibracion import Calibrador, Pose, wrap
from vision_adaptativa import VisionAdaptativa
from perception import ColorConfig

class Motor:
    def __init__(self,limite): self.v=0.; self.limite=limite; self.pos=0.
    def setPosition(self,p): self.pos=p
    def setVelocity(self,v): self.v=float(v)
    def getMaxVelocity(self): return self.limite

class RobotDoble:
    def __init__(self,path,w=640,h=480,orden='BGR',limites=(4.,4.)):
        self.path=path; self.w=w; self.h=h; self.orden=orden; self.t=0.; self.dt=.05
        self.motores={n:Motor(l) for n,l in zip(('left wheel motor','right wheel motor'),limites)}
        self.produce=True; self.corto=False; self.termina=False; self.p=Pose(60,50,0,10); self.escala=4.
    def getBasicTimeStep(self): return 50
    def getTime(self): return self.t
    def getDevice(self,n): return self.motores[n]
    def step(self,ms):
        if self.termina: return -1
        self.t+=ms/1000
        a,b=[m.v for m in self.motores.values()]; u=(a+b)/2/(4/45); v=(a-b)/2/(4/45)
        p=self.p; h=math.radians(p.theta)
        self.p=Pose(p.x+u*.17*self.dt*math.cos(h),p.y+u*.17*self.dt*math.sin(h),wrap(p.theta+v*1.5*self.dt),10)
        if self.produce:
            im=np.zeros((self.h,self.w,3),dtype=np.uint8); p=self.p; h=math.radians(p.theta)
            for d,c in ((5,(255,0,0)),(-5,(0,0,255))):
                xy=(round((p.x+d*math.cos(h))*self.escala),round((p.y+d*math.sin(h))*self.escala))
                cv2.circle(im,xy,9,c,-1)
            cv2.circle(im,(450,250),9,(0,255,255),-1)
            datos=(im[:,:,::-1] if self.orden=='RGB' else im).tobytes()
            self.path.write_bytes(datos[:10] if self.corto else datos)
        return 0
    @property
    def velocidades(self): return tuple(m.v for m in self.motores.values())

class PruebasWebots(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory(); self.addCleanup(self.tmp.cleanup)
        self.path=Path(self.tmp.name)/'camera_b.raw'
    def backend(self,**kwargs):
        r=RobotDoble(self.path,**kwargs); b=BackendWebots(r,self.path,640,480,kwargs.get('orden','BGR'),espera_inicial=.25)
        return r,b
    def test_tiempo_de_simulacion_y_frame(self):
        r,b=self.backend(); ok,im=b.read(); self.assertTrue(ok); self.assertTrue(b.frame_valido); self.assertEqual(im.shape,(480,640,3)); self.assertEqual(b.reloj(),.05)
        self.assertEqual(b.ultimo_ack,.05)
    def test_conversion_comun_y_limite_asimetrico(self):
        r,b=self.backend(limites=(4,3)); b.read(); b.enviar(45,-45); self.assertEqual(r.velocidades,(3,-3))
        b.enviar(15,15); self.assertEqual(r.velocidades,(1,1)); b.release(); self.assertEqual(r.velocidades,(0,0))
    def test_frame_incompleto_parada(self):
        r,b=self.backend(); b.read(); b.enviar(25,25); r.corto=True
        ok,im=b.read(); self.assertTrue(ok); self.assertFalse(b.frame_valido); self.assertFalse(im.any()); self.assertEqual(r.velocidades,(0,0)); self.assertTrue(b.leer_respuestas()); b.enviar(25,25); self.assertEqual(r.velocidades,(0,0))
    def test_frame_viejo_y_recuperacion(self):
        r,b=self.backend(); b.read(); b.enviar(25,25); r.produce=False; b.read(); self.assertFalse(b.frame_valido); self.assertEqual(r.velocidades,(0,0)); r.produce=True; b.read(); self.assertTrue(b.frame_valido); self.assertEqual(b.leer_respuestas(),[])
    def test_raw_preexistente_no_se_reutiliza(self):
        self.path.write_bytes(bytes(640*480*3)); r,b=self.backend(); r.produce=False; ok,im=b.read(); self.assertTrue(ok); self.assertFalse(b.frame_valido); self.assertEqual(r.velocidades,(0,0))
    def test_RGB(self):
        r,b=self.backend(orden='RGB'); ok,im=b.read(); self.assertEqual(tuple(im[200,260]),(255,0,0))
    def test_fin_webots(self):
        r,b=self.backend(); b.read(); b.enviar(25,25); r.termina=True; self.assertEqual(b.read(),(False,None)); self.assertEqual(r.velocidades,(0,0))
    def test_calibracion_camara_motor_reloj(self):
        r,b=self.backend(); colores=[ColorConfig('DELANTE',(255,0,0),{'H':[115,125],'S':[150,255],'V':[150,255]}),ColorConfig('ATRAS',(0,0,255),{'H':[175,5],'S':[150,255],'V':[150,255]}),ColorConfig('BALON',(0,255,255),{'H':[25,35],'S':[150,255],'V':[150,255]})]
        v=VisionAdaptativa(19); c=Calibrador(4.)
        _,im=b.read(); _,blobs=v.procesar(im,colores); p=Pose.desde(blobs[0].centro,blobs[1].centro,4); c.iniciar(p,b.reloj())
        for _ in range(1900):
            _,im=b.read(); _,blobs=v.procesar(im,colores); p=Pose.desde(blobs[0].centro,blobs[1].centro,4) if all(blobs[:2]) else None
            rpm=c.actualizar(p,b.reloj(),b.frame_valido); b.enviar(*rpm)
            if not c.activo: break
        self.assertEqual(c.estado,'LISTO',c.mensaje); self.assertTrue(c.perfil.validado); self.assertEqual(r.velocidades,(0,0))

if __name__=='__main__': unittest.main()
