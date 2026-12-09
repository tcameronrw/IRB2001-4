import unittest
import tempfile
import json
import math
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from autocalibracion import Perfil, Pose, EjecutorSecuencial, wrap
from calibracion_avanzada import (DatosExtra, Ensayo, registrar_ensayo, medidas_geometria, evaluar_rutina)
from panel_rutinas import PanelDiagnostico,RUTINAS


def perfil(signo=1): return Perfil(1,signo,15,15,1.4,.2,0,0,3,10,validado=True)


def simular(tipo, *, sentido=1, deriva=.1, golpe_ok=True, contacto=True):
    pf=perfil(sentido); d=DatosExtra(3,10,2,2)
    if tipo=='golpe': d.contacto={'rpm':15,'distancia_contacto_cm':4,'incertidumbre_cm':.5}
    p=Pose(60,60,0,10); b=(110,60) if tipo=='deriva' else (72,60) if tipo=='contacto' else (71,60)
    en=Ensayo(tipo,pf,d,20); en.iniciar(p,b,0,(10,10,160,110)); cmd=(0,0); velocidad_balon=0
    for i in range(1,1600):
        dt=.05; t=i*dt; v=sentido*cmd[0]*.2; h=math.radians(p.theta)
        p=Pose(p.x+v*dt*math.cos(h),p.y+v*dt*math.sin(h),wrap(p.theta+v*dt*deriva),10)
        # Modelo sintetico de contacto: el balon no atraviesa el frente.
        if tipo!='deriva' and contacto and v>0 and p.x+9>=b[0]:
            if tipo=='contacto': b=(p.x+9,b[1])
            elif velocidad_balon==0: velocidad_balon=18 if golpe_ok else 2
        if velocidad_balon>0:
            b=(b[0]+velocidad_balon*dt,b[1]); velocidad_balon=max(0,velocidad_balon-6*dt)
        cmd=en.actualizar(p,b,t)
        assert cmd[0]==cmd[1]
        if not en.activo: break
    return en,d,p,b,cmd


class PruebasExtra(unittest.TestCase):
    def test_geometria(self):
        self.assertAlmostEqual(medidas_geometria(Pose(20,20,90,10),(20,28)),3)
        with self.assertRaises(ValueError): medidas_geometria(Pose(20,20,0,10),(20,20))
        with self.assertRaises(ValueError): medidas_geometria(Pose(20,20,0,10),(29,25))
    def test_deriva_ida_vuelta(self):
        for sentido in (1,-1):
            e,d,p,b,cmd=simular('deriva',sentido=sentido,deriva=.18)
            self.assertEqual(e.estado,'LISTO',e.mensaje); self.assertEqual(cmd,(0,0)); self.assertLess(e.resultado['regreso_error_cm'],2)
            self.assertAlmostEqual(e.resultado['deg_cm'],.18,delta=.03)
            registrar_ensayo(d,e); self.assertIsNotNone(d.deriva)
    def test_contacto_validado_y_retroceso(self):
        e,d,p,b,cmd=simular('contacto',deriva=0)
        self.assertEqual(e.estado,'LISTO',e.mensaje); self.assertEqual(cmd,(0,0)); self.assertAlmostEqual(e.resultado['distancia_contacto_cm'],4,delta=.7)
        self.assertGreater(b[0]-(p.x+9),2); registrar_ensayo(d,e); self.assertIsNotNone(d.contacto)
    def test_contacto_no_inventado(self):
        e,d,_,_,cmd=simular('contacto',deriva=0,contacto=False)
        self.assertEqual(e.estado,'ERROR',e.mensaje); self.assertEqual(cmd,(0,0)); registrar_ensayo(d,e); self.assertIsNone(d.contacto)
    def test_golpe_alcance_exitoso(self):
        e,d,p,b,cmd=simular('golpe',deriva=0)
        self.assertEqual(e.estado,'LISTO',e.mensaje); self.assertEqual(cmd,(0,0)); self.assertTrue(e.resultado['ok'],e.resultado)
        registrar_ensayo(d,e); self.assertIsNotNone(d.golpe); self.assertEqual(d.golpe['rpm'],25)
    def test_golpe_insuficiente_no_valida(self):
        e,d,_,_,cmd=simular('golpe',deriva=0,golpe_ok=False)
        self.assertEqual(e.estado,'LISTO',e.mensaje); self.assertEqual(cmd,(0,0)); self.assertFalse(e.resultado['ok']); registrar_ensayo(d,e); self.assertIsNone(d.golpe); self.assertEqual(len(d.ensayos_golpe),1)
    def test_cancelacion_por_seguridad(self):
        d=DatosExtra(3,10); e=Ensayo('deriva',perfil(),d); p=Pose(60,60,0,10)
        e.iniciar(p,(110,60),0,(10,10,150,110)); self.assertTrue(e.activo)
        self.assertEqual(e.actualizar(p,(110,60),1,False),(0,0)); self.assertEqual(e.estado,'ERROR')
    def test_rechazo_setup_inseguro(self):
        d=DatosExtra(3,10,2,2); e=Ensayo('contacto',perfil(),d); p=Pose(60,60,0,10)
        e.iniciar(p,(73,65),0,(10,10,150,110)); self.assertFalse(e.activo)
        e=Ensayo('deriva',perfil(),d); e.iniciar(p,(110,60),0,(10,10,75,110)); self.assertFalse(e.activo)
    def test_aplica_parametros_y_guarda(self):
        pf=perfil(); e=EjecutorSecuencial(pf); d=DatosExtra(3,10,2,2,deriva={'pulso_max_s':.22},contacto={'rpm':15,'distancia_contacto_cm':4,'incertidumbre_cm':.6},golpe={'rpm':35,'gap_cm':2})
        par=SimpleNamespace(ESCALA_VELOCIDAD_FISICA=1,TOLERANCIA_ANGULO_GRADOS=4,ANGULO_SOLO_GIRO_GRADOS=20,DISTANCIA_DETRAS_BALON_PX=30)
        d.aplicar(par,pf,e); self.assertEqual(par.OFFSET_FRENTE_PX,6); self.assertEqual(par.DISTANCIA_CONTACTO_PX,12); self.assertEqual(e.pulso_avance_max,.22)
        with tempfile.TemporaryDirectory() as td:
            r=Path(td)/'cal.json'; d.guardar(r); self.assertEqual(json.loads(r.read_text())['offset_cm'],2)
    def test_validacion_independiente(self):
        inicio=dict(pose=Pose(50,50,0,10),balon=(75,50),centro=(60,50),propio=(20,50),gap=16,gol=False)
        fin=dict(inicio,pose=Pose(62,50,0,10),gap=4)
        self.assertTrue(evaluar_rutina('aproximar_balon',inicio,fin,True)[0]); self.assertFalse(evaluar_rutina('aproximar_balon',inicio,dict(fin,balon=(78,50)),True)[0]); self.assertFalse(evaluar_rutina('golpear_arco',inicio,fin,True)[0])
    def test_panel_tres_vistas(self):
        p=PanelDiagnostico(370,'manual',['ir_centro'],dict(RUTINAS)); p.alternar(); p.alternar(); self.assertEqual(p.vista,'diagnostico'); self.assertEqual(p.accion(100,100),('diagnostico','geometria')); self.assertEqual(p.accion(100,540),('diagnostico','prueba')); self.assertEqual(p.accion(100,680),('diagnostico','parar'))
        img=np.zeros((780,1280,3),np.uint8); p.dibujar(img,datos=DatosExtra(3,10),calibrado=True,armado=False,calibrando=False); self.assertFalse(img[:,370:].any()); p.alternar(); self.assertEqual(p.vista,'percepcion'); self.assertEqual(p.secuencia,['ir_centro'])

if __name__=='__main__': unittest.main(verbosity=2)
