"""Pruebas sin camara ni motores para el panel de seleccion de rutinas."""
import unittest
import numpy as np
from panel_rutinas import PanelRutinas, RUTINAS


class PruebasPanel(unittest.TestCase):
    def setUp(self):
        self.panel=PanelRutinas(370,'manual',[],dict(RUTINAS))

    def test_intercambio_de_panel(self):
        p=self.panel
        self.assertEqual(p.accion(260,30),('vista','rutinas'))
        self.assertIsNone(p.accion(100,140))  # Color, no rutina.
        p.alternar()
        self.assertEqual(p.accion(100,140),('rutina','orientar_balon'))
        self.assertEqual(p.accion(100,30),('vista','percepcion'))
        p.alternar(); self.assertEqual(p.vista,'percepcion')

    def test_orden_seleccion_quitar_y_limpiar(self):
        p=self.panel; p.alternar()
        for i in (2,0,5): self.assertTrue(p.editar(p.accion(100,140+37*i)))
        self.assertEqual(p.config(),('manual',('aproximar_balon','orientar_balon','golpear_arco')))
        self.assertTrue(p.editar(p.accion(100,140)))
        self.assertEqual(p.secuencia,['aproximar_balon','golpear_arco'])
        self.assertTrue(p.editar(p.accion(100,490)))
        self.assertEqual(p.secuencia,['aproximar_balon'])
        self.assertTrue(p.editar(p.accion(260,490)))
        with self.assertRaises(ValueError): p.config()

    def test_automatico_conserva_secuencia(self):
        p=self.panel; p.alternar(); p.seleccionar('ir_centro')
        self.assertTrue(p.editar(p.accion(260,80)))
        self.assertEqual(p.config(),('automatico',None))
        self.assertEqual(p.accion(100,140),('ignorar',None))
        self.assertFalse(p.seleccionar('golpear_arco'))
        self.assertTrue(p.editar(p.accion(100,80)))
        self.assertEqual(p.config(),('manual',('ir_centro',)))

    def test_inicio_es_intencion_no_mutacion(self):
        p=self.panel; p.alternar()
        self.assertEqual(p.accion(150,680),('ejecutar',None))
        self.assertEqual(p.secuencia,[])
        self.assertEqual(p.accion(600,680),None)

    def test_render_preserva_vista_camara(self):
        p=self.panel; rng=np.random.default_rng(1)
        img=rng.integers(0,256,(780,1280,3),dtype=np.uint8)
        original=img.copy()
        p.dibujar(img,calibrado=False,armado=False,calibrando=False)
        np.testing.assert_array_equal(img[57:,:],original[57:,:])
        np.testing.assert_array_equal(img[:,370:],original[:,370:])
        p.alternar(); p.seleccionar('orientar_balon'); p.seleccionar('ir_centro')
        p.dibujar(img,calibrado=True,armado=True,calibrando=False,actual='orientar_balon',requisitos={'ir_centro':False,'orientar_balon':True})
        np.testing.assert_array_equal(img[:,370:],original[:,370:])
        self.assertFalse(np.array_equal(img[100:400,:370],original[100:400,:370]))

    def test_nombres_disponibles_del_gestor(self):
        p=PanelRutinas(370,'manual',['ir_centro'],['ir_centro','orientar_balon'])
        self.assertFalse(p.seleccionar('golpear_arco'))
        self.assertEqual(len(p.filas),2)
        self.assertEqual(p.config(),('manual',('ir_centro',)))


if __name__=='__main__': unittest.main(verbosity=2)
