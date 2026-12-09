import tempfile
import unittest
from pathlib import Path
from instalar_webots import instalar,BASE

class PruebasInstalador(unittest.TestCase):
    def test_copia_sin_modificar_original(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo=Path(tmp); base=repo/'E4/real_integration'; (base/'rutinas').mkdir(parents=True)
            for n in BASE: (base/n).write_text('')
            (base/'perception.py').write_text('class Blob: pass\nclass ColorConfig: pass\nclass InterfazPercepcion: pass\n')
            for n in ('gestor','movimientos','tipos','manual','automatico'): (base/'rutinas'/f'{n}.py').write_text('')
            mundos=repo/'simulador/worlds'; mundos.mkdir(parents=True); mundo=mundos/'simulador.wbt'; original='#VRML_SIM R2023b utf8\nRobot {\n  controller "blank_controller"\n}\nRobot {\n  controller "referee_supervisor"\n}\n'; mundo.write_text(original)
            nuevo,destino=instalar(repo)
            self.assertEqual(mundo.read_text(),original); self.assertIn('controller "e4_autocal_webots"',nuevo.read_text()); self.assertIn('controller "referee_supervisor"',nuevo.read_text()); self.assertTrue((destino/'backend_webots.py').is_file()); self.assertTrue((destino/'rutinas/gestor.py').is_file()); self.assertFalse((base/'backend_webots.py').exists())
            with self.assertRaises(ValueError): instalar(repo)
    def test_mundo_incompatible_no_escribe(self):
        with tempfile.TemporaryDirectory() as tmp:
            repo=Path(tmp); mundos=repo/'simulador/worlds'; mundos.mkdir(parents=True); (mundos/'simulador.wbt').write_text('Robot {}')
            with self.assertRaises(ValueError): instalar(repo)
            self.assertFalse((mundos/'E4_autocalibracion.wbt').exists())
