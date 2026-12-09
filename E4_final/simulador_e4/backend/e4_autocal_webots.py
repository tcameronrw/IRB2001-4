"""Entrada Webots. La selección de rutinas y los ensayos se realizan desde la GUI."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
from backend_webots import BackendWebots

ROOT=Path(__file__).resolve().parent

def configuracion():
    p=argparse.ArgumentParser()
    p.add_argument('--config',type=Path,default=ROOT/'config_webots.json')
    a=p.parse_args()
    c=json.loads(a.config.read_text(encoding='utf-8-sig'))
    if c['diametro_cm']<=0 or c['margen_cm'] < 3 or c['escala_referencia']<=0:
        raise ValueError('Medidas invalidas: diametro/escala positivos y margen >=3 cm')
    if c['modo'] not in ('manual','automatico') or not 5<=c['alcance_golpe_cm']<=50:
        raise ValueError('Modo o alcance invalido')
    if c['modo']=='automatico' and c.get('rutinas'):
        raise ValueError('Las rutinas iniciales son solo para modo manual')
    return c

def main():
    c=configuracion()
    # Importación dentro de Webots; las pruebas usan motores simulados de prueba.
    from controller import Robot
    from robot_fisico_autocal import ejecutar
    salida=ROOT/'resultados_sim'; salida.mkdir(exist_ok=True)
    robot=Robot()
    backend=BackendWebots(robot,ROOT/c['raw'],c['width'],c['height'],c['orden_raw'],c['max_rad_s'])
    args=SimpleNamespace(camera=0,port=None,dry_run=bool(c.get('solo_vision',False)),modo=c['modo'],rutinas=c.get('rutinas'),
        hsv=ROOT/'hsv_webots.json',usar_perfil=bool(c.get('usar_perfil',True)),sin_cargar=bool(c.get('sin_cargar',False)),perfil=salida/'calibracion_movimiento.json',
        extra=salida/'calibracion_avanzada.json',alcance_golpe_cm=float(c['alcance_golpe_cm']),
        escala_referencia=float(c['escala_referencia']),diametro_cm=float(c['diametro_cm']),offset_cm=None,
        margen_cm=float(c['margen_cm']),width=int(c['width']),height=int(c['height']))
    try: ejecutar(args,backend=backend)
    finally: backend.release()

if __name__=='__main__': main()
