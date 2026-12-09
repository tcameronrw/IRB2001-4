"""Adapta exclusivamente la fase de impacto de golpear_arco al ensayo medido."""
import math
from autocalibracion import wrap, CONV, clip
from calibracion_avanzada import dist, proy, lateral

IMPULSO='GOLPE CALIBRADO: IMPULSO'
def _vec_unit(a, b):
    dx, dy = b[0]-a[0], b[1]-a[1]
    n = math.hypot(dx, dy)
    return (dx/n, dy/n) if n > 1e-6 else None
def _ang_dir(a, b):
    return math.degrees(math.atan2(a[0]*b[1]-a[1]*b[0], a[0]*b[0]+a[1]*b[1]))


def instalar(movimientos,par,tipos,obtener_datos):
    original=movimientos.RUTINAS['golpear_arco']
    def golpe(c,dt,m):
        datos=obtener_datos()
        if not datos or not datos.golpe: return tipos.pendiente('Golpe: falta calibracion de alcance')
        if m.get('fase') not in ('GOLPEAR','GOLPE_REPOSO','GOLPE_IMPULSO'):
            return original(c,dt,m)
        f=c.delantero.centro if c.delantero else None; r=c.trasero.centro if c.trasero else None; b=c.posicion_balon; a=c.arco_enemigo
        if any(x is None for x in (f,r,b,a)): return tipos.pendiente('Golpe: vision incompleta')
        s=datos.escala; g=datos.golpe; h=getattr(movimientos,'vector_unitario',_vec_unit)(r,f)
        if h is None: return tipos.pendiente('Golpe: direccion indefinida')
        if m['fase']=='GOLPE_IMPULSO':
            m['t']+=dt
            # Reproduce la duracion ensayada; no empuja indefinidamente.
            if m['t']>=g['duracion_s'] or dist(f,m['f0'])/s>=8:
                m['fase']='GOLPE_REPOSO'; m['t']=0.; return tipos.Resultado(fase='GOLPE: REPOSO',estado=tipos.EN_CURSO)
            return tipos.Resultado(g['rpm']/(CONV*par.ESCALA_VELOCIDAD_FISICA),0.,IMPULSO,tipos.EN_CURSO)
        if m['fase']=='GOLPE_REPOSO':
            m['t']+=dt
            if m['t']<max(3,min(7.5,g.get('reposo_s',2.5)+.5)): return tipos.Resultado(fase='GOLPE: REPOSO',estado=tipos.EN_CURSO)
            if c.balon_en_arco_enemigo and dist(m['b0'],b)/s>=1: return tipos.Resultado(fase='GOL VALIDADO',estado=tipos.COMPLETADA)
            return tipos.pendiente('Golpe terminado sin gol; recolocar y probar otra vez')
        if c.balon_en_arco_enemigo: return tipos.Resultado(fase='BALON EN ARCO',estado=tipos.COMPLETADA)
        meta=getattr(movimientos,'vector_unitario',_vec_unit)(b,a)
        if meta is None: return tipos.pendiente('Golpe: direccion indefinida')
        ang=getattr(movimientos,'angulo_a_direccion',_ang_dir)(h,meta)
        gap=proy(f,b,h)/s-datos.offset_cm-datos.radio_balon_cm
        lat=abs(lateral(f,b,h))/s
        if lat>max(1.5,datos.radio_balon_cm*.6) or gap<.6:
            return tipos.pendiente('Golpe: contacto o alineacion fuera del ensayo; recolocar')
        if abs(ang)>par.TOLERANCIA_ANGULO_GRADOS:
            m['quieto']=0.
            return tipos.Resultado(0.,clip(-par.KP_GIRO*ang,-par.MAX_GIRO,par.MAX_GIRO),'GOLPE: ALINEAR',tipos.EN_CURSO)
        if gap>g['gap_cm']+.6:
            m['quieto']=0.
            u=min(par.KP_AVANCE*(gap-g['gap_cm'])*s,par.VELOCIDAD_EMPUJE)
            return tipos.Resultado(u,0.,'GOLPE: APROXIMAR',tipos.EN_CURSO)
        if abs(gap-g['gap_cm'])>.6: return tipos.pendiente('Golpe: distancia inicial no coincide con ensayo')
        if dist(b,a)/s>g['alcance_cm']+2: return tipos.pendiente('Arco fuera del alcance calibrado; acerca el balon o ensaya mayor alcance')
        # Reposo previo para no comenzar el golpe durante un pulso de aproximacion.
        m['quieto']=m.get('quieto',0.)+dt
        if m['quieto']<.8: return tipos.Resultado(fase='GOLPE: PREPARAR',estado=tipos.EN_CURSO)
        m.update(fase='GOLPE_IMPULSO',t=0.,f0=f,b0=b)
        return tipos.Resultado(g['rpm']/(CONV*par.ESCALA_VELOCIDAD_FISICA),0.,IMPULSO,tipos.EN_CURSO)
    movimientos.RUTINAS['golpear_arco']=golpe
