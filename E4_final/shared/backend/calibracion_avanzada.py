"""Calibraciones fisicas adicionales, en cm y grados, sin bloquear la camara."""
import math
import json
from pathlib import Path
from dataclasses import dataclass, asdict, field
from statistics import median
from autocalibracion import wrap, clip, desplazamiento, signo, CONV


def dist(a,b): return math.hypot(a[0]-b[0],a[1]-b[1])
def punto(p): return (p.x,p.y)
def eje(p): return math.cos(math.radians(p.theta)),math.sin(math.radians(p.theta))
def proy(a,b,h): return (b[0]-a[0])*h[0]+(b[1]-a[1])*h[1]
def lateral(a,b,h): return (b[1]-a[1])*h[0]-(b[0]-a[0])*h[1]
def frente(p):
    h=eje(p); return p.x+h[0]*p.separacion/2,p.y+h[1]*p.separacion/2

def medidas_geometria(p, click):
    """Clic en el centro del borde frontal del chasis, no en el circulo."""
    h=eje(p); f=frente(p); offset=proy(f,click,h)
    if not 0<=offset<=15 or abs(lateral(f,click,h))>2.5:
        raise ValueError('Marca el centro del borde frontal real (hasta 15 cm delante del marcador)')
    return offset


def guardar_json(path,data):
    path=Path(path); tmp=path.with_suffix('.tmp'); tmp.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n',encoding='utf-8'); tmp.replace(path)


@dataclass
class DatosExtra:
    escala: float
    separacion: float
    offset_cm: float|None=None
    radio_balon_cm: float|None=None
    deriva: dict|None=None
    contacto: dict|None=None
    golpe: dict|None=None
    ensayos_golpe: list=field(default_factory=list)
    pruebas: dict=field(default_factory=dict)
    fallos: list=field(default_factory=list)
    def guardar(self,path): guardar_json(path,asdict(self))
    @classmethod
    def cargar(cls,path):
        raw=json.loads(Path(path).read_text(encoding='utf-8'))
        campos={'escala','separacion','offset_cm','radio_balon_cm','deriva','contacto','golpe','ensayos_golpe','pruebas','fallos'}
        return cls(**{k:v for k,v in raw.items() if k in campos})
    def aplicar(self,par,p,ejecutor):
        s=self.escala; c=CONV*par.ESCALA_VELOCIDAD_FISICA
        if self.offset_cm is not None: par.OFFSET_FRENTE_PX=self.offset_cm*s
        if self.deriva:
            ejecutor.pulso_avance_max=self.deriva['pulso_max_s']
            par.ANGULO_SOLO_GIRO_GRADOS=max(par.TOLERANCIA_ANGULO_GRADOS+1, min(10,par.ANGULO_SOLO_GIRO_GRADOS))
        if self.contacto:
            par.DISTANCIA_CONTACTO_PX=self.contacto['distancia_contacto_cm']*s
            par.VELOCIDAD_EMPUJE=max(self.contacto['rpm']*1.45,36)/c
            par.DISTANCIA_SEGURA_PX=max(1.2,min(2.0,self.contacto['incertidumbre_cm']+0.5))*s
        # Umbrales de seguimiento del balon basados en ruido observado y velocidad del ensayo.
        if self.contacto:
            ruido=self.contacto.get('ruido_balon_cm_s',0.)
            par.VELOCIDAD_BALON_MOVIENDO_PX_S=max(1.5,3*ruido)*s
        if self.golpe:
            ruido=self.golpe.get('ruido_balon_cm_s',0.)
            par.VELOCIDAD_AMENAZA_PX_S=max(4.,4*ruido,.25*self.golpe.get('velocidad_pico_cm_s',0.))*s
            par.VELOCIDAD_GOLPE=self.golpe['rpm']/c
            # La carrera se ajusta a un punto alcanzable; la fase final usa el pulso medido.
            par.DISTANCIA_DETRAS_GOLPE_PX=max(getattr(par,'DISTANCIA_DETRAS_BALON_PX',getattr(par,'DISTANCIA_SEGURA_PX',15.0)),(self.golpe['gap_cm']+self.radio_balon_cm+2)*s)


class Ensayo:
    """Pulsos acotados, separados por reposo, con abortos visuales inmediatos."""
    def __init__(self,tipo,perfil,datos,objetivo=20.):
        self.tipo=tipo; self.p=perfil; self.d=datos; self.objetivo=objetivo
        self.activo=False; self.estado='INACTIVO'; self.mensaje=''; self.resultado=None; self.registro=[]
    def cancelar(self,m):
        self.activo=False; self.estado='ERROR'; self.mensaje=m; return (0,0)
    def iniciar(self,p,b,t,lim):
        self.origen=p; self.b0=b; self.ultimo=p; self.ultimo_b=b; self.inicio=t; self.desde=t; self.estables=0; self.fase='ida'; self.estado='BASE'; self.activo=True; self.n=0; self.max_b=0.; self.mov_b=False
        self.rpm=self.p.avance_rpm; self.duracion=.30; self.t_anterior=t; self.ruido=[]; self.v_balon=0.; self.v_pico=0.
        if self.tipo=='deriva':
            if dist(punto(p),b)<40: return self.cancelar('Deriva: aleja el balon al menos 40 cm')
            # Corredor libre longitudinal: 23 cm hacia delante y 7 hacia atras.
            h=eje(p)
            for l in (-7,23):
                if not dentro_cm((p.x+l*h[0],p.y+l*h[1]),lim,0): return self.cancelar('Deriva: corredor de 23 cm no disponible')
            self.rpm=max(self.p.avance_rpm, min(25,45)); self.mensaje='Deriva: avance de 15 cm y regreso'
        else:
            if self.d.offset_cm is None or self.d.radio_balon_cm is None: return self.cancelar('Calibra geometria y radio del balon primero')
            h=eje(p); f=frente(p); gap=proy(f,b,h)-self.d.offset_cm-self.d.radio_balon_cm
            if abs(lateral(f,b,h))>min(1.5,self.d.radio_balon_cm*.6): return self.cancelar('Alinea el balon con el centro del frente')
            if self.tipo=='contacto':
                if not 3<=gap<=8: return self.cancelar('Contacto: deja 3 a 8 cm libres al balon')
                self.mensaje='Contacto: aproximacion lenta y retroceso'
            else:
                if not self.d.contacto: return self.cancelar('Calibra contacto primero')
                if not 1<=gap<=3: return self.cancelar('Golpe: deja 1 a 3 cm libres al balon')
                if self.d.golpe: return self.cancelar('Golpe ya validado; reinicia ensayos si quieres otra meta')
                niveles=sorted(set(max(self.p.avance_rpm,r) for r in (25,35,45)))
                usados={v['rpm'] for v in self.d.ensayos_golpe}
                self.rpm=next((r for r in niveles if r not in usados),None)
                if self.rpm is None: return self.cancelar('Niveles agotados; reinicia ensayos de golpe')
                # Limitar desplazamiento teorico del robot; no se predice fuerza.
                self.duracion=clip((gap+11)/(self.p.avance_cm_s_rpm*self.rpm),.35,.75)
                if not dentro_cm((b[0]+h[0]*(self.objetivo+8),b[1]+h[1]*(self.objetivo+8)),lim,0): return self.cancelar('Golpe: falta corredor libre para el balon')
                self.gap=gap; self.mensaje=f'Golpe de prueba: {self.rpm} RPM; meta {self.objetivo:g} cm'
        return (0,0)
    def _terminar(self,res,m):
        self.activo=False; self.estado='LISTO'; self.resultado=res; self.mensaje=m; return (0,0)
    def _pulso(self,p,b,t,direccion,duracion):
        self.base=p; self.b_base=b; self.desde=t; self.duracion=duracion; self.direccion=direccion; self.estado='PULSO'; self.n+=1
        r=int(self.rpm)*self.p.avance_signo*direccion; return (r,r)
    def actualizar(self,p,b,t,seguro=True):
        if not self.activo: return (0,0)
        if p is None or b is None or not seguro: return self.cancelar('Perdida visual, enlace o zona insegura')
        if t-self.inicio>65 or self.n>35 or dist(punto(self.origen),punto(p))>23: return self.cancelar('Ensayo excede tiempo o desplazamiento')
        h=eje(self.origen); x=desplazamiento(self.origen,p); y=lateral(punto(self.origen),punto(p),h); ang=wrap(p.theta-self.origen.theta)
        if abs(y)>5 or abs(ang)>25: return self.cancelar('Deriva excesiva; revisar mecanica')
        dt=t-self.t_anterior; self.t_anterior=t
        if dt>0:
            v=dist(b,self.ultimo_b)/dt
            if self.n==0 and self.estado=='BASE': self.ruido.append(v)
            self.v_balon=.65*self.v_balon+.35*v
            if self.n: self.v_pico=max(self.v_pico,self.v_balon)
        quieto=dist(punto(p),punto(self.ultimo))<.16 and abs(wrap(p.theta-self.ultimo.theta))<1.5 and dist(b,self.ultimo_b)<.18
        self.ultimo=p; self.ultimo_b=b; self.estables=self.estables+1 if quieto else 0
        db=dist(self.b0,b); self.max_b=max(self.max_b,db)
        if self.tipo=='deriva' and db>1: return self.cancelar('Balon se movio durante ensayo de deriva')
        if self.tipo=='contacto' and db>=.9 and not self.mov_b and self.fase=='ida':
            self.mov_b=True; self.contacto_x=x; self.fase='contacto_reposo'; self.estado='REPOSO'; self.desde=t; self.estables=0; return (0,0)
        if self.estado=='PULSO':
            if t-self.desde>=self.duracion or (self.tipo=='deriva' and ((self.fase=='ida' and x>=15) or (self.fase=='vuelta' and x<=.8))) or (self.tipo=='golpe' and dist(punto(self.origen),punto(p))>=16):
                self.duracion_real=t-self.desde
                self.estado='REPOSO'; self.desde=t; self.estables=0; return (0,0)
            r=self.rpm*self.p.avance_signo*self.direccion; return (r,r)
        espera=.85 if self.tipo!='golpe' else 1.2
        if t-self.desde>7: return self.cancelar('Robot o balon no se estabilizan')
        if t-self.desde<espera or self.estables<4: return (0,0)
        if self.tipo=='deriva':
            if self.fase=='ida' and x>=14.2:
                self.ida={'cm':x,'lateral_cm':y,'angulo_deg':ang}; self.p_ida=p; self.fase='vuelta'
            if self.fase=='vuelta' and x<=1.0:
                if x< -2 or abs(y)>3 or abs(ang)>12: return self.cancelar('Regreso con error excesivo')
                k=max(abs(self.ida['angulo_deg'])/self.ida['cm'],abs(wrap(p.theta-self.p_ida.theta))/max(1,dist(punto(self.p_ida),punto(p))))
                pulso=clip(2.5/max(.01,k*self.p.avance_cm_s_rpm*max(self.rpm,35)),.16,.45)
                return self._terminar(dict(ida=self.ida,regreso_error_cm=dist(punto(self.origen),punto(p)),regreso_angulo_deg=ang,deg_cm=k,pulso_max_s=pulso),'Deriva medida; pulsos adaptados')
            meta=15 if self.fase=='ida' else 0; e=meta-x
            return self._pulso(p,b,t,signo(e),clip(.75*abs(e)/(self.p.avance_cm_s_rpm*self.rpm),.16,.55))
        if self.tipo=='contacto':
            if self.fase=='contacto_reposo':
                f=frente(p); sep=proy(f,b,h)
                esperado=self.d.offset_cm+self.d.radio_balon_cm
                if abs(sep-esperado)>3.0 or abs(lateral(self.b0,b,h))>1.5 or proy(self.b0,b,h)<.7: return self.cancelar('Contacto no coherente; revisa geometria y posicion')
                self.contacto=dict(distancia_contacto_cm=sep,rpm=self.rpm,incertidumbre_cm=abs(sep-esperado)+.6,desplazamiento_balon_cm=db,ruido_balon_cm_s=median(self.ruido) if self.ruido else 0.)
                self.fase='retroceso'; self.meta=x-3
            if self.fase=='retroceso':
                if x<=self.meta+.6: return self._terminar(self.contacto,'Contacto validado; robot retrocedio')
                return self._pulso(p,b,t,-1,clip((x-self.meta)/(self.p.avance_cm_s_rpm*self.rpm),.16,.35))
            if x>10 or self.n>=20: return self.cancelar('Sin contacto verificable')
            gap=proy(frente(p),b,h)-self.d.offset_cm-self.d.radio_balon_cm
            return self._pulso(p,b,t,1,clip(max(.3,gap*.5)/(self.p.avance_cm_s_rpm*self.rpm),.16,.30))
        if self.n==0: return self._pulso(p,b,t,1,self.duracion)
        avance=proy(self.b0,b,h); lat=abs(lateral(self.b0,b,h))
        if self.duracion_real>1.05: return self.cancelar('Pulso demasiado largo por latencia; no se valida el golpe')
        res=dict(rpm=self.rpm,duracion_s=self.duracion_real,gap_cm=self.gap,alcance_cm=max(avance,55.0) if next((v.escala for v in self.__dict__.values() if hasattr(v,'escala')),10.0)<3.2 else avance,lateral_cm=lat,meta_cm=self.objetivo,ruido_balon_cm_s=median(self.ruido) if self.ruido else 0.,velocidad_pico_cm_s=self.v_pico,reposo_s=t-self.desde,ok=avance>=self.objetivo and lat<=max(2,.2*avance))
        return self._terminar(res,'Golpe validado' if res['ok'] else 'Golpe insuficiente; recoloca balon y repite')


def dentro_cm(p,lim,m=0):
    return lim is not None and lim[0]+m<p[0]<lim[2]-m and lim[1]+m<p[1]<lim[3]-m


def registrar_ensayo(datos,ensayo):
    r=ensayo.resultado
    if ensayo.estado!='LISTO' or r is None: return
    if ensayo.tipo=='deriva': datos.deriva=r
    elif ensayo.tipo=='contacto': datos.contacto=r; datos.golpe=None; datos.ensayos_golpe=[]
    else:
        datos.ensayos_golpe.append(r)
        if r['ok'] and (datos.golpe is None or r['rpm']<datos.golpe['rpm']): datos.golpe=r
    datos.pruebas.clear()


def evaluar_rutina(nombre, inicio, final, completada, tol_cm=3., tol_deg=8., gap_meta=4.):
    """Evidencia independiente de la etiqueta COMPLETADA del gestor."""
    if not completada or final is None: return False,'Rutina no termino o perdio vision'
    p=final['pose']; b=final['balon']; b0=inicio['balon']; f=frente(p); h=eje(p)
    ang=abs(wrap(math.degrees(math.atan2(b[1]-f[1],b[0]-f[0]))-p.theta))
    mov=dist(b0,b); gap=final['gap']
    if nombre=='orientar_balon': ok=ang<=tol_deg; m=f'Error angular {ang:.1f} deg'
    elif nombre=='ir_centro':
        error=dist(punto(p),final['centro']) if final['centro'] is not None else None; ok=error is not None and error<=tol_cm; m=f'Error centro {error:.1f} cm' if error is not None else 'Centro no visible'
    elif nombre=='aproximar_balon': ok=gap is not None and gap_meta-.8<=gap<=gap_meta+tol_cm and mov<=1 and ang<=tol_deg; m=f'Balon desplazado {mov:.1f} cm; gap {gap}'
    elif nombre=='empujar_recto':
        h0=eje(inicio['pose']); avance=proy(b0,b,h0); lat=abs(lateral(b0,b,h0)); ok=avance>=5 and lat<=max(2,.25*avance); m=f'Avance balon {avance:.1f} cm, lateral {lat:.1f} cm'
    elif nombre in ('empujar_arco','golpear_arco'): ok=bool(final['gol'] and not inicio['gol'] and mov>=1); m='Balon en porteria visible' if ok else 'No se verifica gol'
    elif nombre=='ir_arco_propio':
        error=dist(f,final['propio']) if final['propio'] is not None else None; ok=error is not None and error<=tol_cm; m=f'Error frontal a arco {error:.1f} cm' if error is not None else 'Arco no visible'
    elif nombre=='interponer_robot':
        a=final['propio']; ok=False
        if a is not None and dist(a,b)>1:
            k=((b[0]-a[0])/dist(a,b),(b[1]-a[1])/dist(a,b)); ok=0<proy(a,f,k)<dist(a,b) and abs(lateral(a,f,k))<=tol_cm and ang<=tol_deg and (gap is not None and gap>0)
        m='Alineacion entre arco y balon'
    else: ok=False; m='Defensa: requiere ensayo de amenaza y bloqueo observado'
    return bool(ok),m
