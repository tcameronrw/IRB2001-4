"""Identifica la respuesta del robot con pulsos de RPM y realimentacion visual."""
import math
import json
from pathlib import Path
from dataclasses import dataclass, asdict
from statistics import median

CONV = 60 / (2 * math.pi)


def wrap(a):
    return (a + 180) % 360 - 180


def clip(a, lo, hi):
    return max(lo, min(hi, a))


def signo(x):
    return 1 if x >= 0 else -1


@dataclass
class Pose:
    x: float
    y: float
    theta: float
    separacion: float

    @classmethod
    def desde(cls, f, r, escala):
        dx, dy = f[0] - r[0], f[1] - r[1]
        return cls((f[0]+r[0])/2/escala, (f[1]+r[1])/2/escala,
                   math.degrees(math.atan2(dy, dx)), math.hypot(dx,dy)/escala)


def desplazamiento(p, q):
    a = math.radians(p.theta)
    return (q.x-p.x)*math.cos(a)+(q.y-p.y)*math.sin(a)


@dataclass
class Perfil:
    giro_signo: int
    avance_signo: int
    giro_rpm: int
    avance_rpm: int
    giro_deg_s_rpm: float
    avance_cm_s_rpm: float
    giro_residual: float
    avance_residual: float
    escala: float
    separacion: float
    giro_pulso_min: float = .16
    avance_pulso_min: float = .16
    validado: bool = False
    giro_rpm_max: int = 55
    avance_rpm_max: int = 50

    def guardar(self, ruta):
        if not self.validado:
            raise ValueError('No guardar perfil sin validacion')
        ruta = Path(ruta)
        temporal = ruta.with_suffix('.tmp')
        temporal.write_text(json.dumps(asdict(self), indent=2, allow_nan=False)+'\n', encoding='utf-8')
        temporal.replace(ruta)

    @classmethod
    def cargar(cls, ruta):
        raw = json.loads(Path(ruta).read_text(encoding='utf-8'))
        campos = {'giro_signo','avance_signo','giro_rpm','avance_rpm','giro_deg_s_rpm','avance_cm_s_rpm','giro_residual','avance_residual','escala','separacion','giro_pulso_min','avance_pulso_min','validado','giro_rpm_max','avance_rpm_max'}
        p = cls(**{k:v for k,v in raw.items() if k in campos})
        if (not p.validado or p.giro_signo not in (-1,1) or p.avance_signo not in (-1,1)
                or not 10 <= p.giro_rpm <= 45 or not 10 <= p.avance_rpm <= 45
                or any(not math.isfinite(x) or x <= 0 for x in
                       (p.giro_deg_s_rpm,p.avance_cm_s_rpm,p.escala,p.separacion,
                        p.giro_pulso_min,p.avance_pulso_min))
                or any(not math.isfinite(x) or x < 0 for x in (p.giro_residual,p.avance_residual))):
            raise ValueError('Perfil invalido')
        return p


class Calibrador:
    """No bloquea el lazo de camara: cada tick devuelve una orden pura en RPM."""
    NIVELES = (15, 25, 35, 45)
    PULSO = .40
    REPOSO = .75
    MAX_TIEMPO = 90

    def __init__(self, escala):
        self.escala = escala
        self.estado = 'INACTIVO'
        self.mensaje = ''
        self.perfil = None
        self.muestras = []

    @property
    def activo(self):
        return self.estado in ('BASE','PULSO','REPOSO')

    def iniciar(self, pose, ahora):
        self.__init__(self.escala)
        self.inicio = ahora
        self.origen = pose
        self.ultimo = pose
        self.eje = 'giro'
        self.nivel = 0
        self.direccion = 1
        self.modo = 'identificar'
        self.etapa_id = 'baja'
        self.nivel_alto = 0
        self.medidas = {'giro': [], 'avance': []}
        self.medidas_alta = {'giro': [], 'avance': []}
        self.estado = 'BASE'
        self.desde = ahora
        self.estables = 0
        self.base = pose
        self.mensaje = 'Identificacion: giro, prueba positiva'

    def cancelar(self, motivo):
        self.estado = 'ERROR'
        self.mensaje = motivo
        return (0,0)

    def _orden(self):
        r = self.rpm * self.direccion
        return (r,-r) if self.eje == 'giro' else (r,r)

    def _medir(self, p, q):
        return wrap(q.theta-p.theta) if self.eje == 'giro' else desplazamiento(p,q)

    def _estable(self, p):
        return (math.hypot(p.x-self.ultimo.x,p.y-self.ultimo.y)<.35
                and abs(wrap(p.theta-self.ultimo.theta))<1.8)

    def _preparar(self, ahora):
        self.estado='BASE'; self.desde=ahora; self.estables=0

    def _siguiente_identificacion(self, ahora):
        lista = self.medidas[self.eje] if self.etapa_id == 'baja' else self.medidas_alta[self.eje]
        if self.direccion == 1:
            self.direccion = -1
        else:
            a, b = lista[-2:]
            umbral = 3.0 if self.eje == 'giro' else .55
            valido = (abs(a['delta']) >= umbral and abs(b['delta']) >= umbral
                      and a['delta'] * b['delta'] < 0
                      and max(abs(a['delta']), abs(b['delta'])) / min(abs(a['delta']), abs(b['delta'])) < 3.0)
            if self.etapa_id == 'baja':
                if valido:
                    self.medidas[self.eje] = [a, b]
                    self.etapa_id = 'alta'
                    self.nivel_alto = 0
                    self.direccion = 1
                else:
                    self.nivel += 1; self.direccion = 1
                    if self.nivel >= len(self.NIVELES):
                        return self.cancelar('Sin respuesta consistente en ' + self.eje)
            else:
                if valido:
                    self.medidas_alta[self.eje] = [a, b]
                else:
                    self.medidas_alta[self.eje] = []
                    if self.nivel_alto == 0:
                        self.nivel_alto = 1
                        self.direccion = 1
                        self._preparar(ahora)
                        return (0, 0)
                self.etapa_id = 'baja'
                if self.eje == 'giro':
                    self.eje = 'avance'; self.nivel = 0; self.direccion = 1
                else:
                    self._crear_perfil()
                    self.modo = 'validar'; self.eje = 'giro'; self.validacion = 0
                    self.intentos = 0; self.referencia = self.ultimo
        self._preparar(ahora)
        return (0, 0)

    def _crear_perfil(self):
        g, a = self.medidas['giro'], self.medidas['avance']
        ga = self.medidas_alta.get('giro') or []
        aa = self.medidas_alta.get('avance') or []
        def tasa(m): return median(abs(x['delta'])/(x['rpm']*x['duracion']) for x in m)
        def residual(m): return max(abs(x['residual']) for x in m + (ga if m is g else aa))
        g_max = ga[0]['rpm'] if ga else max(g[0]['rpm'], 45)
        a_max = aa[0]['rpm'] if aa else max(a[0]['rpm'], 45)
        self.perfil = Perfil(
            signo(g[0]['delta']), signo(a[0]['delta']), g[0]['rpm'], a[0]['rpm'],
            tasa(g + ga), tasa(a + aa), residual(g), residual(a),
            self.escala, self.origen.separacion,
            giro_rpm_max=g_max, avance_rpm_max=a_max
        )

    def _error_validacion(self, pose):
        if self.validacion==0: return wrap(self.referencia.theta+25-pose.theta)
        if self.validacion==1: return wrap(self.referencia.theta-pose.theta)
        meta=5.0 if self.validacion==2 else 0.0
        return meta-desplazamiento(self.referencia,pose)

    def _plan_validacion(self, pose, ahora):
        p=self.perfil
        giro=self.validacion<2
        self.eje='giro' if giro else 'avance'
        e=self._error_validacion(pose)
        tol=3.0 if giro else .8
        if not giro:
            lateral=abs((pose.x-self.referencia.x)*math.sin(math.radians(self.referencia.theta))-
                        (pose.y-self.referencia.y)*math.cos(math.radians(self.referencia.theta)))
            if lateral>2 or abs(wrap(pose.theta-self.referencia.theta))>8:
                return self.cancelar('Avance deriva demasiado: revisar ruedas')
        if abs(e)<=tol:
            self.muestras.append(dict(etapa='validacion', prueba=self.validacion+1, error_final=e, unidad='grados' if giro else 'cm', intentos=self.intentos))
            self.validacion+=1; self.intentos=0
            if self.validacion==4:
                p.validado=True; self.estado='LISTO'; self.mensaje='Calibracion validada y lista para guardar'
                return (0,0)
            if self.validacion==2: self.referencia=pose
            self._preparar(ahora); return (0,0)
        self.intentos+=1
        if self.intentos>10: return self.cancelar('Validacion no converge')
        self.rpm=p.giro_rpm if giro else p.avance_rpm
        k=p.giro_deg_s_rpm if giro else p.avance_cm_s_rpm
        s=p.giro_signo if giro else p.avance_signo
        self.direccion=signo(e)*s
        # Pulso proporcional al error, se vuelve a medir al quedar quieto.
        self.duracion=clip(.75*abs(e)/(k*self.rpm),.16,.50)
        self.base=pose; self.estado='PULSO'; self.desde=ahora
        self.mensaje=f'Validacion {self.validacion+1}/4: error {e:+.1f}'
        return self._orden()

    def actualizar(self, pose, ahora, seguro=True):
        if not self.activo: return (0,0)
        if pose is None or not seguro: return self.cancelar('Perdida visual o margen de seguridad insuficiente')
        if ahora-self.inicio>self.MAX_TIEMPO: return self.cancelar('Tiempo de calibracion agotado')
        if abs(pose.separacion-self.origen.separacion)>.35*self.origen.separacion:
            return self.cancelar('Separacion de marcadores inconsistente')
        if math.hypot(pose.x-self.origen.x,pose.y-self.origen.y)>15:
            return self.cancelar('Robot sale de la zona de calibracion')
        estable=self._estable(pose)
        self.ultimo=pose
        if self.estado=='BASE':
            self.estables=self.estables+1 if estable else 0
            if ahora-self.desde>2.5: return self.cancelar('Robot no se estabiliza')
            if ahora-self.desde<.35 or self.estables<3: return (0,0)
            if self.modo=='validar': return self._plan_validacion(pose,ahora)
            if self.etapa_id == 'baja':
                self.rpm = self.NIVELES[self.nivel]
                self.duracion = self.PULSO
            else:
                niveles_altos = (60, 45) if self.eje == 'giro' else (55, 45)
                self.rpm = niveles_altos[min(self.nivel_alto, 1)]
                baja = self.medidas[self.eje]
                tasa_est = median(abs(x['delta'])/(x['rpm']*x['duracion']) for x in baja)
                objetivo_pulso = 22.0 if self.eje == 'giro' else 3.8
                self.duracion = clip(objetivo_pulso / max(0.05, tasa_est * self.rpm), .16, .30)
            self.base = pose; self.desde = ahora; self.estado = 'PULSO'
            etiqueta = 'alta' if self.etapa_id == 'alta' else 'min'
            self.mensaje = f'Identificacion {self.eje} ({etiqueta}): {self.direccion*self.rpm:+d} RPM'
            return self._orden()
        if self.estado=='PULSO':
            delta=self._medir(self.base,pose)
            limite=40 if self.eje=='giro' else 7
            if abs(delta)>limite: return self.cancelar('Respuesta demasiado grande durante un pulso')
            if ahora-self.desde<self.duracion: return self._orden()
            self.corte=pose; self.duracion_real=ahora-self.desde
            self.estado='REPOSO'; self.desde=ahora; self.estables=0
            return (0,0)
        self.estables=self.estables+1 if estable else 0
        if ahora-self.desde>3: return self.cancelar('No se detiene despues del pulso')
        if ahora-self.desde<self.REPOSO or self.estables<3: return (0,0)
        if self.modo=='identificar':
            m=dict(etapa='identificacion_'+self.etapa_id,eje=self.eje,rpm=self.rpm,direccion=self.direccion,
                   delta=self._medir(self.base,pose),residual=self._medir(self.corte,pose),
                   duracion=self.duracion_real)
            destino = self.medidas[self.eje] if self.etapa_id == 'baja' else self.medidas_alta[self.eje]
            destino.append(m); self.muestras.append(m)
            return self._siguiente_identificacion(ahora)
        self._preparar(ahora); return (0,0)


class EjecutorSecuencial:
    """Movimiento fluido en crucero/giro continuo; micropulso solo cerca del objetivo."""
    def __init__(self, perfil):
        self.p=perfil; self.pulso_avance_max=.45; self.reset()

    def reset(self):
        self.modo=None; self.fin=0.; self.reposo=0.; self.orden=(0,0); self.pulsando=False

    def actualizar(self, u, v, ahora, escala_comando=1.0):
        if not all(map(math.isfinite,(u,v))): self.reset(); return (0,0)
        rpm_u=u*CONV*escala_comando; rpm_v=v*CONV*escala_comando
        max_g=getattr(self.p,'giro_rpm_max',55)
        max_a=getattr(self.p,'avance_rpm_max',50)
        # Las rutinas usan v negativo para error angular positivo.
        if abs(rpm_v)>= (1.0 if abs(rpm_u)<.5 else 2.0):
            modo='giro'; rpm=-rpm_v*self.p.giro_signo; minimo=self.p.giro_rpm; maximo=max_g
        elif abs(rpm_u)>=.5:
            modo='avance'; rpm=rpm_u*self.p.avance_signo; minimo=self.p.avance_rpm; maximo=max_a
        else:
            self.reset(); self.reposo=ahora+.25; return (0,0)
        # Pausa breve solo al cambiar de eje (giro <-> avance) o invertir sentido.
        if self.modo is not None and (modo!=self.modo or (self.orden[0] and signo(rpm)!=signo(self.orden[0]))):
            self.reset(); self.reposo=ahora+.40; return (0,0)
        if ahora<self.reposo: return (0,0)

        r=signo(rpm)*int(round(clip(abs(rpm),minimo,max(minimo,maximo))))
        nueva_orden=(r,-r) if modo=='giro' else (r,r)

        # Movimiento fluido continuo tanto en giro amplio como en avance; micropulso solo en ajuste fino.
        if abs(rpm) > minimo * 1.15:
            self.modo=modo; self.pulsando=False; self.fin=0.; self.orden=nueva_orden
            return self.orden

        # En ajuste fino cercano al objetivo, usar micropulsos cortos para no pasarse.
        if self.pulsando and self.orden!=(0,0):
            if ahora<self.fin: return self.orden
            self.orden=(0,0); self.pulsando=False; self.reposo=ahora+(.24 if modo=='giro' else .18); return (0,0)
        self.modo=modo; self.pulsando=True
        if modo == 'giro':
            # Micropulso corto de giro (~3-5 deg) para que nunca cruce la banda muerta al otro lado.
            self.fin=ahora+clip(.085*abs(rpm)/minimo,.075,.11)
        else:
            self.fin=ahora+clip(.16*abs(rpm)/minimo,.11,self.pulso_avance_max)
        self.orden=nueva_orden
        return self.orden


def aplicar_perfil(par,p,escala):
    """Ganancias P calibradas incluyendo velocidades altas y convencion de avance positiva."""
    c=CONV*par.ESCALA_VELOCIDAD_FISICA
    rpm_g_max=getattr(p,'giro_rpm_max',55)
    rpm_a_max=getattr(p,'avance_rpm_max',50)
    par.KP_GIRO=1/(c*p.giro_deg_s_rpm*0.95)
    par.KI_GIRO=par.KD_GIRO=0.0
    par.KP_RUMBO=par.KP_GIRO; par.KD_RUMBO=0.0
    par.KP_AVANCE=1/(c*p.avance_cm_s_rpm*1.05*escala)
    par.KI_AVANCE=par.KD_AVANCE=0.0
    par.MAX_GIRO=max(p.giro_rpm,rpm_g_max)/c
    par.MAX_RUMBO=par.MAX_GIRO
    par.MAX_AVANCE=max(p.avance_rpm,rpm_a_max)/c
    par.SIGNO_AVANCE=-1.0
    par.SIGNO_AVANCE_E4=1.0
    par.SIGNO_GIRO_E4=-1.0
    par.MAX_GIRO_E4=par.MAX_GIRO
    par.MIN_GIRO_E4=p.giro_rpm/c
    par.MAX_AVANCE_E4=par.MAX_AVANCE
    par.KP_ANGULO_E4=par.KP_GIRO
    par.KP_POSICION_E4=1/(c*p.avance_cm_s_rpm*1.05)
    par.TOLERANCIA_ANGULO_GRADOS=max(3.0,min(8.0,.5*p.giro_deg_s_rpm*p.giro_rpm*.16+p.giro_residual+1.0))
    par.TOL_ANGULO_E4=max(8.5,par.TOLERANCIA_ANGULO_GRADOS+3.0)
    par.ANGULO_SOLO_GIRO_GRADOS=max(10.0,2*par.TOLERANCIA_ANGULO_GRADOS)
    par.FRAMES_ALINEADO=3
    par.DISTANCIA_SEGURA_PX=1.5*escala
    par.TOLERANCIA_DISTANCIA_PX=max(.5,min(1.0,p.avance_residual+.25))*escala
    par.TOLERANCIA_PUNTO_PX=max(1.5,p.avance_residual+.8)*escala
    par.DISTANCIA_FRENADO_PX=max(8,p.avance_residual*3)*escala
    par.FRACCION_VELOCIDAD_MINIMA=.0
    for n, rpm in [('VELOCIDAD_NAVEGACION',min(rpm_a_max,45)),('VELOCIDAD_EMPUJE',min(rpm_a_max,max(int(round(p.avance_rpm*1.45)),36))),('VELOCIDAD_GOLPE',min(rpm_a_max,55)),('VELOCIDAD_RETROCESO',max(p.avance_rpm,25))]:
        setattr(par,n,rpm/c)


class ControladorCorregido:
    """Sustituye la instancia PID secuencial, conserva la interfaz de action.py."""
    ORIENTAR='ORIENTACION'; AVANZAR='ACERCAMIENTO'; DETENIDO='DETENIDO'
    def __init__(self, par): self.par=par; self.reset()
    def reset(self): self.fase=self.ORIENTAR; self.n=0
    def actualizar(self,state,dt=None):
        p=self.par
        if state is None or not all(map(math.isfinite,state)): self.reset(); return 0.,0.
        d,e=state
        if self.fase==self.DETENIDO: return 0.,0.
        if self.fase==self.AVANZAR and abs(e)>p.ANGULO_SOLO_GIRO_GRADOS:
            self.reset(); return 0.,0.
        if self.fase==self.ORIENTAR:
            if abs(e)<=p.TOLERANCIA_ANGULO_GRADOS:
                self.n+=1
                if self.n>=p.FRAMES_ALINEADO: self.fase=self.AVANZAR; self.n=0
                return 0.,0.
            self.n=0
            return 0.,clip(-p.KP_GIRO*e,-p.MAX_GIRO,p.MAX_GIRO)
        error=d-p.DISTANCIA_SEGURA_PX
        if error<=p.TOLERANCIA_DISTANCIA_PX:
            self.n+=1
            if self.n>=p.FRAMES_DETENIDO: self.fase=self.DETENIDO
            return 0.,0.
        self.n=0
        return clip(p.KP_AVANCE*error,0.,p.MAX_AVANCE),0.
