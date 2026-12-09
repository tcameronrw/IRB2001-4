"""Estimación de escala con los marcadores y geometría de cancha.
No modifica HSV guardado ni ganancias PID.
"""
from collections import deque
from dataclasses import dataclass, field
import cv2
import numpy as np
import parameters as par
from perception import Blob, crear_mascara

@dataclass
class Campo:
    esquinas: np.ndarray  # sup izq, sup der, inf der, inf izq
    H: np.ndarray
    inversa: np.ndarray
    arcos: dict = field(default_factory=dict)  # lado -> Blob detectado por HSV

    def proyectar(self, p):
        return tuple(map(float, cv2.perspectiveTransform(np.array([[p]], np.float32), self.inversa)[0,0]))

    def normalizar(self, p):
        return tuple(map(float, cv2.perspectiveTransform(np.array([[p]], np.float32), self.H)[0,0]))

    def arco(self, lado):
        if lado in self.arcos:
            return self.arcos[lado].centro
        return self.proyectar((0.045 if lado == 'azul' else 0.955, 0.5))

    def en_arco(self, p, lado):
        x,y = self.normalizar(p)
        return 0.0 <= x <= 1.0 and 0.32 <= y <= 0.68 and (x <= .085 if lado == 'azul' else x >= .915)

    def margen(self, p):
        return cv2.pointPolygonTest(self.esquinas.astype(np.float32), tuple(map(float,p)), True)


def mascara_borde(hsv, colores=None):
    config = next((c for c in (colores or []) if c.nombre == "BORDE"), None)
    if config is None:
        mask = cv2.inRange(hsv, *par.RANGO_VERDE_HSV)
    else:
        h0,h1 = config.rangos['H']; s0,s1 = config.rangos['S']; v0,v1 = config.rangos['V']
        if h0 <= h1:
            mask = cv2.inRange(hsv,(h0,s0,v0),(h1,s1,v1))
        else:
            mask = cv2.bitwise_or(cv2.inRange(hsv,(h0,s0,v0),(179,s1,v1)),
                                  cv2.inRange(hsv,(0,s0,v0),(h1,s1,v1)))
    # Cerrar discontinuidades sin erosionar las líneas delgadas.
    return cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5,5), np.uint8))


def detectar_campo(frame, colores=None):
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = mascara_borde(hsv, colores)
    contornos, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    for c in sorted(contornos, key=cv2.contourArea, reverse=True)[:3]:
        if cv2.contourArea(c) < frame.shape[0]*frame.shape[1]*.15:
            continue
        q = cv2.approxPolyDP(c, .02*cv2.arcLength(c,True), True).reshape(-1,2)
        if len(q)!=4 or not cv2.isContourConvex(q.astype(np.int32)):
            continue
        # La cámara esperada muestra los arcos a izquierda/derecha.
        izq, der = np.array(sorted(q, key=lambda p:p[0])).reshape(2,2,2)
        si,ii=sorted(izq,key=lambda p:p[1]); sd,id_=sorted(der,key=lambda p:p[1])
        src=np.float32([si,sd,id_,ii]); dst=np.float32([[0,0],[1,0],[1,1],[0,1]])
        if np.linalg.norm(sd-si) < np.linalg.norm(ii-si):
            continue
        return Campo(src, cv2.getPerspectiveTransform(src,dst),cv2.getPerspectiveTransform(dst,src))
    return None


def detectar_arco(mascara, campo, lado):
    # Restringir a la región esperada: un marcador del robot no es un arco.
    if campo is None:
        return None
    x0,x1 = (0.,.14) if lado == 'azul' else (.86,1.)
    poligono = np.int32([campo.proyectar(p) for p in ((x0,.22),(x1,.22),(x1,.78),(x0,.78))])
    roi = np.zeros_like(mascara)
    cv2.fillConvexPoly(roi, poligono, 255)
    n,_,st,cent = cv2.connectedComponentsWithStats(cv2.bitwise_and(mascara,roi), connectivity=8)
    area_campo = cv2.contourArea(campo.esquinas.astype(np.float32))
    candidatos = []
    for i in range(1,n):
        x,y,w,h,a = map(int,st[i])
        if a < .006*area_campo or a > .07*area_campo or a/(w*h) < .45 or h < 1.2*w:
            continue
        cx,cy = map(float,cent[i]); nx,ny = campo.normalizar((cx,cy))
        if not .30 <= ny <= .70 or not (nx <= .10 if lado == 'azul' else nx >= .90):
            continue
        candidatos.append(Blob((x,y,w,h),(cx,cy),a))
    return max(candidatos,key=lambda b:b.area,default=None)


def detectar_objetos(frame, colores, campo, diametro=None, lado_propio=None):
    """Máscaras originales; selecciona blobs compactos en cancha, no la portería."""
    hsv=cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mascaras=[]; blobs=[]
    lado_propio = par.LADO_ARCO_PROPIO if lado_propio is None else lado_propio
    if campo is not None:
        campo.arcos.clear()
    for color in colores:
        if color.nombre == 'BORDE':
            m = mascara_borde(hsv, colores); mascaras.append(m)
            if campo is None:
                blobs.append(None)
            else:
                x,y,w,h = cv2.boundingRect(campo.esquinas.astype(np.float32))
                blobs.append(Blob((x,y,w,h),campo.proyectar((.5,.5)),cv2.countNonZero(m)))
            continue
        m=crear_mascara(hsv,color.rangos); mascaras.append(m)
        if color.nombre in ('ARCO_PROPIO','ARCO_ENEMIGO'):
            lado = lado_propio if color.nombre == 'ARCO_PROPIO' else ('rojo' if lado_propio == 'azul' else 'azul')
            b = detectar_arco(m,campo,lado)
            blobs.append(b)
            if b is not None:
                campo.arcos[lado] = b
            continue
        n,_,st,cent=cv2.connectedComponentsWithStats(m,connectivity=8)
        candidatos=[]
        # Umbral adaptativo a la escala; antes de calibrar, bootstrap permisivo.
        minimo=max(12, int(par.AREA_MINIMA_PX*(diametro/par.DIAMETRO_REFERENCIA_PX)**2)) if diametro else 12
        for i in range(1,n):
            x,y,w,h,a=map(int,st[i]); p=tuple(map(float,cent[i]))
            if a<minimo or min(w,h)<4 or not .65<=w/h<=1.55 or a/(w*h)<.48:
                continue
            if campo is not None and campo.margen(p)<0:
                continue
            if campo is None and (x==0 or y==0 or x+w>=frame.shape[1] or y+h>=frame.shape[0]):
                continue
            d=(w*h)**.5
            if diametro and color.nombre!='BALON' and not .60*diametro<=d<=1.55*diametro:
                continue
            candidatos.append(Blob((x,y,w,h),p,a))
        blobs.append(max(candidatos,key=lambda b:b.area,default=None))
    # Los dos marcadores deben presentar tamaños semejantes y estar próximos.
    if len(blobs)>=2 and all(blobs[:2]):
        f,r=blobs[:2]; d1=diametro_blob(f);d2=diametro_blob(r)
        sep=np.linalg.norm(np.subtract(f.centro,r.centro)); d=(d1+d2)/2
        if not .70<=d1/d2<=1.43 or not .65<=sep/d<=3.5:
            blobs[0]=blobs[1]=None
    return mascaras,blobs


def diametro_blob(b):
    return float((b.recuadro[2]*b.recuadro[3])**.5)


class EscalaAutomatica:
    def __init__(self):
        self.muestras=deque(maxlen=par.FRAMES_CALIBRACION)
        self.diametro=None

    def reiniciar(self):
        self.muestras.clear(); self.diametro=None

    def actualizar(self, f,r, armado=False):
        if armado:
            # No modificar las unidades del PID en movimiento.
            return self.px_cm
        if f is None or r is None:
            self.reiniciar(); return None
        d=(diametro_blob(f)+diametro_blob(r))/2
        if self.muestras and abs(d/np.median(self.muestras)-1)>.20:
            self.muestras.clear(); self.diametro=None
        self.muestras.append(d)
        if len(self.muestras)==self.muestras.maxlen:
            med=float(np.median(self.muestras))
            if np.max(np.abs(np.array(self.muestras)/med-1))<.15:
                self.diametro=med
            else:
                self.diametro=None
        if len(self.muestras)<self.muestras.maxlen:
            self.diametro=None
        return self.px_cm

    @property
    def px_cm(self):
        return None if self.diametro is None else self.diametro/par.DIAMETRO_MARCADOR_CM

    def compatible(self,f,r):
        return self.diametro is not None and f is not None and r is not None and abs((diametro_blob(f)+diametro_blob(r))/(2*self.diametro)-1)<.30
