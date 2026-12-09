"""Deteccion de marcadores parciales y referencias independientes de cancha."""
import math
import cv2
import numpy as np
from perception import Blob


def mascara_hsv(hsv, r):
    h0,h1=r['H']; s0,s1=r['S']; v0,v1=r['V']
    if h0<=h1: return cv2.inRange(hsv,(h0,s0,v0),(h1,s1,v1))
    return cv2.bitwise_or(cv2.inRange(hsv,(h0,s0,v0),(179,s1,v1)),
                          cv2.inRange(hsv,(0,s0,v0),(h1,s1,v1)))


def componentes(m):
    n,_,stats,centros=cv2.connectedComponentsWithStats(m,connectivity=8)
    return [Blob(tuple(map(int,stats[i,:4])),tuple(map(float,centros[i])),int(stats[i,4]))
            for i in range(1,n)]


def distancia(a,b): return math.hypot(a[0]-b[0],a[1]-b[1])


class VisionAdaptativa:
    def __init__(self, diametro_px=None):
        self.diametro=diametro_px; self.diametro_balon=None; self.nominal=20.; self.prev={}; self.separacion=None; self.calidad={}

    def reiniciar(self): self.prev.clear(); self.separacion=None; self.calidad={}

    def _candidatos(self, m, nombre):
        d=(self.diametro_balon if nombre=='BALON' else None) or self.diametro or self.nominal
        area=math.pi*(d/2)**2
        # No se exige circularidad ni area completa. En arranque sin referencia,
        # se exige un componente algo mayor para reducir falsos positivos.
        minimo=(max(7,.04*area) if nombre in self.prev else max(12,.12*area)) if self.diametro else 12
        candidatos=[]
        for b in componentes(m):
            x,y,w,h=b.recuadro
            if b.area<minimo or b.area>area*(2.7 if self.diametro else 5.0) or min(w,h)<2: continue
            if max(w,h)>(2.0 if self.diametro else 3.0)*d: continue
            previo=self.prev.get(nombre)
            if previo is not None and distancia(b.centro,previo)>max(18,(d or 14)*3): continue
            costo=(distancia(b.centro,previo)/max(8,d or 14) if previo else 0.)
            costo+=.5*abs(math.log(max(b.area/area,.01)))
            candidatos.append((costo,b))
        return sorted(candidatos,key=lambda x:x[0])[:8]

    def procesar(self, frame, colores):
        hsv=cv2.cvtColor(frame,cv2.COLOR_BGR2HSV); mascaras=[]; candidatos={}; blobs={}
        self.nominal=max(10.,20.*frame.shape[1]/640)
        d=self.diametro
        for c in colores:
            nombre=c.nombre; m=mascara_hsv(hsv,c.rangos)
            # Cierre pequeno para reconectar color; no apertura que borre fragmentos.
            if nombre in ('DELANTE','ATRAS','BALON'):
                m=cv2.morphologyEx(m,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))
                candidatos[nombre]=self._candidatos(m,nombre)
            else:
                b=[b for b in componentes(m) if b.area>=max(12,(d or 14)**2*.3)]
                blobs[nombre]=max(b,key=lambda x:x.area,default=None)
            mascaras.append(m)
        pares=[]
        for cf,f in candidatos.get('DELANTE',[]):
            for cr,r in candidatos.get('ATRAS',[]):
                sep=distancia(f.centro,r.centro)
                if not max(4,(d or self.nominal)*.5)<sep<(d or self.nominal)*5: continue
                if self.separacion and not .65*self.separacion<=sep<=1.35*self.separacion: continue
                error=abs(sep-self.separacion)/self.separacion if self.separacion else 0
                pares.append((cf+cr+3*error,f,r,sep))
        self.calidad={}
        if pares:
            _,f,r,sep=min(pares,key=lambda x:x[0]); blobs.update(DELANTE=f,ATRAS=r)
            area=math.pi*(d/2)**2 if d else max(f.area,r.area)
            self.calidad={n: min(1,b.area/area) for n,b in [('DELANTE',f),('ATRAS',r)]}
            # Un fragmento observado puede sesgar el centroide. Si el otro marcador
            # es confiable, trasladar la referencia previa SOLO si el fragmento
            # actual cabe dentro del disco estimado. Nunca inventar un blob ausente.
            if d and self.separacion and all(n in self.prev for n in ('DELANTE','ATRAS')):
                for n,otro in [('DELANTE','ATRAS'),('ATRAS','DELANTE')]:
                    if self.calidad[n]<.45 and self.calidad[otro]>.65:
                        parcial,completo=blobs[n],blobs[otro]
                        pred=tuple(self.prev[n][i]+completo.centro[i]-self.prev[otro][i] for i in (0,1))
                        if distancia(pred,parcial.centro)<=d*.5:
                            # Mezcla conservadora: se conserva parte de la evidencia actual.
                            q=tuple(.8*pred[i]+.2*parcial.centro[i] for i in (0,1))
                            blobs[n]=Blob(parcial.recuadro,q,parcial.area)
            # Aprende la separacion solo con dos observaciones sustanciales.
            if min(self.calidad.values())>=.55:
                self.separacion=sep if self.separacion is None else .9*self.separacion+.1*sep
        else:
            blobs.update(DELANTE=None,ATRAS=None)
        balones=candidatos.get('BALON',[])
        # El color de una porteria no debe confundirse con un marcador por cercania.
        blobs['BALON']=balones[0][1] if balones else None
        for nombre in ('DELANTE','ATRAS','BALON'):
            b=blobs.get(nombre)
            if b is not None: self.prev[nombre]=b.centro
            # Una perdida obliga a volver a adquirir por color y geometria, no a mover con datos viejos.
            elif nombre=='BALON' or not pares: self.prev.pop(nombre,None)
        return mascaras,[blobs.get(c.nombre) for c in colores]

    def estimar_diametro(self, blobs, colores):
        valores=[]
        for c,b in zip(colores,blobs):
            if c.nombre not in ('DELANTE','ATRAS') or b is None: continue
            _,_,w,h=b.recuadro
            if min(w,h)/max(w,h)<.75 or b.area/(w*h)<.55: continue
            valores.append((w+h)/2)
        if len(valores)!=2 or max(valores)/min(valores)>1.25:
            raise ValueError('Necesitas ambos circulos completos para calibrar escala')
        self.diametro=float(np.median(valores)); self.reiniciar(); return self.diametro


def limites_visibles(m, shape):
    """Rectangulo visible de una cancha aproximadamente alineada con la imagen.
    Si falta un lateral, el borde de imagen es solo un limite visual de seguridad.
    """
    if m is None: return None
    h,w=shape[:2]; binario=m>0
    filas=np.flatnonzero(binario.sum(axis=1)>.42*w)
    if len(filas)<2 or filas[-1]-filas[0]<.25*h: return None
    y0,y1=int(filas[0]),int(filas[-1]); altura=y1-y0
    cols=np.flatnonzero(binario[y0:y1+1].sum(axis=0)>.70*altura)
    # descartar linea central: solo candidatos cercanos a extremos.
    izq=cols[cols<.20*w]; der=cols[cols>.80*w]
    if not len(izq) and not len(der): return None
    return (int(izq[0]) if len(izq) else 0,y0,int(der[-1]) if len(der) else w-1,y1)


def centro_por_circulo(m,lim):
    if m is None or lim is None: return None
    x0,y0,x1,y1=lim; h=y1-y0; w=x1-x0
    if min(h,w)<60: return None
    roi=m[y0:y1+1,x0:x1+1]
    rmin=max(7,int(.065*min(h,w))); rmax=max(rmin+2,int(.23*min(h,w)))
    # Submuestreo de la circunferencia para validar el apoyo de la mascara verde.
    cs=cv2.HoughCircles(cv2.GaussianBlur(roi,(5,5),1.2),cv2.HOUGH_GRADIENT,1.3,
                        minDist=max(20,min(h,w)//4),param1=90,param2=22,minRadius=rmin,maxRadius=rmax)
    if cs is None: return None
    dist=cv2.distanceTransform(255-roi,cv2.DIST_L2,3)
    ang=np.linspace(0,2*np.pi,120,endpoint=False); candidatos=[]
    for x,y,r in cs[0]:
        if not (r+4<x<w-r-4 and r+4<y<h-r-4): continue
        xx=np.clip(np.rint(x+r*np.cos(ang)).astype(int),0,w)
        yy=np.clip(np.rint(y+r*np.sin(ang)).astype(int),0,h)
        apoyo=float(np.mean(dist[yy,xx]<=max(2.5,.045*r)))
        if apoyo>=.60: candidatos.append((apoyo,(float(x+x0),float(y+y0))))
    return max(candidatos,key=lambda a:a[0])[1] if candidatos else None


def referencias(frame, mascaras, blobs, colores, limites_manual=None, centro_manual=None, buscar_centro=True):
    b={c.nombre:x for c,x in zip(colores,blobs)}
    m={c.nombre:x for c,x in zip(colores,mascaras)}
    lim=limites_manual or limites_visibles(m.get('BORDE'),frame.shape)
    h,w=frame.shape[:2]
    def arco(n):
        a=b.get(n)
        if a is None: return None
        x,y,ww,hh=a.recuadro
        if x<=1 or y<=1 or x+ww>=w-1 or y+hh>=h-1: return None
        if lim is None or not(lim[0]<=a.centro[0]<=lim[2] and lim[1]<=a.centro[1]<=lim[3]): return None
        return a.centro
    propio,enemigo=arco('PROPIO'),arco('ENEMIGO')
    centro=centro_manual or (centro_por_circulo(m.get('BORDE'),lim) if buscar_centro else None)
    # Solo usar punto medio cuando ambos arcos completos son visibles.
    if centro is None and propio is not None and enemigo is not None:
        centro=tuple((a+b)/2 for a,b in zip(propio,enemigo))
    if centro is not None and lim is not None and not(lim[0]<centro[0]<lim[2] and lim[1]<centro[1]<lim[3]): centro=None
    return lim,centro,propio,enemigo
