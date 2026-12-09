"""Lectura de frames y traducción de comandos sin usar la API Webots."""
import struct, math
import numpy as np


def leer_frame(ruta, ahora, max_edad=.15):
    try:
        data=ruta.read_bytes()
        t,w,h=struct.unpack_from('<dII',data)
        if not (math.isfinite(t) and -.001<=ahora-t<=max_edad and 0<w<=4096 and 0<h<=4096):
            return None,None
        if len(data)!=16+w*h*4: return None,None
        return t,np.frombuffer(data,dtype=np.uint8,offset=16).reshape(h,w,4)[:,:,:3].copy()
    except (OSError,ValueError,struct.error):
        return None,None


def ruedas_webots(u,v,lim_izq,lim_der,pid_original=False):
    # En el PID físico u negativo corresponde a avance; en Webots E3 era positivo.
    if pid_original: u=-u
    if not all(math.isfinite(x) for x in (u,v,lim_izq,lim_der)) or min(lim_izq,lim_der)<=0:
        return 0.,0.
    return float(np.clip(u+v,-lim_izq,lim_izq)),float(np.clip(u-v,-lim_der,lim_der))
