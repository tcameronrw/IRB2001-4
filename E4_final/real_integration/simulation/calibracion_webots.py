"""Adaptador geométrico de Webots: borde interrumpido por las paredes del arco."""
import cv2
import numpy as np
from calibracion_espacial import Campo, detectar_campo, mascara_borde


def campo_webots(frame, colores):
    campo = detectar_campo(frame, colores)
    if campo is not None:
        return campo
    h,w = frame.shape[:2]
    mask = mascara_borde(cv2.cvtColor(frame,cv2.COLOR_BGR2HSV),colores)
    pts = cv2.findNonZero(mask)
    if pts is None or len(pts)<100:
        return None
    hull = cv2.convexHull(pts)
    q = cv2.approxPolyDP(hull,.015*cv2.arcLength(hull,True),True).reshape(-1,2)
    if len(q)!=4 or cv2.contourArea(hull)<.40*h*w:
        return None
    izq,der=sorted(q,key=lambda x:x[0])[:2],sorted(q,key=lambda x:x[0])[2:]
    si,ii=sorted(izq,key=lambda x:x[1]); sd,id_=sorted(der,key=lambda x:x[1])
    src=np.float32([si,sd,id_,ii]); dst=np.float32([[0,0],[1,0],[1,1],[0,1]])
    # Rechazar detecciones parciales: los cuatro vértices deben abarcar la cámara.
    if min(sd[0]-si[0],id_[0]-ii[0])<.6*w or min(ii[1]-si[1],id_[1]-sd[1])<.5*h:
        return None
    return Campo(src,cv2.getPerspectiveTransform(src,dst),cv2.getPerspectiveTransform(dst,src))
