"""Superposición de estado original sobre la interfaz de percepción."""
import cv2
from perception import ANCHO_PANEL, ANCHO_VENTANA


def pintar_estado(canvas, armado, modo, fase, estado, ruedas, mensaje, vision_valida=None):
    inicio = ANCHO_PANEL + 18
    cv2.rectangle(canvas, (inicio, 4), (ANCHO_VENTANA - 8, 85), (34, 34, 34), -1)
    cv2.putText(canvas, "[ESPACIO] ARMAR/PAUSAR  [S] GUARDAR HSV  [1-6] COLOR  [V] VISTA",
                (inicio + 6, 30), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (245, 245, 245), 1, cv2.LINE_AA)
    cv2.putText(canvas, "[K] ESCALA  [R] RESET HSV  [C] DESHACER  [Q/ESC] SALIR",
                (inicio + 6, 59), cv2.FONT_HERSHEY_SIMPLEX, 0.46, (220, 220, 225), 1, cv2.LINE_AA)
    cv2.rectangle(canvas, (inicio, 712), (ANCHO_VENTANA - 8, 774), (34, 34, 34), -1)
    pausa_visual = armado and not (estado is not None if vision_valida is None else vision_valida)
    situacion = "ARMADO/PAUSA" if pausa_visual else ("ACTIVO" if armado else "PARADO")
    if estado is None:
        pos = "Sin marcadores: orden 0,0"
    else:
        pos = f"Distancia libre: {estado[0]:.1f}px   |   Angulo: {estado[1]:+.1f} grados"
    cv2.putText(canvas, f"{modo}  |  {situacion}  |  {fase}  |  RPM: {ruedas[0]}, {ruedas[1]}",
                (inicio + 6, 733), cv2.FONT_HERSHEY_SIMPLEX, 0.45,
                (0, 185, 255) if pausa_visual else ((90, 220, 90) if armado else (150, 185, 255)),
                1, cv2.LINE_AA)
    cv2.putText(canvas, (mensaje or pos)[:110], (inicio + 6, 759),
                cv2.FONT_HERSHEY_SIMPLEX, 0.45, (230, 230, 230), 1, cv2.LINE_AA)
    return canvas



def pintar_campo(canvas, interfaz, cancha, escala, vision_valida):
    x,y,w,h=interfaz.area_imagen_real
    alto,ancho=cancha.frame.shape[:2]
    def pt(p): return (int(x+p[0]*w/ancho),int(y+p[1]*h/alto))
    if interfaz.vista==0 and cancha.campo is not None:
        q=cancha.campo.esquinas
        for a,b in zip(q,list(q[1:])+[q[0]]): cv2.line(canvas,pt(a),pt(b),(90,220,90),1)
        for p,t,col in [(cancha.centro_cancha,'CENTRO',(0,255,255)),(cancha.arco_propio,'PROPIO' if cancha.lado_propio in cancha.campo.arcos else 'PROPIO EST.',(255,180,100)),(cancha.arco_enemigo,'ENEMIGO' if cancha.lado_enemigo in cancha.campo.arcos else 'ENEMIGO EST.',(100,150,255))]:
            cv2.circle(canvas,pt(p),5,col,2)
            cv2.putText(canvas,t,(pt(p)[0]-25,pt(p)[1]-10),cv2.FONT_HERSHEY_SIMPLEX,.40,col,1,cv2.LINE_AA)
    txt = f"Escala: {escala.px_cm:.2f} px/cm | diametro: {escala.diametro:.1f}px" if escala.px_cm else "Escala: esperando marcadores estables"
    txt += " | Cancha OK" if cancha.campo is not None else " | Falta cancha"
    cv2.putText(canvas,txt,(ANCHO_PANEL+24,139),cv2.FONT_HERSHEY_SIMPLEX,.46,(100,220,100) if vision_valida else (0,190,255),1,cv2.LINE_AA)
