"""Entrada alternativa E4. Copiar junto a robot_fisico.py; no modifica las rutinas originales."""
import argparse
import json
import math
import time
from contextlib import nullcontext
from pathlib import Path

import cv2
import numpy as np
import parameters as par
import perception as vis
from calibracion import guardar_colores, cargar_colores
from camara import abrir_camara
from comunicacion import BluetoothE1
from cancha import construir_estado
import geometria as geo
from geometria import estado_robot
error_hacia_objetivo = getattr(geo, 'error_hacia_objetivo', None)
coordenadas_desde_blobs = getattr(geo, 'coordenadas_desde_blobs', None)
from autocalibracion import (Pose, Perfil, Calibrador, EjecutorSecuencial,
                             aplicar_perfil, ControladorCorregido)
from vision_adaptativa import VisionAdaptativa, referencias
from panel_rutinas import PanelDiagnostico
from calibracion_avanzada import (DatosExtra, Ensayo, registrar_ensayo, medidas_geometria, frente, eje, proy, lateral, dist, evaluar_rutina, dentro_cm)
from golpe_calibrado import instalar as instalar_golpe, IMPULSO

ROOT=Path(__file__).resolve().parent
VENTANA='IRB2001 - E4 Autocalibracion'
EXTRA=[('PROPIO',(255,110,30),{'H':[105,135],'S':[70,255],'V':[35,255]}),
       ('ENEMIGO',(180,40,240),{'H':[140,169],'S':[65,255],'V':[35,255]}),
       ('BORDE',(40,200,40),{'H':[35,90],'S':[35,255],'V':[30,255]})]


class Interfaz(vis.InterfazPercepcion):
    def _dibujar_pestanas(self,canvas):
        for i,c in enumerate(self.colores):
            x=18+(i%3)*((vis.ANCHO_PANEL-36)//3); y=72+(i//3)*43
            x1=x+(vis.ANCHO_PANEL-36)//3-5
            cv2.rectangle(canvas,(x,y),(x1,y+36),(69,69,73),-1)
            cv2.rectangle(canvas,(x,y),(x1,y+36),c.color_bgr if i==self.activo else (95,95,95),2 if i==self.activo else 1)
            cv2.putText(canvas,f'{i+1} {c.nombre}',(x+5,y+23),cv2.FONT_HERSHEY_SIMPLEX,.39,(245,245,245),1,cv2.LINE_AA)
            cv2.circle(canvas,(x1-8,y+8),4,c.color_bgr,-1)

    def mouse(self,event,x,y,flags,param):
        if event==cv2.EVENT_LBUTTONDOWN and 18<=x<vis.ANCHO_PANEL-18 and 72<=y<151:
            i=(y-72)//43*3+(x-18)//((vis.ANCHO_PANEL-36)//3)
            if 0<=i<len(self.colores):
                self.activo=i; self.arrastre=None; self.mensaje='Configurando '+self.colores[i].nombre
            return
        super().mouse(event,x,y,flags,param)

    def tecla(self,k):
        if ord('1')<=k<=ord('6'):
            self.activo=k-ord('1'); self.mensaje='Configurando '+self.colores[self.activo].nombre; return True
        return super().tecla(k)


def texto(img,t,x,y,color=(235,235,235),s=.44):
    cv2.putText(img,str(t),(x,y),cv2.FONT_HERSHEY_SIMPLEX,s,color,1,cv2.LINE_AA)


def dentro(p,lim,m):
    return lim is not None and lim[0]+m<p[0]<lim[2]-m and lim[1]+m<p[1]<lim[3]-m


def ejecutar(args, backend=None):
    reloj = backend.reloj if backend is not None else time.monotonic
    simulacion = backend is not None
    nombre_enlace = "WEBOTS" if simulacion else "Bluetooth"
    import action
    from rutinas.gestor import GestorRutinas
    from rutinas import movimientos
    from rutinas.tipos import EN_CURSO, COMPLETADA, PENDIENTE
    from rutinas import tipos

    ui=Interfaz(); iniciales={c[0]:c for c in par.RANGOS_INICIALES}
    for c in EXTRA: iniciales.setdefault(c[0],c)
    ui.colores=[vis.ColorConfig(*iniciales[n]) for n in ('DELANTE','ATRAS','BALON','PROPIO','ENEMIGO','BORDE')]
    # Permite cargar HSV de 3 o 6 canales sin eliminar los nuevos.
    if args.hsv.exists():
        datos=json.loads(args.hsv.read_text(encoding='utf-8'))
        cargar_colores(args.hsv,[c for c in ui.colores if c.nombre in datos])
    escala=None; perfil=None; ejecutor=None; calibrador=None
    limites_manual=None; centro_manual=None; centro_cache=None; modo_click=None; clicks=[]
    armado=False; mensaje='K: escala; B: limites si hace falta; A: calibrar movimiento'
    perdida=None; gestor=GestorRutinas(args.modo,args.rutinas)
    panel=PanelDiagnostico(vis.ANCHO_PANEL,args.modo,gestor.secuencia,movimientos.RUTINAS); panel.meta_golpe=args.alcance_golpe_cm
    solicitud_inicio=False; solicitud_diag=None; datos=None; ensayo=None; prueba=None; asentamiento=None
    pose=None; b={}; lim=None; ack=False; seguro=False; ruedas=(0,0)
    vision=VisionAdaptativa(); frame_shape=None; ultimo_centro=0.
    ruta_sesion=args.perfil.with_name('sesion_calibrada.json')
    def guardar_sesion():
        try:
            d_ses={
                'escala':float(escala) if escala is not None else None,
                'limites_manual':list(limites_manual) if limites_manual is not None else None,
                'centro_manual':list(centro_manual) if centro_manual is not None else None,
                'frame_shape':list(frame_shape) if frame_shape is not None else None,
                'modo':panel.modo,
                'secuencia':list(panel.secuencia),
                'meta_golpe':float(panel.meta_golpe),
            }
            tmp=ruta_sesion.with_suffix('.tmp')
            tmp.write_text(json.dumps(d_ses,indent=2)+'\n',encoding='utf-8')
            tmp.replace(ruta_sesion)
        except OSError:
            pass
    offset_original=float(par.OFFSET_FRENTE_PX)
    longitudes={n:float(getattr(par,n)) for n in ('RADIO_RODEO_PX','DISTANCIA_DETRAS_BALON_PX','DISTANCIA_MIRA_PX','DISTANCIA_DETRAS_GOLPE_PX','DISTANCIA_CONTACTO_PX','MARGEN_FIN_CANCHA_PX','DISTANCIA_DEFENSA_PX','DISTANCIA_SEGURA_BALON_PX','TOLERANCIA_DEFENSA_PX','VELOCIDAD_BALON_MOVIENDO_PX_S','VELOCIDAD_AMENAZA_PX_S') if hasattr(par,n)}
    if args.usar_perfil and args.perfil.exists():
        try:
            perfil=Perfil.cargar(args.perfil); mensaje='Perfil previo: calibra escala (K) y valida compatibilidad'
        except (ValueError,TypeError,OSError) as e: mensaje=f'Perfil ignorado: {e}'
    def configurar(p):
        nonlocal ejecutor
        aplicar_perfil(par,p,escala)
        # Conserva las distancias fisicas equivalentes a los valores previos.
        for n,v in longitudes.items(): setattr(par,n,v*escala/args.escala_referencia)
        if args.offset_cm is not None: par.OFFSET_FRENTE_PX=args.offset_cm*escala
        else: par.OFFSET_FRENTE_PX=offset_original*escala/args.escala_referencia
        action._controlador=ControladorCorregido(par)
        ejecutor=EjecutorSecuencial(p); gestor.reiniciar()
        if datos:
            datos.aplicar(par,p,ejecutor)
            vision.diametro_balon=2*datos.radio_balon_cm*escala if datos.radio_balon_cm is not None else None
        # Los PID de las rutinas se recrean con zona muerta angular, para que
        # sus condiciones de alineacion se puedan cumplir con la nueva ganancia.
        class Giro:
            def __call__(self,e,dt=None):
                if abs(e)<=par.TOLERANCIA_ANGULO_GRADOS: return 0.
                return max(-par.MAX_GIRO,min(par.MAX_GIRO,-par.KP_GIRO*e))
            def reset(self): pass
        def pid(memoria,clave):
            if clave not in memoria: memoria[clave]=Giro()
            return memoria[clave]
        if hasattr(movimientos,'_pid_giro'): movimientos._pid_giro=lambda m:pid(m,'pid_giro')
        if hasattr(movimientos,'_pid_rumbo'): movimientos._pid_rumbo=lambda m:pid(m,'pid_rumbo')
    if not getattr(args,'sin_cargar',False):
        if ruta_sesion.is_file():
            try:
                ses=json.loads(ruta_sesion.read_text(encoding='utf-8'))
                if ses.get('escala') and float(ses['escala'])>0: escala=float(ses['escala'])
                if isinstance(ses.get('limites_manual'),list) and len(ses['limites_manual'])==4:
                    limites_manual=tuple(int(v) for v in ses['limites_manual'])
                if isinstance(ses.get('centro_manual'),list) and len(ses['centro_manual'])==2:
                    centro_manual=tuple(int(v) for v in ses['centro_manual'])
                if isinstance(ses.get('frame_shape'),list) and len(ses['frame_shape'])==2:
                    frame_shape=tuple(int(v) for v in ses['frame_shape'])
                if args.rutinas is None and ses.get('modo') in ('manual','automatico'):
                    panel.modo=ses['modo']
                    seq_g=[n for n in ses.get('secuencia',[]) if n in movimientos.RUTINAS]
                    if seq_g: panel.secuencia=seq_g
                    gestor=GestorRutinas(panel.modo,tuple(panel.secuencia) if panel.modo=='manual' else None)
                if ses.get('meta_golpe') and 5<=float(ses['meta_golpe'])<=50:
                    panel.meta_golpe=float(ses['meta_golpe'])
            except (ValueError,TypeError,OSError): pass
        if args.perfil.is_file():
            try:
                p_cargado=Perfil.cargar(args.perfil)
                if escala is None: escala=p_cargado.escala
                if abs(escala/p_cargado.escala-1)<.25:
                    perfil=p_cargado
                    if args.extra.is_file():
                        try:
                            d_cargado=DatosExtra.cargar(args.extra)
                            if abs(d_cargado.separacion/perfil.separacion-1)<.25:
                                d_cargado.escala=escala; datos=d_cargado
                        except (ValueError,TypeError,OSError): pass
                    configurar(perfil)
                    mensaje='Calibracion completa cargada. ESPACIO inicia rutinas' if datos else 'Perfil cargado. Calibra Diagnostico o inicia'
            except (ValueError,TypeError,OSError): pass
    instalar_golpe(movimientos,par,tipos,lambda:datos)
    # Evita que el borde del frame se use como si fuera la cancha entera.
    if hasattr(movimientos,'_limites_cancha'):
        original=movimientos._limites_cancha
        movimientos._limites_cancha=lambda c: getattr(c,'limites_visibles',None) or original(c)
    cap=backend if simulacion else abrir_camara(args.camera)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH,args.width); cap.set(cv2.CAP_PROP_FRAME_HEIGHT,args.height)
    contexto=nullcontext(None) if args.dry_run else (backend if simulacion else BluetoothE1(args.port,intervalo=par.INTERVALO_ENVIO_BT_S))
    cv2.namedWindow(VENTANA,cv2.WINDOW_AUTOSIZE); factor=vis.escala_ventana_para_pantalla()
    enlace=None
    def parar(motivo, cancelar=True):
        nonlocal armado,mensaje,perdida,solicitud_inicio,solicitud_diag,prueba,asentamiento
        armado=False; perdida=None; solicitud_inicio=False; solicitud_diag=None; mensaje=motivo
        if enlace is not None: enlace.detener()
        gestor.reiniciar()
        if ejecutor: ejecutor.reset()
        if cancelar and calibrador and calibrador.activo: calibrador.cancelar(motivo)
        if cancelar and ensayo and ensayo.activo:
            ensayo.cancelar(motivo)
            if datos: datos.fallos.append({'tipo':ensayo.tipo,'motivo':motivo}); datos.guardar(args.extra)
        if cancelar and prueba:
            datos.pruebas[prueba['nombre']]={'ok':False,'detalle':motivo}; datos.guardar(args.extra); prueba=None; asentamiento=None
    def mouse(event,x,y,flags,param):
        nonlocal modo_click,limites_manual,centro_manual,centro_cache,mensaje,clicks,solicitud_inicio,solicitud_diag
        x=int(x/factor); y=int(y/factor)
        if event==cv2.EVENT_LBUTTONDOWN:
            accion=panel.accion(x,y)
            if accion is not None:
                tipo,valor=accion
                if tipo=='vista':
                    panel.vista=valor; ui.arrastre=None
                    if valor!='percepcion': ui.vista=0
                    modo_click=None; clicks=[]
                elif tipo=='ejecutar':
                    # La habilitacion se comprueba en el lazo, igual que ESPACIO.
                    if armado or prueba or (ensayo and ensayo.activo) or (calibrador and calibrador.activo): parar('Parada solicitada')
                    else: solicitud_inicio=True
                elif tipo=='diagnostico':
                    if valor in ('anterior','siguiente'):
                        panel.indice_prueba=(panel.indice_prueba+(-1 if valor=='anterior' else 1))%len(panel.filas)
                    elif valor=='parar': parar('Parada solicitada')
                    elif valor in ('menos_alcance','mas_alcance'):
                        if armado or prueba or (ensayo and ensayo.activo) or (calibrador and calibrador.activo): parar('Detenido; cambia la meta con otro clic')
                        elif datos and datos.ensayos_golpe: mensaje='Reinicia ensayos de golpe antes de cambiar la meta'
                        else: panel.meta_golpe=max(5,min(50,panel.meta_golpe+(-5 if valor=='menos_alcance' else 5))); guardar_sesion()
                    elif armado or prueba or (ensayo and ensayo.activo) or (calibrador and calibrador.activo): parar('Detenido; vuelve a seleccionar el ensayo')
                    else: solicitud_diag=valor
                elif tipo!='ignorar':
                    if panel.editar(accion):
                        guardar_sesion(); parar('Secuencia modificada: pulsa INICIAR')
                        modo_click=None; clicks=[]
                return
            if panel.vista!='percepcion' and not modo_click:
                return  # Los clics en la camara no cambian HSV desde Rutinas.
            parar('Movimiento detenido por edicion')
            if modo_click:
                ox,oy,w,h=ui.area_imagen_real
                if w and h and ox<=x<ox+w and oy<=y<oy+h:
                    alto,ancho=ui.imagen_actual.shape[:2]
                    p=(int((x-ox)*ancho/w),int((y-oy)*alto/h)); clicks.append(p)
                    if modo_click=='G':
                        try:
                            if not datos or not pose or not escala or min(vision.calidad.values(),default=0)<.70: raise ValueError('Ambos marcadores deben estar completos')
                            bal=b.get('BALON')
                            if bal is None: raise ValueError('Balon completo requerido')
                            _,_,bw,bh=bal.recuadro
                            if min(bw,bh)/max(bw,bh)<.8 or not .55<=bal.area/(bw*bh)<=.92: raise ValueError('Muestra el balon completo')
                            radio=(bw+bh)/(4*escala)
                            if not .5<=radio<=10: raise ValueError('Radio de balon fuera de rango')
                            offset=medidas_geometria(pose,(p[0]/escala,p[1]/escala))
                            datos.offset_cm=offset; datos.radio_balon_cm=radio; datos.contacto=datos.golpe=None; datos.ensayos_golpe=[]; datos.pruebas.clear()
                            configurar(perfil); datos.guardar(args.extra); mensaje=f'Geometria: offset {offset:.1f} cm; radio {radio:.1f} cm'
                        except ValueError as e: mensaje=str(e)
                        modo_click=None; panel.vista='diagnostico'
                    elif modo_click=='F': centro_manual=p; modo_click=None; guardar_sesion(); mensaje='Centro manual guardado'
                    elif len(clicks)==2:
                        a,segundo=clicks; lim=(min(a[0],segundo[0]),min(a[1],segundo[1]),max(a[0],segundo[0]),max(a[1],segundo[1]))
                        if lim[2]-lim[0]<40 or lim[3]-lim[1]<40: mensaje='Limites demasiado pequenos'
                        else: limites_manual=lim; guardar_sesion(); mensaje='Limites visibles guardados'
                        modo_click=None
                    else: mensaje='B: marca esquina opuesta de zona visible'
                return
            vision.reiniciar(); centro_cache=None
        if panel.vista=='percepcion': ui.mouse(event,x,y,flags,param)
    cv2.setMouseCallback(VENTANA,mouse)
    try:
        with contexto as enlace:
            if enlace and not enlace.verificar_enlace(): raise RuntimeError('Sin enlace '+nombre_enlace)
            anterior=reloj()
            while True:
                ok,frame=cap.read(); ahora=reloj(); dt=ahora-anterior; anterior=ahora
                if not ok or frame is None: parar('Perdida de camara o fin de simulacion'); break
                if simulacion and not backend.frame_valido:
                    if armado or prueba or (ensayo and ensayo.activo) or (calibrador and calibrador.activo): parar('Frame RAW invalido o desactualizado: movimiento cancelado')
                if frame_shape is not None and frame.shape[:2]!=frame_shape:
                    parar('Cambio de resolucion: recalibrar'); escala=None; ejecutor=None; datos=None; vision=VisionAdaptativa(); limites_manual=centro_manual=centro_cache=None
                frame_shape=frame.shape[:2]; ui.imagen_actual=frame
                mascaras,blobs=vision.procesar(frame,ui.colores)
                b={c.nombre:v for c,v in zip(ui.colores,blobs)}
                buscar_centro=not armado and not(calibrador and calibrador.activo) and not(ensayo and ensayo.activo) and ahora-ultimo_centro>1.0
                if buscar_centro: ultimo_centro=ahora
                lim,centro,propio,enemigo=referencias(frame,mascaras,blobs,ui.colores,limites_manual,centro_manual or centro_cache,buscar_centro)
                if centro is not None and centro_manual is None: centro_cache=centro
                offset_estado=par.OFFSET_FRENTE_PX+(datos.radio_balon_cm*escala if datos and datos.radio_balon_cm is not None and escala and b['BALON'] else 0.0)
                if error_hacia_objetivo and coordenadas_desde_blobs and datos and datos.radio_balon_cm is not None and escala and b['BALON']:
                    estado=error_hacia_objetivo(coordenadas_desde_blobs(blobs,ui.colores),b['BALON'].centro,offset_estado)
                else:
                    estado=estado_robot(blobs,ui.colores,offset_estado)
                pose=Pose.desde(b['DELANTE'].centro,b['ATRAS'].centro,escala) if escala and b['DELANTE'] and b['ATRAS'] else None
                ack=True
                if enlace:
                    respuestas=enlace.leer_respuestas()
                    ack=(not any(r.startswith(('ERR','STOP')) for r in respuestas) and enlace.ultimo_ack is not None and ahora-enlace.ultimo_ack<par.MAX_SIN_ACK_S)
                if not ack or dt>min(.45,par.MAX_DT_CONTROL_S):
                    if armado or prueba or (ensayo and ensayo.activo) or (calibrador and calibrador.activo): parar('Sin ACK o ciclo de camara lento')
                margen=(args.margen_cm*escala) if escala else 0
                seguro=bool(pose and lim and all(dentro(z.centro,lim,margen) for z in (b['DELANTE'],b['ATRAS'])))
                zona_cal=seguro and min(vision.calidad.values(),default=0)>=.55 and b['BALON'] is not None and math.hypot(pose.x-b['BALON'].centro[0]/escala,pose.y-b['BALON'].centro[1]/escala)>18
                bal_cm=tuple(v/escala for v in b['BALON'].centro) if escala and b['BALON'] else None
                # El ensayo usa margen en cm y exige marcadores sustanciales.
                lim_cm=tuple(v/escala for v in lim) if lim and escala else None
                def cm(p): return tuple(v/escala for v in p) if p is not None and escala else None
                def caja_arco(nombre,arco):
                    if arco is None or b[nombre] is None: return None
                    x,y,w,h=b[nombre].recuadro; return (x,y,x+w,y+h)
                cajas={n:caja_arco(n,a) for n,a in [('PROPIO',propio),('ENEMIGO',enemigo)]}
                def dentro_arco(nombre):
                    caja=cajas[nombre]; return bool(caja and b['BALON'] and caja[0]<=b['BALON'].centro[0]<=caja[2] and caja[1]<=b['BALON'].centro[1]<=caja[3])
                def snapshot():
                    if pose is None or bal_cm is None: return None
                    gap=dist(frente(pose),bal_cm)-datos.offset_cm-datos.radio_balon_cm if datos and datos.offset_cm is not None and datos.radio_balon_cm is not None else None
                    return dict(pose=pose,balon=bal_cm,centro=cm(centro),propio=cm(propio),enemigo=cm(enemigo),gap=gap,gol=dentro_arco('ENEMIGO'),gol_propio=dentro_arco('PROPIO'))
                # No es seguro si la extension del chasis rebasa el margen conservador.
                if seguro and datos and datos.offset_cm is not None:
                    f=frente(pose); h=eje(pose); punta=((f[0]+h[0]*datos.offset_cm)*escala,(f[1]+h[1]*datos.offset_cm)*escala)
                    seguro=seguro and dentro(punta,lim,max(2.,args.margen_cm/2)*escala)
                ruedas=(0,0); fase='EN ESPERA'
                if calibrador and calibrador.activo:
                    fase='AUTOCALIBRACION'
                    ruedas=calibrador.actualizar(pose,ahora,seguro=zona_cal and ack and dt<.45)
                    mensaje=calibrador.mensaje
                    if calibrador.estado=='LISTO':
                        perfil=calibrador.perfil; perfil.guardar(args.perfil); datos=DatosExtra(escala,perfil.separacion); configurar(perfil); datos.guardar(args.extra)
                        args.perfil.with_name('mediciones_calibracion.json').write_text(json.dumps(calibrador.muestras,indent=2),encoding='utf-8'); guardar_sesion()
                        mensaje='Calibracion validada. ESPACIO inicia rutinas'; fase='CALIBRADO'
                    elif calibrador.estado=='ERROR': ejecutor=None; fase='CALIBRACION FALLIDA'
                elif ensayo and ensayo.activo:
                    fase='CALIBRACION '+ensayo.tipo.upper()
                    seguro_extra=bool(seguro and ack and dt<.45 and bal_cm and min(vision.calidad.values(),default=0)>=.65 and dentro_cm(bal_cm,lim_cm,3))
                    ruedas=ensayo.actualizar(pose,bal_cm,ahora,seguro_extra); mensaje=ensayo.mensaje
                    if ensayo.estado=='LISTO':
                        registrar_ensayo(datos,ensayo); configurar(perfil); datos.guardar(args.extra)
                    elif ensayo.estado=='ERROR':
                        if enlace: enlace.detener()
                        datos.fallos.append({'tipo':ensayo.tipo,'motivo':ensayo.mensaje}); datos.guardar(args.extra)
                elif prueba and asentamiento is not None:
                    fase='VALIDACION: REPOSO'
                    if not seguro or snapshot() is None: parar('Perdida visual durante validacion')
                    elif ahora-asentamiento>=1.0:
                        nombre=prueba['nombre']; ok,detalle=evaluar_rutina(nombre,prueba['inicio'],snapshot(),True,tol_cm=max(3,getattr(par,'TOLERANCIA_PUNTO_PX',getattr(par,'TOL_POSICION_CM',2.0)*escala)/escala),tol_deg=par.TOLERANCIA_ANGULO_GRADOS+2,gap_meta=par.DISTANCIA_SEGURA_PX/escala)
                        datos.pruebas[nombre]={'ok':ok,'detalle':detalle}; datos.guardar(args.extra); prueba=None; asentamiento=None; parar(('APROBADA: ' if ok else 'NO APROBADA: ')+detalle)
                elif armado:
                    if prueba and ahora-prueba['t']>90: parar('Prueba excede 90 s')
                    elif not seguro or estado is None:
                        if prueba or (gestor.actual=='golpear_arco'): parar('Perdida visual: prueba/golpe cancelado')
                        else:
                            if ejecutor: ejecutor.reset()
                            if perdida is None: perdida=ahora; gestor.reiniciar_rutina_actual()
                            fase='PAUSA VISUAL'; mensaje='Sin pose/limite seguro: motores a cero'
                            if ahora-perdida>=par.TIEMPO_MAX_SIN_DETECCION_S: parar('Vision no recuperada: rearmar')
                    else:
                        if perdida is not None: gestor.reiniciar_rutina_actual(); perdida=None
                        class _CampoVisible:
                            def __init__(self, lim_, pr_, en_, cj_, lado_):
                                self.lim=lim_; self.pr=pr_; self.en=en_; self.cj=cj_; self.lado=lado_
                            def margen(self, pt):
                                x0,y0,x1,y1=self.lim; return min(pt[0]-x0, x1-pt[0], pt[1]-y0, y1-pt[1])
                            def proyectar(self, uv):
                                x0,y0,x1,y1=self.lim; return (x0+uv[0]*(x1-x0), y0+uv[1]*(y1-y0))
                            def normalizar(self, pt):
                                x0,y0,x1,y1=self.lim; return ((pt[0]-x0)/max(1.0,x1-x0), (pt[1]-y0)/max(1.0,y1-y0))
                            def arco(self, lado):
                                return self.pr if lado==self.lado else self.en
                            def en_arco(self, pt, lado):
                                cj=self.cj.get('PROPIO' if lado==self.lado else 'ENEMIGO')
                                return bool(cj and cj[0]<=pt[0]<=cj[2] and cj[1]<=pt[1]<=cj[3])
                        cancha=construir_estado(frame,blobs,ui.colores,estado,px_cm=escala)
                        cancha.centro_cancha=centro; cancha.linea_central=None
                        cancha.arco_propio=propio; cancha.arco_enemigo=enemigo
                        cancha.limites_visibles=lim
                        cancha.campo=_CampoVisible(lim,propio,enemigo,cajas,cancha.lado_propio) if lim else None
                        clase=type(cancha)
                        if not getattr(clase,'_e4_cajas',False):
                            clase.balon_en_arco_enemigo=property(lambda c: getattr(c,'gol_enemigo_visible',False))
                            clase.balon_en_arco_propio=property(lambda c: getattr(c,'gol_propio_visible',False))
                            orig_prop=getattr(clase,'semiancho_arco_px',None)
                            orig_fn=orig_prop.fget if isinstance(orig_prop,property) else (lambda c: 0.0)
                            clase.semiancho_arco_px=property(lambda c: getattr(c,'semiancho_visible',orig_fn(c)))
                            clase._e4_cajas=True
                        cancha.gol_enemigo_visible=dentro_arco('ENEMIGO'); cancha.gol_propio_visible=dentro_arco('PROPIO')
                        if propio and enemigo and all(cajas.values()):
                            dx=abs(enemigo[0]-propio[0]); dy=abs(enemigo[1]-propio[1]); cancha.semiancho_visible=min((c[3]-c[1] if dx>=dy else c[2]-c[0]) for c in cajas.values())/2
                        # Bloquear las rutinas que necesitan geometria o contacto no calibrados.
                        resultado=gestor.actualizar(cancha,dt=max(.001,dt)); fase=resultado.fase
                        nombre=gestor.actual
                        if nombre and nombre!='orientar_balon' and (datos is None or datos.offset_cm is None):
                            resultado=tipos.pendiente('Calibra geometria del frente'); fase=resultado.fase
                        if nombre in ('empujar_recto','empujar_arco','golpear_arco') and not (datos and datos.contacto):
                            resultado=tipos.pendiente('Calibra contacto'); fase=resultado.fase
                        if nombre in ('empujar_arco','golpear_arco','ir_arco_propio','interponer_robot','defender_arco') and (propio is None or enemigo is None):
                            resultado=tipos.pendiente('Faltan porterias completas'); fase=resultado.fase
                        if prueba and prueba['nombre']=='defender_arco':
                            # Una amenaza real debe avanzar hacia el arco y detenerse cerca del robot.
                            a=prueba['inicio']['propio']; origen=prueba['inicio']['balon']; actual=bal_cm
                            if a and actual:
                                prog=dist(origen,a)-dist(actual,a); prueba['max_prog']=max(prueba.get('max_prog',0),prog)
                                cerca=dist((pose.x,pose.y),actual)<=pose.separacion/2+datos.offset_cm+datos.radio_balon_cm+2
                                if prueba.get('ultimo_b') and dist(actual,prueba['ultimo_b'])<.15 and cerca and prueba['max_prog']>=5 and not dentro_arco('PROPIO'):
                                    prueba['quieto']=prueba.get('quieto',0)+dt
                                else: prueba['quieto']=0
                                prueba['ultimo_b']=actual
                                if dentro_arco('PROPIO'): parar('Defensa: balon entro al arco')
                                elif prueba['quieto']>=1.2:
                                    datos.pruebas['defender_arco']={'ok':True,'detalle':'Amenaza >5 cm; balon detenido junto al robot sin entrar al arco (evidencia visual, no causalidad)'}; datos.guardar(args.extra); prueba=None; parar('Defensa: bloqueo visual observado')
                        if not armado: resultado=tipos.pendiente(mensaje); fase=mensaje

                        if resultado.estado==EN_CURSO:
                            if fase==IMPULSO and datos.golpe:
                                ejecutor.reset(); r=int(datos.golpe['rpm'])*perfil.avance_signo; ruedas=(r,r)
                            else: ruedas=ejecutor.actualizar(resultado.u,resultado.v,ahora,par.ESCALA_VELOCIDAD_FISICA)
                        else:
                            ejecutor.reset()
                            if resultado.estado==COMPLETADA and prueba:
                                armado=False; asentamiento=ahora; mensaje='Verificando resultado visual tras reposo'
                            elif resultado.estado in (COMPLETADA,PENDIENTE): parar(fase)
                if enlace: enlace.enviar(*ruedas)
                canvas=ui.dibujar(frame,mascaras,blobs,pausado=not armado and not(calibrador and calibrador.activo),nombre='E4 Webots' if simulacion else 'E4 autocal',geometria=estado)
                x=vis.ANCHO_PANEL+18
                cv2.rectangle(canvas,(x,4),(vis.ANCHO_VENTANA-8,87),(34,34,34),-1)
                texto(canvas,'[TAB] 3 paneles [ESPACIO] parar/iniciar [A] movimiento [K] escala [S] HSV',x+5,29)
                texto(canvas,'[1-6] color [B] limites [F] centro [V] vista [R] reset [C] deshacer [Q] salir',x+5,55)
                texto(canvas,f'{frame.shape[1]}x{frame.shape[0]} | '+(f'{escala:.2f} px/cm' if escala else 'Sin escala')+' | '+('limites visibles' if lim else 'Faltan limites'),x+5,82,(110,210,110))
                if ui.vista==0 and lim:
                    ox,oy,w,h=ui.area_imagen_real; sx=w/frame.shape[1]; sy=h/frame.shape[0]
                    xy=lambda p:(round(ox+p[0]*sx),round(oy+p[1]*sy))
                    cv2.rectangle(canvas,xy(lim[:2]),xy(lim[2:]),(120,210,120),1)
                    for p,c in ((centro,(0,255,255)),(propio,(255,100,30)),(enemigo,(200,40,255))):
                        if p is not None: cv2.drawMarker(canvas,xy(p),c,cv2.MARKER_CROSS,16,2)
                if ui.vista==0 and pose and datos and datos.offset_cm is not None and escala and lim:
                    f=frente(pose); h=eje(pose); punta=((f[0]+h[0]*datos.offset_cm)*escala,(f[1]+h[1]*datos.offset_cm)*escala)
                    cv2.line(canvas,xy((f[0]*escala,f[1]*escala)),xy(punta),(0,220,255),2); cv2.drawMarker(canvas,xy(punta),(0,220,255),cv2.MARKER_CROSS,12,2)
                    if bal_cm is not None:
                        gap=proy(f,bal_cm,h)-datos.offset_cm-datos.radio_balon_cm; texto(canvas,f'Gap axial: {gap:+.1f} cm | lateral: {lateral(f,bal_cm,h):+.1f} cm',x+5,138,(220,220,170))
                cv2.rectangle(canvas,(x,712),(vis.ANCHO_VENTANA-8,vis.ALTO_VENTANA-3),(34,34,34),-1)
                texto(canvas,f'{panel.modo.upper()} | {fase} | RPM {ruedas} | '+('SIN MOTORES' if args.dry_run else nombre_enlace),x+5,733,(150,185,255))
                texto(canvas,mensaje[:105],x+5,758)
                # Indicadores de referencias disponibles, no de validacion fisica.
                base=bool(pose and b['BALON'] is not None and lim)
                requisitos={n:base for n in panel.nombres}
                requisitos['ir_centro']=base and centro is not None
                for n in ('empujar_arco','golpear_arco','ir_arco_propio','interponer_robot','defender_arco'):
                    requisitos[n]=base and propio is not None and enemigo is not None
                siguiente=(gestor.secuencia[gestor.indice] if armado and gestor.modo=='manual' and gestor.indice<len(gestor.secuencia)
                           else panel.secuencia[0] if not armado and panel.modo=='manual' and panel.secuencia else None)
                panel.dibujar(canvas,calibrado=ejecutor is not None,armado=armado,
                              calibrando=bool(calibrador and calibrador.activo),actual=gestor.actual,datos=datos,ensayo=bool(ensayo and ensayo.activo),prueba_activa=bool(prueba),
                              fase=fase,requisitos=requisitos,siguiente=siguiente,dry_run=args.dry_run)
                if factor<1: canvas=cv2.resize(canvas,(round(vis.ANCHO_VENTANA*factor),round(vis.ALTO_VENTANA*factor)))
                cv2.imshow(VENTANA,canvas); k=cv2.waitKey(1)&255
                if k in (27,ord('q')) or cv2.getWindowProperty(VENTANA,cv2.WND_PROP_VISIBLE)<1:
                    parar('Salida'); break
                if k==32 and (ensayo and ensayo.activo or prueba or armado or (calibrador and calibrador.activo)):
                    solicitud_diag=None; parar('Parada solicitada'); continue
                if solicitud_diag:
                    accion=solicitud_diag; solicitud_diag=None
                    parar('Preparando '+accion); modo_click=None; clicks=[]
                    if not (datos and perfil and ejecutor and escala and pose and bal_cm): mensaje='Primero K y A, con robot y balon visibles'
                    elif accion=='geometria':
                        panel.vista='diagnostico'; ui.vista=0; modo_click='G'; mensaje='Click en centro del borde frontal REAL del chasis; balon completo'
                    elif accion=='reset_golpe':
                        datos.golpe=None; datos.ensayos_golpe=[]; datos.pruebas.clear(); configurar(perfil); datos.guardar(args.extra); mensaje='Ensayos de golpe reiniciados'
                    elif args.dry_run or not ack or not seguro or dt>.45: mensaje='Ensayo requiere '+nombre_enlace+', vision y zona segura'
                    elif accion in ('deriva','contacto','golpe'):
                        ensayo=Ensayo(accion,perfil,datos,panel.meta_golpe)
                        lim_seg=tuple(v+(args.margen_cm if i<2 else -args.margen_cm) for i,v in enumerate(lim_cm))
                        ensayo.iniciar(pose,bal_cm,ahora,lim_seg); mensaje=ensayo.mensaje
                        if ensayo.estado=='ERROR': datos.fallos.append({'tipo':accion,'motivo':mensaje}); datos.guardar(args.extra)
                    elif accion=='prueba':
                        n=panel.prueba
                        if n!='orientar_balon' and datos.offset_cm is None: mensaje='Prueba requiere geometria calibrada'
                        elif n in ('empujar_recto','empujar_arco','golpear_arco') and not datos.contacto: mensaje='Prueba requiere contacto calibrado'
                        elif n=='golpear_arco' and not datos.golpe: mensaje='Prueba requiere golpe validado'
                        elif estado is None or not requisitos.get(n): mensaje='Faltan referencias visibles para la prueba'
                        elif n in ('empujar_arco','golpear_arco') and dentro_arco('ENEMIGO'): mensaje='Saca el balon de la porteria antes de probar'
                        else:
                            gestor=GestorRutinas('manual',[n]); prueba={'nombre':n,'inicio':snapshot(),'t':ahora}; armado=True; perdida=None; ejecutor.reset(); mensaje='Prueba individual: '+n
                    continue
                if k==32 or solicitud_inicio:
                    solicitud_inicio=False
                    if panel.vista=='diagnostico' and not (armado or prueba or (ensayo and ensayo.activo) or (calibrador and calibrador.activo)):
                        mensaje='Diagnostico: elige un ensayo o cambia a Rutinas'; continue
                    if armado or prueba or (ensayo and ensayo.activo) or (calibrador and calibrador.activo): parar('Parada solicitada')
                    elif not (ejecutor and ack and not args.dry_run):
                        mensaje='No armar: escala, perfil validado y '+nombre_enlace+' necesarios'
                    elif estado is None:
                        mensaje='No armar: faltan marcadores o balon en vision'
                    elif not seguro:
                        mensaje='No armar: robot muy cerca del borde (aleja >5 cm)'
                    elif dt>min(.45,par.MAX_DT_CONTROL_S): mensaje='No armar: ciclo de camara lento'
                    else:
                        try:
                            modo,secuencia=panel.config()
                            nombres=secuencia if modo=='manual' else tuple(panel.nombres)
                            if any(n!='orientar_balon' for n in nombres) and (not datos or datos.offset_cm is None): raise ValueError('Calibra geometria en Diagnostico')
                            if any(n in ('empujar_recto','empujar_arco','golpear_arco') for n in nombres) and not datos.contacto: raise ValueError('Calibra contacto en Diagnostico')
                            if 'golpear_arco' in nombres and not datos.golpe: raise ValueError('Calibra golpe en Diagnostico')
                            gestor=GestorRutinas(modo,secuencia)
                            armado=True; perdida=None; ejecutor.reset(); modo_click=None; clicks=[]
                            ui.vista=0; mensaje='Rutinas habilitadas'
                        except ValueError as e: mensaje=str(e)
                elif k==9:
                    panel.alternar(); ui.arrastre=None; modo_click=None; clicks=[]
                    if panel.vista!='percepcion': ui.vista=0
                elif k==ord('a'):
                    modo_click=None; parar('Preparando calibracion'); ejecutor=None; datos=None; vision.diametro_balon=None
                    if args.dry_run: mensaje='A requiere motores habilitados'
                    elif not zona_cal or not ack: mensaje='A: escala, limites, circulos completos y balon a >18 cm'
                    else:
                        # Exige espacio libre adicional respecto del margen de las rutinas.
                        if not dentro((pose.x*escala,pose.y*escala),lim,(args.margen_cm+12)*escala): mensaje='Coloca el robot mas cerca del centro para calibrar'
                        else: calibrador=Calibrador(escala); calibrador.iniciar(pose,ahora); mensaje=calibrador.mensaje
                elif k==ord('k'):
                    parar('Calibrando escala')
                    try:
                        escala=vision.estimar_diametro(blobs,ui.colores)/args.diametro_cm
                        pose_nueva=Pose.desde(b['DELANTE'].centro,b['ATRAS'].centro,escala)
                        if perfil and abs(escala/perfil.escala-1)<.20 and abs(pose_nueva.separacion/perfil.separacion-1)<.20:
                            if datos is None: datos=DatosExtra(escala,perfil.separacion)
                            else: datos.escala=escala
                            configurar(perfil); datos.guardar(args.extra)
                            mensaje=f'Escala {escala:.2f} px/cm; calibracion previa conservada'
                        else:
                            ejecutor=None; datos=None; vision.diametro_balon=None
                            mensaje=f'Escala {escala:.2f} px/cm guardada; A calibra movimiento'
                        guardar_sesion()
                    except ValueError as e: mensaje=str(e)
                elif k in (ord('b'),ord('f')):
                    panel.vista='percepcion'; centro_cache=None; parar('Selecciona sobre la imagen'); modo_click=chr(k).upper(); clicks=[]; ui.vista=0
                    mensaje='B: dos esquinas de la zona visible' if modo_click=='B' else 'F: click en centro real de cancha'
                elif k==ord('s'):
                    parar('HSV y sesion guardados'); guardar_colores(args.hsv,ui.colores); guardar_sesion()
                elif k in (ord('r'),ord('c'),ord('v'),*range(ord('1'),ord('7'))):
                    panel.vista='percepcion'; centro_cache=None; parar('Configuracion: motores detenidos'); vision.reiniciar(); ui.tecla(k)
    finally:
        cap.release(); cv2.destroyAllWindows()


def main():
    p=argparse.ArgumentParser(); p.add_argument('--port'); p.add_argument('--camera',type=int,default=0)
    p.add_argument('--dry-run',action='store_true'); p.add_argument('--modo',choices=('manual','automatico'),default='manual')
    p.add_argument('--rutinas',nargs='+'); p.add_argument('--hsv',type=Path,default=ROOT/'calibracion_hsv.json')
    p.add_argument('--usar-perfil',action='store_true',help='Compatibilidad')
    p.add_argument('--sin-cargar',action='store_true',help='Ignorar calibraciones guardadas al iniciar')
    p.add_argument('--perfil',type=Path,default=ROOT/'calibracion_movimiento.json')
    p.add_argument('--extra',type=Path,default=ROOT/'calibracion_avanzada.json',help='Informe de calibraciones adicionales de la sesion')
    p.add_argument('--alcance-golpe-cm',type=float,default=20.,help='Alcance objetivo de ensayo de golpe, 5 a 50 cm')
    p.add_argument('--escala-referencia',type=float,default=2.81,help='px/cm de los parametros geometricos anteriores'); p.add_argument('--diametro-cm',type=float,default=7.2); p.add_argument('--offset-cm',type=float)
    p.add_argument('--margen-cm',type=float,default=5.0); p.add_argument('--width',type=int,default=1280); p.add_argument('--height',type=int,default=720)
    a=p.parse_args()
    if not a.dry_run and not a.port: p.error('Indica --port COMxx o --dry-run')
    if a.modo=='automatico' and a.rutinas: p.error('--rutinas solo en manual')
    if a.escala_referencia<=0 or a.diametro_cm<=0 or a.margen_cm < 3 or (a.offset_cm is not None and a.offset_cm<0): p.error('Medidas invalidas')
    if not 5<=a.alcance_golpe_cm<=50: p.error('Alcance de golpe entre 5 y 50 cm')
    ejecutar(a)

if __name__=='__main__': main()
