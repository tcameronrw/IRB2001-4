"""Panel intercambiable de percepcion y rutinas; sin dependencias de motores."""
import cv2

# Nombres usados por rutinas/movimientos.py.
RUTINAS = (
    ('orientar_balon', 'Orientar hacia el balon'),
    ('ir_centro', 'Ir al centro de la cancha'),
    ('aproximar_balon', 'Aproximar sin tocar el balon'),
    ('empujar_recto', 'Empujar en linea recta'),
    ('empujar_arco', 'Empujar al arco enemigo'),
    ('golpear_arco', 'Golpear al arco enemigo'),
    ('ir_arco_propio', 'Ir al arco propio'),
    ('interponer_robot', 'Interponer robot'),
    ('defender_arco', 'Defender arco propio'),
)


def texto(img, t, x, y, color=(235,235,235), s=.44):
    cv2.putText(img, str(t), (x,y), cv2.FONT_HERSHEY_SIMPLEX, s, color, 1, cv2.LINE_AA)


class PanelRutinas:
    def __init__(self, ancho, modo, secuencia, nombres):
        self.ancho = ancho
        self.vista = 'percepcion'
        self.modo = modo
        self.nombres = set(nombres)
        self.secuencia = list(secuencia)
        self.filas = [(n,t) for n,t in RUTINAS if n in self.nombres]
        self.filas += [(n,n.replace('_',' ')) for n in sorted(self.nombres-{n for n,_ in self.filas})]
        self.scroll = 0

    def alternar(self):
        self.vista = 'rutinas' if self.vista == 'percepcion' else 'percepcion'

    def seleccionar(self, nombre):
        if self.modo != 'manual' or nombre not in self.nombres:
            return False
        if nombre in self.secuencia:
            self.secuencia = [n for n in self.secuencia if n != nombre]
        else:
            self.secuencia.append(nombre)
        return True

    def config(self):
        if self.modo == 'manual' and not self.secuencia:
            raise ValueError('Selecciona al menos una rutina')
        return self.modo, tuple(self.secuencia) if self.modo == 'manual' else None

    def accion(self, x, y):
        """Devuelve intencion del clic sin iniciar ni modificar el robot."""
        if not 0 <= x < self.ancho:
            return None
        if 10 <= x < self.ancho-10 and 10 <= y < 53:
            return ('vista','percepcion' if x < self.ancho/2 else 'rutinas')
        if self.vista != 'rutinas':
            return None
        if 14 <= x < self.ancho-14:
            if 66 <= y < 100: return ('modo','manual' if x < self.ancho/2 else 'automatico')
            if 130 <= y < 130+9*37:
                i = (y-130)//37+self.scroll
                if i < len(self.filas) and self.modo == 'manual':
                    return ('rutina',self.filas[i][0])
            if 478 <= y < 514 and self.modo == 'manual':
                return ('deshacer',None) if x < self.ancho/2 else ('limpiar',None)
            if 662 <= y < 706: return ('ejecutar',None)
        return ('ignorar',None)

    def editar(self, accion):
        tipo, valor = accion
        if tipo == 'modo':
            if valor == self.modo: return False
            self.modo = valor
            return True
        if self.modo != 'manual': return False
        if tipo == 'rutina': return self.seleccionar(valor)
        if tipo == 'deshacer' and self.secuencia:
            self.secuencia.pop(); return True
        if tipo == 'limpiar' and self.secuencia:
            self.secuencia.clear(); return True
        return False

    def _boton(self, img, x0,y0,x1,y1, label, activo=False, habilitado=True):
        fondo=(86,89,97) if activo else (59,60,65)
        color=(130,210,235) if activo else (104,105,110)
        cv2.rectangle(img,(x0,y0),(x1,y1),fondo,-1)
        cv2.rectangle(img,(x0,y0),(x1,y1),color,1)
        w=cv2.getTextSize(label,cv2.FONT_HERSHEY_SIMPLEX,.47,1)[0][0]
        texto(img,label,x0+max(5,(x1-x0-w)//2),y0+(y1-y0)//2+5,(240,240,240) if habilitado else (145,145,150),.47)

    def dibujar(self, img, *, calibrado, armado, calibrando, actual=None,
                fase='', requisitos=None, siguiente=None, dry_run=False):
        a=self.ancho; mitad=a//2
        if self.vista=='rutinas':
            cv2.rectangle(img,(0,0),(a-1,img.shape[0]-1),(48,49,54),-1)
            self._boton(img,14,66,mitad-4,99,'MANUAL',self.modo=='manual')
            self._boton(img,mitad+4,66,a-14,99,'AUTOMATICO',self.modo=='automatico')
            texto(img,'Selecciona en el orden de ejecucion' if self.modo=='manual' else 'Estrategia automatica por condiciones',14,118,s=.43)
            requisitos=requisitos or {}
            for i,(n,label) in enumerate(self.filas[self.scroll:self.scroll+9]):
                y=130+37*i; elegida=n in self.secuencia and self.modo=='manual'
                en_curso=armado and actual==n
                fondo=(75,91,73) if en_curso else ((75,75,83) if elegida else (57,58,63))
                cv2.rectangle(img,(14,y),(a-14,y+32),fondo,-1)
                cv2.rectangle(img,(14,y),(a-14,y+32),(126,196,128) if en_curso else ((137,177,221) if elegida else (77,78,84)),1)
                numero=','.join(str(j+1) for j,v in enumerate(self.secuencia) if v==n) if elegida else '-'
                texto(img,numero[:7],23,y+21,(140,210,255) if elegida else (156,156,160),.40)
                texto(img,label,64,y+21,(245,245,245) if self.modo=='manual' or en_curso else (175,175,180),.42)
                ok=requisitos.get(n)
                cv2.circle(img,(a-27,y+16),4,(95,207,116) if ok else (93,174,244) if ok is False else (125,125,130),-1)
            texto(img,'Verde: referencias visibles / naranja: faltan',14,468,(190,195,205),.37)
            self._boton(img,14,478,mitad-4,513,'QUITAR ULTIMA',habilitado=self.modo=='manual')
            self._boton(img,mitad+4,478,a-14,513,'LIMPIAR',habilitado=self.modo=='manual')
            texto(img,'SECUENCIA' if self.modo=='manual' else 'MODO AUTOMATICO',14,538,(160,205,240),.49)
            if self.modo=='manual':
                # La numeracion junto a cada rutina representa el orden, no la fila.
                texto(img,f'{len(self.secuencia)} rutina(s) seleccionada(s)',14,560,s=.44)
                if siguiente:
                    label=dict(self.filas).get(siguiente,siguiente)
                    texto(img,'Siguiente: '+label,14,582,s=.40)
                else: texto(img,'Clic para agregar o quitar una rutina',14,582,s=.40)
            else:
                texto(img,'El gestor decide la rutina siguiente.',14,560,s=.42)
                texto(img,'La secuencia manual se conserva.',14,582,s=.42)
            estado='Calibrando movimiento...' if calibrando else ('Movimiento calibrado' if calibrado else 'Falta calibracion: K y A')
            texto(img,estado,14,612,(100,210,120) if calibrado and not calibrando else (110,195,255),.46)
            texto(img,('Ejecutando: '+str(actual or fase))[:48] if armado else ('SIN MOTORES (dry-run)' if dry_run else 'Robot detenido'),14,637,s=.40)
            self._boton(img,14,662,a-14,705,'DETENER [ESPACIO]' if armado or calibrando else 'INICIAR [ESPACIO]',armado or calibrando,armado or calibrando or (calibrado and not dry_run and (self.modo=='automatico' or bool(self.secuencia))))
            texto(img,'Cambiar panel: TAB o botones superiores',14,733,(180,180,190),.38)
            texto(img,'Editar durante ejecucion detiene el robot.',14,752,(180,180,190),.38)
        # Los botones superiores sustituyen el titulo; no modifican el resto del HSV.
        cv2.rectangle(img,(0,0),(a-1,56),(48,49,54),-1)
        self._boton(img,10,10,mitad-4,52,'PERCEPCION',self.vista=='percepcion')
        self._boton(img,mitad+4,10,a-10,52,'RUTINAS',self.vista=='rutinas')
        return img


class PanelDiagnostico(PanelRutinas):
    """Tercera vista; mantiene las selecciones de las dos anteriores."""
    VISTAS=('percepcion','rutinas','diagnostico')
    def __init__(self,*args):
        super().__init__(*args); self.indice_prueba=0; self.meta_golpe=20.
    @property
    def prueba(self): return self.filas[self.indice_prueba%len(self.filas)][0]
    def alternar(self): self.vista=self.VISTAS[(self.VISTAS.index(self.vista)+1)%3]
    def accion(self,x,y):
        if not 0<=x<self.ancho: return None
        if 10<=x<self.ancho-10 and 10<=y<53:
            return ('vista',self.VISTAS[min(2,int((x-10)*3/(self.ancho-20)))])
        if self.vista!='diagnostico': return super().accion(x,y)
        if 14<=x<self.ancho-14:
            for yy,accion in ((88,'geometria'),(154,'deriva'),(220,'contacto'),(286,'golpe'),(352,'reset_golpe'),(528,'prueba'),(662,'parar')):
                if yy<=y<yy+34: return ('diagnostico',accion)
            if 390<=y<416:
                if x<100: return ('diagnostico','menos_alcance')
                if x>self.ancho-100: return ('diagnostico','mas_alcance')
            if 475<=y<510: return ('diagnostico','anterior' if x<self.ancho/2 else 'siguiente')
        return ('ignorar',None)
    def dibujar(self,img,*,datos=None,ensayo=None,prueba_activa=False,**kw):
        if self.vista!='diagnostico': super().dibujar(img,**kw)
        else:
            a=self.ancho; cv2.rectangle(img,(0,0),(a-1,img.shape[0]-1),(48,49,54),-1)
            def info(yy,t,ok): texto(img,t,14,yy,(100,210,120) if ok else (110,195,255),.39)
            self._boton(img,14,88,a-14,121,'1. GEOMETRIA: MARCAR FRENTE')
            info(140, f'Offset: {datos.offset_cm:.1f} cm | Radio: {datos.radio_balon_cm:.1f} cm' if datos and datos.offset_cm is not None and datos.radio_balon_cm is not None else 'Pendiente: frente real y balon completo',bool(datos and datos.offset_cm is not None and datos.radio_balon_cm is not None))
            self._boton(img,14,154,a-14,187,'2. DERIVA: 15 CM Y REGRESO')
            info(206,f'Deriva: {datos.deriva["deg_cm"]:.2f} deg/cm' if datos and datos.deriva else 'Pendiente: despejar corredor',bool(datos and datos.deriva))
            self._boton(img,14,220,a-14,253,'3. CONTACTO CON BALON')
            info(272,f'Contacto: {datos.contacto["distancia_contacto_cm"]:.1f} cm' if datos and datos.contacto else 'Pendiente: balon a 3-8 cm del frente',bool(datos and datos.contacto))
            self._boton(img,14,286,a-14,319,'4. GOLPE: ENSAYO DE ALCANCE')
            info(338,f'Golpe: {datos.golpe["alcance_cm"]:.1f} cm / {datos.golpe["rpm"]} RPM' if datos and datos.golpe else f'Ensayos: {len(datos.ensayos_golpe) if datos else 0}; balon a 1-3 cm',bool(datos and datos.golpe))
            self._boton(img,14,352,a-14,385,'REINICIAR ENSAYOS DE GOLPE')
            self._boton(img,14,390,94,415,'- 5 cm'); self._boton(img,a-94,390,a-14,415,'+ 5 cm')
            texto(img,f'Meta: {self.meta_golpe:g} cm',a//2-53,408,s=.43)
            texto(img,'5. PRUEBAS INDIVIDUALES',14,433,(160,205,240),.42)
            texto(img,dict(self.filas)[self.prueba],14,458,s=.46)
            self._boton(img,14,475,a//2-4,509,'ANTERIOR'); self._boton(img,a//2+4,475,a-14,509,'SIGUIENTE')
            self._boton(img,14,528,a-14,561,'PROBAR RUTINA SELECCIONADA')
            r=datos.pruebas.get(self.prueba) if datos else None
            info(583,('APROBADA' if r['ok'] else 'NO APROBADA') if r else 'Sin prueba registrada',bool(r and r['ok']))
            texto(img,'Pruebas: '+str(sum(r['ok'] for r in datos.pruebas.values()) if datos else 0)+'/'+str(len(self.filas)),14,609,s=.43)
            texto(img,'ENSAYO ACTIVO' if ensayo or prueba_activa else 'Robot en espera',14,635,s=.43)
            self._boton(img,14,662,a-14,705,'DETENER [ESPACIO]',bool(ensayo or prueba_activa or kw['calibrando'] or kw['armado']))
            texto(img,'Coloca robot y balon antes de cada prueba.',14,733,(180,180,190),.38)
            texto(img,'No mover el robot a mano durante ensayos.',14,752,(180,180,190),.38)
        cv2.rectangle(img,(0,0),(self.ancho-1,56),(48,49,54),-1)
        w=(self.ancho-20)//3
        for i,(v,l) in enumerate(zip(self.VISTAS,('PERCEPCION','RUTINAS','DIAGNOSTICO'))):
            self._boton(img,10+i*w,10,10+(i+1)*w-3,52,l,v==self.vista)
        return img
