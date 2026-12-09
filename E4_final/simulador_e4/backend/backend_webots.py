"""Adaptador de la cámara RAW y los motores de Webots. No utiliza Bluetooth."""
import math
from pathlib import Path
import numpy as np

RAD_POR_RPM = 2 * math.pi / 60

class BackendWebots:
    def __init__(self, robot, raw, ancho=1280, alto=720, orden='BGR', max_rad_s=4.0,
                 periodo_max=.20, espera_inicial=6.0):
        self.robot = robot
        self.raw = Path(raw)
        self.ancho, self.alto = int(ancho), int(alto)
        if self.ancho <= 0 or self.alto <= 0 or orden not in ('BGR','RGB'):
            raise ValueError('Resolucion u orden RAW invalido')
        self.orden = orden
        self.timestep = int(robot.getBasicTimeStep())
        if self.timestep <= 0 or self.timestep / 1000 > .16:
            raise ValueError('BasicTimeStep debe ser <=160 ms para estos pulsos')
        self.periodo_max = max(float(periodo_max), 2*self.timestep/1000)
        self.espera_inicial = float(espera_inicial)
        self.motores = [robot.getDevice(n) for n in ('left wheel motor','right wheel motor')]
        if any(m is None for m in self.motores):
            raise RuntimeError('No se encontraron los dos motores de rueda')
        for m in self.motores:
            m.setPosition(float('inf')); m.setVelocity(0.0)
        limites=[float(m.getMaxVelocity()) for m in self.motores]
        self.max_rad_s=min(float(max_rad_s),*limites)
        if not math.isfinite(self.max_rad_s) or self.max_rad_s<=0:
            raise ValueError('Limite de motores invalido')
        # La misma escala en ambas ruedas y todos los niveles de ensayo evita
        # recortar solo el nivel alto y falsear la identificación.
        self.rad_por_rpm=min(RAD_POR_RPM,self.max_rad_s/45.)
        self.ultimo_ack=None; self.frame_valido=False; self.fin=False
        self._firma=self._stat(); self._inicio=True
        self._error=None; self._aviso=False; self._liberado=False
        self._ultima_orden=(0,0)
        print(f'Webots: {self.timestep} ms | max {self.max_rad_s:.3f} rad/s | '
              f'1 RPM de referencia = {self.rad_por_rpm:.5f} rad/s')
        print('RAW:',self.raw,flush=True)

    def reloj(self): return float(self.robot.getTime())

    def _stat(self):
        try:
            st=self.raw.stat(); return (st.st_mtime_ns,st.st_ctime_ns,st.st_size,st.st_ino)
        except OSError: return None

    def _leer_nuevo(self):
        antes=self._stat()
        if antes is None or antes==self._firma or antes[2]!=self.ancho*self.alto*3: return None
        try: raw=self.raw.read_bytes()
        except OSError: return None
        despues=self._stat()
        if antes!=despues or len(raw)!=self.ancho*self.alto*3: return None
        self._firma=despues
        img=np.frombuffer(raw,dtype=np.uint8).reshape(self.alto,self.ancho,3)
        return (img[:,:,::-1] if self.orden=='RGB' else img).copy()

    def set(self, prop, value):
        # La resolución la controla el supervisor, no VideoCapture.
        return False

    def read(self):
        if self.fin: return False,None
        desde=self.reloj(); timeout=self.espera_inicial if self._inicio else self.periodo_max
        while True:
            if self.robot.step(self.timestep)==-1:
                self.fin=True; self.frame_valido=False; self.detener(); return False,None
            img=self._leer_nuevo()
            if img is not None:
                self._inicio=False; self.frame_valido=True; self.ultimo_ack=self.reloj(); self._error=None; self._aviso=False
                return True,img
            # No continuar un pulso sin imagen fresca por más del intervalo.
            if self.reloj()-desde+1e-9>=timeout:
                self.detener(); self.frame_valido=False; self._error='ERR,RAW_NO_ACTUALIZADO'
                if not self._aviso:
                    print('RAW no actualizado o incompleto. Revisa el supervisor y la ruta:',self.raw,flush=True)
                    self._aviso=True
                # Imagen vacía: nunca reutilizar una pose antigua.
                self._inicio=False
                return True,np.zeros((self.alto,self.ancho,3),dtype=np.uint8)

    def verificar_enlace(self):
        self.detener(); self.ultimo_ack=self.reloj(); return True

    def leer_respuestas(self): return [self._error] if self._error else []

    def enviar(self, izquierda, derecha):
        if not self.frame_valido or self.fin: izquierda=derecha=0
        orden=(float(izquierda),float(derecha))
        if not all(map(math.isfinite,orden)): orden=(0.,0.)
        vals=[max(-self.max_rad_s,min(self.max_rad_s,r*self.rad_por_rpm)) for r in orden]
        for m,v in zip(self.motores,vals): m.setVelocity(v)
        self._ultima_orden=orden
        if self.frame_valido and not self.fin: self.ultimo_ack=self.reloj()

    def detener(self):
        for m in self.motores:
            try: m.setVelocity(0.0)
            except Exception: pass # Webots puede haber finalizado.
        self._ultima_orden=(0,0)

    def release(self):
        self.detener(); self._liberado=True

    def __enter__(self): return self
    def __exit__(self,*exc): self.release()
