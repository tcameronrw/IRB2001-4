# IRB2001 — E4

## Primera ejecución

Instalar dependencias si faltan: `python -m pip install -r requirements.txt`.

```bash
python robot_fisico.py --dry-run --camera 0 --hsv calibracion_hsv_720p.json
python robot_fisico.py --dry-run --camera 0 --hsv calibracion_hsv_720p.json --rutinas ir_centro
python robot_fisico.py --port COM20 --camera 0 --hsv calibracion_hsv_720p.json --rutinas orientar_balon
```

Ajusta puerto/cámara a tu configuración. El archivo `calibracion_hsv_720p.json`. Si la iluminación cambia, ajustar HSV con las pestañas/clic/sliders y guardar con S. K reinicia escala y desarma. Esperar a ver escala y cancha OK; presionar ESPACIO para armar. Q/ESC sale. Con el robot armado, una pérdida de visión detiene los motores y permite recuperación automática antes de `TIEMPO_MAX_SIN_DETECCION_S`; si vence el tiempo, exige rearme. Si se detecta cambio de posición de la cámara, se desarma. Cambiar cámara solo con robot detenido.

## Calibración

- `DIAMETRO_MARCADOR_CM = 7.2`, `DIAMETRO_REFERENCIA_PX = 38.0`, `DISTANCIA_SEGURA_CM = 9.6`. La distancia de referencia se mide desde el centro del marcador delantero hasta la superficie estimada del balón, descontando `OFFSET_FRENTE_PX` escalado si se configura. Medir ese offset y el radio real del chasis; no asumir que coinciden con el radio del marcador.
- La mediana de siete frames de los diámetros de las cajas de ambos marcadores da px/cm. Se congela al armar; diferencias grandes en tamaño invalidan la visión. Si cambia la altura, se recalibra desarmado. El área mínima de los blobs se escala cuadráticamente en movimiento; antes se usa un umbral reducido más filtros de forma. No se corrigen automáticamente iluminación ni exposición.
- El PID original recibe `50 + (distancia_cm - DISTANCIA_SEGURA_CM) * DIAMETRO_REFERENCIA_PX / DIAMETRO_MARCADOR_CM`.

## Rutinas

Ejecutar individualmente para evaluación con `--rutinas NOMBRE`:

| Nombre | Algoritmo |
|---|---|
| orientar_balon | PID original, fase de giro |
| aproximar_balon | PID original con distancia normalizada |
| ir_centro | Navegación hacia centro, puede funcionar sin balón |
| empujar_recto | Mantiene dirección inicial hacia balón; requiere orientación inicial adecuada |
| empujar_arco | Rodea balón, se posiciona detrás, alinea y empuja hacia arco |
| golpear_arco | Se posiciona, aproxima, aplica impulso corto y observa si entra al arco |
| ir_arco_propio | Bonus, navega a zona propia si cabe con margen |
| interponer_robot | Bonus, navega hacia punto entre arco propio y balón |
| defender_arco | Bonus pendiente de seguimiento de velocidad/intercepción |

El margen de borde puede detener una rutina antes de completar la tarea; se prefiere abortar a chocar. 
La pérdida visual durante un golpe no repite el impulso al recuperar detección.

`rutinas/manual.py`: lista de secuencia; `--rutinas` la sustituye. `rutinas/automatico.py`: estrategia inicial por condiciones (interponerse cerca de arco propio, atacar fuera de esa zona, esperar si balón ya está en arco). No es defensa dinámica ni estrategia de partido validada. Para activar explícitamente: `--modo automatico`. `rutinas/navegacion.py` contiene funciones reutilizables de orientación, desplazamiento y empuje; `rutinas/movimientos.py` las combina. No introducir while/sleep dentro de rutinas.

## Pruebas

```bash
python probar_foto.py ruta_foto.webp --salida deteccion.png
python probar_foto.py ruta_foto.webp --ratio 0.5
python -m unittest discover -s tests -v
```

Estimación 5.242 px/cm y distancia libre 30.54 cm. Al reducir a mitad de resolución: 2.604 px/cm y 30.73 cm; al ampliar 1.25x: 6.524 px/cm y 30.59 cm.

## Selección HSV de seis colores

- 1 DELANTE, 2 ATRAS, 3 BALON; segunda fila: 4 ARCO_PROPIO, 5 ARCO_ENEMIGO, 6 BORDE.
- Selección por teclado o clic; sliders, clic de calibración, V, R, C y S conservan su función.
- Los JSON antiguos con tres colores se cargan sin cambios; S guarda los seis en el archivo seleccionado por `--hsv`.
- Los arcos se buscan dentro de sus zonas esperadas y su centro HSV se usa como referencia de las rutinas; cuando falta un arco, se usa la estimación geométrica anterior (etiqueta EST.). La condición de gol conserva la zona geométrica anterior.
- BORDE configura el rango utilizado realmente para detectar el perímetro. Si falta el campo, se mantiene la protección de pausa visual.
- `--arco-propio rojo` invierte los rangos iniciales de las porterías (izquierda azul, derecha roja). Si ya guardaste un perfil de seis colores para el otro lado, vuelve a calibrar 4 y 5 o intercambia sus rangos en el JSON.
- Pruebas: `python -m unittest discover -s tests -v` (11 pruebas lógicas). Prueba sin motores: `python robot_fisico.py --dry-run --camera 0 --hsv calibracion_hsv_720p.json`.
