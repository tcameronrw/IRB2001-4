# IRB2001 — E4 física: calibración completa y diagnóstico

## Instalación

Copia **todos los módulos Python** de este ZIP a `E4/real_integration/` (junto a `robot_fisico.py`, `action.py`, `parameters.py`, `perception.py`, `comunicacion.py`, `camara.py`, `calibracion.py`, `geometria.py`, `cancha.py` y `rutinas/`). Si ya instalaste el ZIP anterior, acepta reemplazar sus cuatro módulos de autocalibración/interfaz. Conserva los módulos originales del repositorio y tu JSON HSV. No se necesita editar el Arduino.

```powershell
cd E4\real_integration
py robot_fisico_autocal.py --port COM20 --camera 0
# Sin motores (solo cámara e interfaz):
py robot_fisico_autocal.py --dry-run --camera 0
# Opcional: objetivo inicial de golpe de 30 cm:
py robot_fisico_autocal.py --port COM20 --camera 0 --alcance-golpe-cm 30
```

COM20 es un ejemplo; usa el puerto de salida del Bluetooth del robot. La cámara se solicita a 1280x720 y se muestra la resolución realmente recibida. La interfaz no recorta la imagen; conserva la relación de aspecto.

## Orden recomendado

1. Con robot detenido, calibra los seis HSV (1–6 y clic) y guarda con S. V alterna imagen/máscaras. R reinicia el HSV activo y C deshace el clic. Q/Esc sale.
2. K: escala. Mostrar ambos marcadores de 7,2 cm completos. El programa estima px/cm. Si no encuentra los bordes, B y dos clics en esquinas opuestas de una zona visible y libre; F y clic para centro real. Una portería fuera de imagen sigue sin estar disponible.
3. A: calibración básica. Robot cerca del centro, lejos de obstáculos y con el balón visible a más de 18 cm. Mide pulsos de giro y avance positivos/negativos, residual y signos, y valida giro de 25 grados, regreso angular, avance de 5 cm y regreso. Si falla, revisar encuadre, enlace, batería o mecánica. No iniciar rutinas hasta validar.
4. TAB o pestaña DIAGNOSTICO: geometría, deriva, contacto y golpe. Cada ensayo requiere una preparación física distinta. No iniciar ensayos si hay personas u obstáculos en la trayectoria. Supervisar y estar listo para detener con ESPACIO o botón DETENER. El motor debe estar parado al recolocar robot o balón.
5. Probar las rutinas individualmente desde Diagnóstico. No es obligatorio tener todas aprobadas para ejecutarlas; se bloquean las que requieren calibraciones que todavía faltan. Para modo automático, la interfaz exige geometría, contacto y golpe calibrados.
6. TAB o pestaña RUTINAS: selecciona las rutinas en orden mediante clics (un segundo clic elimina la rutina). Modo manual ejecuta la secuencia; automático mantiene la estrategia original por condiciones. ESPACIO inicia/detiene. Cambiar la secuencia o el modo detiene los motores. Cambiar solo de vista no los inicia.

## Diagnóstico: qué mide y qué aplica

| Ensayo | Preparación | Resultado aplicado |
| --- | --- | --- |
| Geometría | Ambos marcadores completos, balón completo, robot quieto. Pulsa botón y clic en el **centro del borde frontal real del chasis** en imagen (no círculo). | Proyección del offset en el eje del robot y radio observado del balón. Ajusta `OFFSET_FRENTE_PX` y el cálculo de distancia libre. El radio del balón se conserva aunque se vea parcialmente. |
| Deriva | Balón visible a ≥40 cm del centro del robot. Corredor despejado 23 cm adelante y 7 atrás, más margen. | Ida ≈15 cm y regreso, error lateral y angular, grados/cm, límite adaptativo de duración del pulso de avance. Se conserva el control secuencial: no se introduce una mezcla de giro/avance. Si deriva demasiado, se cancela y hay que revisar el montaje. |
| Contacto | Balón centrado frente al robot, con 3–8 cm de separación libre. | Aproximaciones cortas hasta desplazamiento visual coherente del balón, reposo y retroceso ≈3 cm. Ajusta `DISTANCIA_CONTACTO_PX`, `VELOCIDAD_EMPUJE`, distancia de seguridad y umbral de balón en movimiento según ruido observado. |
| Golpe | Contacto validado, balón centrado con 1–3 cm libres; corredor para balón con la meta +8 cm dentro del margen seguro. | Ensaya pulsos a 25, 35 y 45 RPM (o el mínimo identificado si es mayor), de uno en uno. Mide avance longitudinal, error lateral, velocidad visual filtrada aproximada y reposo. Selecciona primer nivel que alcanza meta y lateral ≤max(2 cm, 20% alcance). Ajusta velocidad, duración del pulso y carrera. Se usa un umbral orientativo de amenaza para defensa según velocidad observada y ruido. |

El panel muestra el gap axial y el error lateral en cm cuando ya se ha calibrado la geometría. Para cambiar la meta de golpe usa los botones -/+5 cm (entre 5 y 50 cm). Si ya hay ensayos, reinícialos explícitamente antes de cambiar la meta. Tras un ensayo insuficiente, recoloca el balón y robot y pulsa de nuevo; no se inicia el siguiente nivel automáticamente. No se pretende medir fuerza en newtons: sin sensor de fuerza no es posible. La meta de 20 cm por defecto es una referencia configurable, no un alcance medido.

La rutina de golpe mantiene las fases de preparación del repositorio y reemplaza la fase final: comprueba alcance, alineación, gap inicial compatible, pausa previa y reproduce el pulso medido. No declara gol al alcanzar la distancia de contacto. Espera el movimiento del balón y exige que termine dentro de la región de portería visible. Si no hay gol se detiene, sin reintentos de impacto indefinidos. No puede garantizar el alcance bajo otra batería o superficie; repetir el ensayo si cambian las condiciones.

## Pruebas individuales

En DIAGNOSTICO usa ANTERIOR/SIGUIENTE para elegir una rutina y PROBAR RUTINA SELECCIONADA. Se crea un gestor independiente de una sola rutina, sin alterar la secuencia manual seleccionada. La validación verifica la etiqueta de término más evidencia visual después de reposo:

| Rutina | Criterio adicional |
| --- | --- |
| Orientar | Error angular al balón dentro de tolerancia. |
| Ir centro | Centro del robot a ≤ tolerancia del centro observado. |
| Aproximar | Gap objetivo dentro de tolerancia, balón desplazado ≤1 cm, alineación. |
| Empujar recto | Al menos 5 cm de avance longitudinal del balón y error lateral acotado, además de término de rutina. |
| Empujar arco / golpear arco | Balón parte fuera y acaba dentro de región de arco enemigo visible, con movimiento ≥1 cm. |
| Ir arco propio | Marcador delantero a distancia tolerada del centro visible de arco. |
| Interponer | Robot entre arco y balón, alineado, sin contacto. |
| Defender | Requiere que una persona, fuera de la trayectoria del robot, haga rodar el balón hacia el arco propio. Se busca avance ≥5 cm hacia el arco y balón detenido cerca del robot ≥1,2 s sin entrar al arco. Es evidencia visual compatible con bloqueo, no prueba de causalidad. |

Cada prueba tiene máximo 90 s; se registra fallo por cancelación, falta de referencias, timeout o incumplimiento del criterio. Para defensa, si no hay amenaza durante el ensayo no se considera aprobada. Debes preparar un escenario realista para cada prueba. No se califican como exitosas por tener únicamente referencias de cancha visibles. La prueba no modifica automáticamente los algoritmos de estrategia ante un fallo; permite identificar el problema.

## Archivos y persistencia

- `calibracion_movimiento.json`: perfil básico validado.
- `mediciones_calibracion.json`: mediciones de la identificación básica.
- `calibracion_avanzada.json`: geometría, deriva, contacto, golpes intentados/validados, resultados por rutina y errores registrados. Las magnitudes de geometría se guardan en cm. Se actualiza al terminar cada ensayo válido o fallido; no se guarda un resultado como válido si se aborta.
- `--usar-perfil` permite reutilizar el perfil básico tras K, si la escala y separación son compatibles. Por seguridad las calibraciones adicionales son **de la sesión**: se guardan para diagnóstico, no se recargan automáticamente. Repetirlas en cada sesión. Una nueva calibración A o K invalida los datos adicionales actuales; una nueva geometría invalida contacto, golpe y validación de rutinas. Los ensayos nuevos reemplazan la evidencia anterior de las rutinas. Los HSV se conservan con S.
- La secuencia del panel se conserva entre vistas y modos durante la sesión; no se escribe al disco.

## Seguridad y límites

- Mantener límites B conservadores, cámara fija y encuadre cenital. Se detiene al perder marcadores, balón, ACK, zona segura o con ciclos lentos. Los ensayos no se reanudan solos. Las rutinas normales conservan recuperación visual anterior salvo golpe o prueba individual, que se cancela. El watchdog del Arduino es la protección adicional; no sustituye supervisión.
- Márgenes predeterminados de 10 cm alrededor de los marcadores, y al calibrar el frente se comprueba su extensión. Estos márgenes no reconstruyen todo el contorno del robot ni detectan obstáculos/personas. Ajustar `--margen-cm` si la huella exige más margen; no reducirlo sin verificar.
- Se admite marcador parcialmente visible cuando existe evidencia de color y geometría consistente; calibraciones experimentales requieren marcadores sustanciales. No se inventa un marcador desaparecido. El diámetro se adapta a la escala; se distingue el diámetro del balón tras geometría.
- Centro y límites visibles se estiman independientemente. Las dos porterías deben estar completas y correctamente segmentadas para rutinas que las requieren; si el arco sale del encuadre no se infiere. Se considera el rectángulo visible de color como región de gol; es una aproximación si hay perspectiva, reflejos o zona coloreada irregular. Un arco cerca del borde puede no ser físicamente alcanzable debido al margen de seguridad.
- Deriva medida sobre 15 cm, no sobre todas las trayectorias. No se estiman coeficientes de fuerza o fricción exactos ni se cambia el PID de rueda del Arduino. Un cambio mecánico, batería, suelo, iluminación o cámara puede invalidar mediciones.
- Se parte de la última actualización del panel de rutinas y de los contratos de la rama main de IRB2001-4 previamente revisada. No se dispone del ZIP íntegro de la versión física de seis colores del usuario. Si el repositorio local difiere en las APIs, revisar antes de activar motores. No se ha escrito en GitHub.

## Pruebas de software

Dentro de `E4/real_integration/`, con dependencias del proyecto instaladas:

```powershell
py -m unittest discover -v
```

`resultado_pruebas.txt`: 29 pruebas unitarias sintéticas: 15 previas, 11 de calibración ampliada/panel y 3 de la fase de golpe. Se verificó sintaxis con py_compile y se ejecutaron con el módulo de percepción recuperado en la sesión. No se verificó el lazo completo con cámara real, Arduino o Webots; ni la eficacia física de las nueve rutinas. Verificar siempre el montaje en modo detenido antes de armar.
