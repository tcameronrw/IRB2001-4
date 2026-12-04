# IRB2001-4

E2:

py .\perception.py --images "..\images"
py .\perception.py --camera 0

## Entrega

### Pendiente

Calibrar en laboratorio con el robot real: `KP_RUMBO`, velocidades de empuje/golpe, `OFFSET_FRENTE_PX`, `DISTANCIA_CONTACTO_PX`, `LADO_ARCO_ENEMIGO` y `SIGNO_AVANCE` (ver `E4/real_integration/parameters.py`). Las rutinas se probaron en Webots solo parcialmente (ver más abajo).

### Rutinas

| Movimiento | Implementado | Responsable |
| :--- | :---: | ---: |
| Reconocer posicion del robot (Bounding box) | SI | Jonathan |
| Reconocer orientacion del robot (OpenCV) | SI | Jonathan |
| Reconocer posicion del balon (Bounding Box) | SI | Jonathan |
| Orientar robot hacia el balon | SI | Jonathan |
| Desplazar robot a centro de la pista | SI | |
| Aproximar sin tocar balon | SI | |
| Empujar balon en linea recta | SI | |
| Empujar balon hasta arco enemigo (Desde posicion aleatoria) | SI | |
| Golpear balon en direccion a arco enemigo (Desde posicion aleatoria) | SI | |

#### Bonus

| Movimiento | Implementado | Responsable |
| :--- | :---: | ---: |
| Posicionar robot dentro de propio arco | SI | |
| Robot se desplaza entre el balon y el propio arco | SI | |
| Robot impide que balon entre al arco | SI | |

### Pruebas en Webots

El controlador `simulador/controllers/blank_controller` ejecuta la rutina indicada en `E4_RUTINA`; el supervisor acepta `E4_ESCENARIO` (JSON con posiciones en píxeles) y `E4_TIMEOUT_S`. Usa `simulador/hsv_sim.json`. Esos archivos viven en el repositorio anidado `simulador/`, no en este.

```bash
cd simulador
E4_RUTINA=aproximar_balon E4_ESCENARIO='{"robot":[200,360,0],"balon":[700,360]}' E4_TIMEOUT_S=40 \
  webots --mode=fast --batch --minimize --stdout --stderr worlds/simulador.wbt
```

| Rutina | Resultado en Webots |
| :--- | :--- |
| ir_centro | Completada |
| aproximar_balon | Completada sin mover el balón |
| empujar_arco, golpear_arco | Gol en una corrida (con reposicionamientos); sin repetir tras ajustar velocidades |
| ir_arco_propio, interponer_robot, defender_arco | Funcionaron en una corrida previa; sin repetir tras los últimos cambios |
| empujar_recto | Sin verificar |
