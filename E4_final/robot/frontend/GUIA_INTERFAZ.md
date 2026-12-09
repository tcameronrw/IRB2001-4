# Interfaz del robot

La interfaz se comparte desde `shared/frontend/panel_rutinas.py` y el controlador principal.

- `PERCEPCION`: selección de seis colores y visualización de detecciones.
- `RUTINAS`: selección manual ordenada o modo automático (este último sigue sin estrategia funcional en `main`).
- `DIAGNOSTICO`: geometría, deriva, contacto, golpe y pruebas individuales.
- `TAB`: cambia entre paneles; `ESPACIO`: inicia/detiene; `Q` o `Esc`: salida.

Los cambios de configuración detienen el robot antes de aplicarse.
