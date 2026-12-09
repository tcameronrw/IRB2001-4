"""Entrada principal del robot fisico con autocalibracion y panel."""
from pathlib import Path
import sys

E4 = Path(__file__).resolve().parents[1]
RUTAS = (
    E4 / "real_integration",
    E4 / "shared" / "backend",
    E4 / "shared" / "frontend",
    E4 / "robot" / "backend",
)
for ruta in reversed(RUTAS):
    sys.path.insert(0, str(ruta))

from robot_fisico_autocal import main

if __name__ == "__main__":
    main()