"""Ejecuta las pruebas sintéticas del paquete E4 desde la carpeta tests."""
from pathlib import Path
import sys
import unittest

E4 = Path(__file__).resolve().parents[1]
REPO = E4.parent

# Usa perception, action y demás módulos originales del proyecto.
RUTAS = (
    E4 / "real_integration",
    E4 / "shared" / "backend",
    E4 / "shared" / "frontend",
    E4 / "simulador_e4" / "backend",
    E4 / "robot" / "backend",
)
for ruta in reversed(RUTAS):
    sys.path.insert(0, str(ruta))

if __name__ == "__main__":
    suite = unittest.defaultTestLoader.discover(str(Path(__file__).resolve().parent), pattern="test_*.py")
    resultado = unittest.TextTestRunner(verbosity=2).run(suite)
    raise SystemExit(0 if resultado.wasSuccessful() else 1)
