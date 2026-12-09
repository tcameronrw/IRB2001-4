"""Entrada del controlador original del robot (E4/real_integration)."""
from pathlib import Path
import sys

E4 = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(E4 / "real_integration"))

from robot_fisico import main

if __name__ == "__main__":
    main()