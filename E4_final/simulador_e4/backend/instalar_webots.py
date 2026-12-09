"""Prepara una copia del mundo para usar el controlador E4 avanzado en Webots."""
import argparse
import ast
import json
import re
import shutil
from pathlib import Path

E4 = Path(__file__).resolve().parents[2]
NOMBRE_CONTROLADOR = "e4_autocal_webots"
BASE = (
    "parameters.py", "perception.py", "action.py", "calibracion.py",
    "camara.py", "comunicacion.py", "cancha.py", "geometria.py",
)
RUTINAS = ("gestor.py", "movimientos.py", "tipos.py", "manual.py", "automatico.py")


def instalar(repo, mundo=None, controlador_original="blank_controller", fisico=None):
    repo = Path(repo).resolve()
    simulador = repo / "E4" / "simulador" if (repo / "E4" / "simulador").is_dir() else repo / "simulador"
    base = Path(fisico).resolve() if fisico else repo / "E4" / "real_integration"
    mundo = Path(mundo).resolve() if mundo else simulador / "worlds" / "simulador.wbt"

    if not mundo.is_file():
        raise ValueError(
            f"No se encuentra el mundo: {mundo}. "
            "Se necesita la carpeta local simulador/ del proyecto o del curso."
        )
    if mundo.parent.resolve() != (simulador / "worlds").resolve():
        raise ValueError("El mundo debe estar dentro de simulador/worlds")

    faltan = [nombre for nombre in BASE if not (base / nombre).is_file()]
    faltan += [f"rutinas/{nombre}" for nombre in RUTINAS if not (base / "rutinas" / nombre).is_file()]
    if faltan:
        raise ValueError(f"Faltan dependencias del E4 físico en {base}: " + ", ".join(faltan))

    fuentes = (
        E4 / "shared" / "backend",
        E4 / "shared" / "frontend",
        E4 / "robot" / "backend",
        E4 / "simulador_e4" / "backend",
        E4 / "simulador_e4" / "frontend",
    )
    faltan_fuentes = [str(p) for p in fuentes if not p.is_dir()]
    if faltan_fuentes:
        raise ValueError("No está instalada la estructura E4 organizada: " + ", ".join(faltan_fuentes))

    destino = simulador / "controllers" / NOMBRE_CONTROLADOR
    nuevo_mundo = mundo.with_name("E4_autocalibracion.wbt")
    if destino.exists() or nuevo_mundo.exists():
        raise ValueError(
            f"Ya existe {destino} o {nuevo_mundo}. "
            "Renombra la copia previa antes de instalar de nuevo."
        )

    # Comprueba que la percepción original conserva la interfaz que necesita E4.
    modulo = ast.parse((base / "perception.py").read_text(encoding="utf-8-sig"))
    clases = {n.name for n in modulo.body if isinstance(n, ast.ClassDef)}
    if not {"ColorConfig", "Blob", "InterfazPercepcion"} <= clases:
        raise ValueError("perception.py no contiene ColorConfig, Blob e InterfazPercepcion")

    original = mundo.read_text(encoding="utf-8-sig")
    patron = r'(?m)^(\s*controller\s+)"' + re.escape(controlador_original) + r'"(?=\s|$)'
    texto, cantidad = re.subn(
        patron,
        lambda m: m.group(1) + '"' + NOMBRE_CONTROLADOR + '"',
        original,
    )
    if cantidad != 1:
        raise ValueError(
            f'Se esperaba exactamente un controller "{controlador_original}" en el mundo; '
            f"se encontraron {cantidad}. Revisa el mundo o usa --controlador-original."
        )

    destino.mkdir(parents=True)
    try:
        # Copia las dependencias originales sin modificarlas.
        for nombre in BASE:
            shutil.copy2(base / nombre, destino / nombre)
        shutil.copytree(
            base / "rutinas",
            destino / "rutinas",
            ignore=shutil.ignore_patterns("__pycache__", "*.pyc"),
        )

        # Monta el controlador en una carpeta plana, como espera Webots.
        for carpeta in (E4 / "shared" / "backend", E4 / "shared" / "frontend"):
            for archivo in carpeta.glob("*.py"):
                shutil.copy2(archivo, destino / archivo.name)
        shutil.copy2(E4 / "robot" / "backend" / "robot_fisico_autocal.py", destino / "robot_fisico_autocal.py")
        for nombre in ("backend_webots.py", "e4_autocal_webots.py"):
            shutil.copy2(E4 / "simulador_e4" / "backend" / nombre, destino / nombre)
        for nombre in ("config_webots.json", "hsv_webots.json"):
            shutil.copy2(E4 / "simulador_e4" / "frontend" / nombre, destino / nombre)

        # Mantiene la calibración HSV local del simulador, si ya existe.
        hsv = destino / "hsv_webots.json"
        colores = json.loads(hsv.read_text(encoding="utf-8"))
        posibles = (
            simulador / "hsv_sim.json",
            simulador / "E4_compartido" / "hsv_sim.json",
            simulador / "controllers" / "blank_controller" / "hsv_sim.json",
        )
        for fuente_hsv in posibles:
            if not fuente_hsv.is_file():
                continue
            try:
                datos = json.loads(fuente_hsv.read_text(encoding="utf-8-sig"))
                if isinstance(datos, dict):
                    for nombre, rango in datos.items():
                        if nombre in colores and isinstance(rango, dict) and set(rango) == {"H", "S", "V"}:
                            colores[nombre] = rango
                    hsv.write_text(json.dumps(colores, indent=2) + "\n", encoding="utf-8")
                    print("HSV inicial importado de", fuente_hsv)
                    break
            except (OSError, ValueError):
                continue

        nuevo_mundo.write_text(texto, encoding="utf-8")
    except BaseException:
        shutil.rmtree(destino, ignore_errors=True)
        if nuevo_mundo.exists():
            nuevo_mundo.unlink()
        raise

    print("Controlador instalado:", destino)
    print("Abre en Webots:", nuevo_mundo)
    print("Configuración:", destino / "config_webots.json")
    return nuevo_mundo, destino


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("repo", type=Path, help="Raíz de IRB2001-4")
    parser.add_argument("--mundo", type=Path)
    parser.add_argument("--controlador-original", default="blank_controller")
    parser.add_argument("--fisico", type=Path, help="Ruta alternativa a E4/real_integration")
    args = parser.parse_args()
    instalar(args.repo, args.mundo, args.controlador_original, args.fisico)
