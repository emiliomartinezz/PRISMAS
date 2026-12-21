#!/usr/bin/env python3
"""
conf-adapter.py - configura y lanza la simulacion de PRISMAS desde el CCC.

Se deja corriendo en la maquina de simulacion. Recibe por MQTT la configuracion
elegida en el CCC, la traduce a config.json, omnetpp.ini y opciones del gemelo,
y arranca los cuatro procesos: gemelo -> sumo-launchd-multi -> OMNeT++ -> plugin.

Topicos (bajo PRISMAS_MQTT_PREFIX, por defecto "prismas"):
  dt/algorithm       CCC -> aqui   retenido, texto ("centroide simple"...)
  simu/conf          CCC -> aqui   JSON con mapa y parametros: arranca la simulacion
  simu/control       CCC -> aqui   {"action": "stop", "command_id": ...}
                                   {"action": "generate_map", "map": nombre,
                                    "bbox": [oeste, sur, este, norte], "command_id": ...}
                                   {"action": "rename_map", "map": ..., "new_name": ..., ...}
                                   {"action": "delete_map", "map": ..., "command_id": ...}
  simu/status        aqui -> CCC   retenido, tambien Last Will
  simu/capabilities  aqui -> CCC   retenido: algoritmos, mapas y parametros

Uso (en una terminal de la sesion grafica: el plugin y el gemelo usan Tkinter):
  python3 herramientas/conf-adapter.py               # se queda esperando al CCC
  python3 herramientas/conf-adapter.py --comprobar   # revisa el entorno y sale
Prueba sin tocar los topicos reales:
  PRISMAS_MQTT_PREFIX=prismas-test python3 herramientas/conf-adapter.py

Las credenciales se leen de PRISMAS/mqtt.env (no hace falta el source).

QUE FICHEROS TOCA
  config.json y omnetpp.ini se cambian al lanzar y se dejan como estaban cuando
  termina la simulacion, salvo que los hayas editado mientras tanto.
  omnetpp/launch/omnetpp_ccc.ini se genera en cada lanzamiento: es una copia de
  omnetpp.ini con el numero de UAVs y el broker ajustados. Es la que usa OMNeT++.
  Los logs de cada lanzamiento quedan en logs/conf-adapter/<fecha>/.
  "generate_map" crea escenarios/<nombre>/ con preparar_mapa.py --bbox. Mientras
  se genera, la carpeta lleva el fichero .generando y no sale en la lista de
  mapas; si falla o se cancela, se borra.
  "rename_map" y "delete_map" solo tocan mapas que no esten en git (los
  generados desde el CCC): los del repositorio salen en "protected".
"""

import argparse
import fcntl
import glob
import hashlib
import json
import math
import os
import queue
import re
import shlex
import shutil
import signal
import subprocess
import sys
import threading
import time
from collections import deque
from datetime import datetime, timezone

# Python de cada parte. Se usa el primer entorno que tenga paho-mqtt:
#   1) el de dentro de PRISMAS (SUMO-UAV-Py/.venv y DT/.venv)
#   2) los antiguos, fuera de PRISMAS
_REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def _python_con_paho(*venvs):
    venvs = [os.path.expanduser(v) for v in venvs]
    for v in venvs:
        if glob.glob(os.path.join(v, "lib", "python3*", "site-packages", "paho")):
            return os.path.join(v, "bin", "python")
    return os.path.join(venvs[0], "bin", "python")


PYTHON_PLUGIN = _python_con_paho(os.path.join(_REPO, "SUMO-UAV-Py", ".venv"),
                                 "~/SUMO-UAV-Py/.venv")          # y preparar_mapa
PYTHON_GEMELO = _python_con_paho(os.path.join(_REPO, "DT", ".venv"),
                                 "~/Desarrollo-de-gemelo-digital-de-redes-5G-6G/DT/.venv")

try:
    import paho.mqtt.client as mqtt
except ImportError:
    # Lanzado con un Python sin paho-mqtt: se relanza con el del plugin
    if os.environ.get("CONF_ADAPTER_RELANZADO") or not os.path.exists(PYTHON_PLUGIN):
        sys.exit(f"[ConfAdapter] Falta paho-mqtt. Instalalo en {PYTHON_PLUGIN}")
    os.environ["CONF_ADAPTER_RELANZADO"] = "1"
    os.execv(PYTHON_PLUGIN, [PYTHON_PLUGIN, os.path.abspath(__file__), *sys.argv[1:]])
os.environ.pop("CONF_ADAPTER_RELANZADO", None)

# ================================ CONFIGURACION ================================

REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DT_DIR = os.path.join(REPO, "DT")
PLUGIN_DIR = os.path.join(REPO, "SUMO-UAV-Py")
LAUNCH_DIR = os.path.join(REPO, "omnetpp", "launch")
ESCENARIOS = os.path.join(REPO, "escenarios")
LAUNCHD = os.path.join(REPO, "sumo-launch-multi", "sumo-launchd-multi.py")
PREPARAR_MAPA = os.path.join(REPO, "herramientas", "preparar_mapa.py")
CONFIG_JSON = os.path.join(PLUGIN_DIR, "config.json")
OMNET_INI = os.path.join(LAUNCH_DIR, "omnetpp.ini")
OMNET_INI_CCC = os.path.join(LAUNCH_DIR, "omnetpp_ccc.ini")
LOGS = os.path.join(REPO, "logs", "conf-adapter")
LOGS_QUE_SE_GUARDAN = 10

# OMNeT++: ejecutable, carpetas NED y paquetes excluidos (los mismos del IDE)
OMNET_EXE = os.path.join(REPO, "omnetpp", "dronesTFG_prismas")
INET = os.path.expanduser("~/INET/inet")
SIMU5G = os.path.expanduser("~/omnetpp-6.0.3/samples/simu5g")
VEINS = os.path.expanduser("~/VEINS/veins-5.3.1")
NED_PATH = [os.path.join(REPO, "omnetpp", d) for d in ("apps", "nodes", "simulations", "src")] + [
    f"{INET}/src",
    f"{SIMU5G}/src",
    f"{VEINS}/veins-veins-5.3.1/src/veins",
    f"{VEINS}/veins_inet/src/veins_inet",
]
NED_EXCLUIDOS = ("inet.common.selfdoc;inet.linklayer.configurator.gatescheduling.z3;"
                 "inet.emulation;inet.transportlayer.tcp_lwip;"
                 "inet.applications.voipstream;inet.visualizer.osg")
# Aparte de launch/results, para no machacar los resultados lanzados a mano
OMNET_RESULTADOS = "results/ccc"

PUERTO_OMNET = 9999      # sumo-launchd-multi: OMNeT++
PUERTO_PLUGIN = 9998     # sumo-launchd-multi: plugin

# Generar mapa desde el CCC (preparar_mapa.py --bbox)
MAX_KM2 = 4                    # area maxima del recuadro (None: sin limite)
TIEMPO_VALIDACION_MAPA = 600   # s simulados de trafico al validar el mapa nuevo
ESPERA_GENERAR = 1800          # s reales como mucho para generarlo
MARCA_GENERANDO = ".generando"
NOMBRE_MAPA = re.compile(r"[A-Za-z0-9_-]{1,64}")
# Lo que dice preparar_mapa.py -> paso que se ensena en el CCC
PASOS_MAPA = (
    (r"Descargando|descargad|trozo", "Descargando OSM"),
    (r"netconvert|Red:", "Convirtiendo a red SUMO"),
    (r"polyconvert", "Generando edificios"),
    (r"trafico|coches con ruta|Calles para coches", "Generando trafico"),
    (r"Bases|Arista de insercion", "Colocando las bases de los UAVs"),
    (r"[Vv]alidando|atascos", "Validando en SUMO"),
    (r"Escenario generado", "Terminando"),
)

# Esperas maximas al arrancar (s reales)
ESPERA_LAUNCHD = 15
ESPERA_SUMO = 300        # OMNeT++ monta la red y SUMO carga el mapa
ESPERA_TELEMETRIA = 300  # primer mensaje de OMNeT++ en el broker

# Algoritmo del CCC -> (configuracion de OMNeT++, script del gemelo, opciones)
ALGORITMOS = {
    "centroide simple": ("General", "digital_twin_centroide.py", []),
    "centroide ponderado": ("General", "digital_twin_centroide_ponderado.py", []),
    "k-means": ("General", "digital_twin_kmeans.py", []),
    "IAB + centroide simple":
        ("IABCobertura", "digital_twin_iab_cobertura.py", ["--algo", "centroide"]),
    "IAB + centroide ponderado":
        ("IABCobertura", "digital_twin_iab_cobertura.py", ["--algo", "ponderado"]),
    "IAB + k-means":
        ("IABCobertura", "digital_twin_iab_cobertura.py", ["--algo", "kmeans"]),
    "IAB solo backhaul": ("IAB", "digital_twin_iab.py", []),
}

# El viento esta preparado pero no se ofrece: apply_wind_effect() de main_.py usa
# "Wind Direction (deg)" como si fueran radianes. Poner True cuando se corrija.
OFRECER_VIENTO = False

_MANUAL = {"uav_model": "Manual"}
_MANUAL_BAT = {"uav_model": "Manual", "battery": True}

# Parametros del CCC. Es lo que se anuncia en capabilities y tambien con lo que
# se valida lo que llega. "when": solo se aplica si los otros valen eso.
PARAMS = {
    "uav_model": {"values": ["Mavic 2e", "Mini 3 pro", "Manual"], "default": "Mavic 2e"},
    "num_uavs": {"min": 1, "max": 10, "default": 3},      # max: ver capacidades()
    "battery": {"values": [True, False], "default": True},
    "battery_relay": {"values": [True, False], "default": True, "when": {"battery": True}},
    "uav_mode": {"values": ["Hovering", "Spinning", "Sampling"], "default": "Hovering"},
    "optimization": {"values": [True, False], "default": False},
    "uav_speed": {"min": 1.0, "max": 30.0, "unit": "m/s", "default": 10, "when": _MANUAL},
    "uav_cruise_speed": {"min": 1.0, "max": 30.0, "unit": "m/s", "default": 10, "when": _MANUAL},
    "uav_max_speed": {"min": 1.0, "max": 30.0, "unit": "m/s", "default": 12, "when": _MANUAL},
    "yaw_speed": {"min": 1.0, "max": 90.0, "unit": "deg/s", "default": 15, "when": _MANUAL},
    "battery_life": {"min": 60, "max": 7200, "unit": "s", "default": 1800, "when": _MANUAL_BAT},
    "hovering_autonomy": {"min": 60, "max": 7200, "unit": "s", "default": 1800, "when": _MANUAL_BAT},
    "cruise_autonomy": {"min": 60, "max": 7200, "unit": "s", "default": 2040, "when": _MANUAL_BAT},
    "max_speed_autonomy": {"min": 60, "max": 7200, "unit": "s", "default": 1500, "when": _MANUAL_BAT},
    "fov_h": {"min": 10.0, "max": 120.0, "unit": "deg", "default": 68, "when": _MANUAL},
    "fov_v": {"min": 10.0, "max": 120.0, "unit": "deg", "default": 40, "when": _MANUAL},
}
if OFRECER_VIENTO:
    PARAMS.update({
        "wind": {"values": [True, False], "default": False, "when": {"battery": True}},
        "wind_speed": {"min": 0.0, "max": 30.0, "unit": "m/s", "default": 5, "when": {"wind": True}},
        "wind_direction": {"min": 0, "max": 359, "unit": "deg", "default": 90, "when": {"wind": True}},
    })

# Parametro del CCC -> clave de config.json (fov_h y fov_v van aparte)
CLAVES_CONFIG = {
    "uav_model": "Uav Model",
    "num_uavs": "Number of UAVs",
    "battery": "Battery Mode",
    "battery_relay": "Relay Mode",
    "uav_mode": "Uav Mode",
    "optimization": "Optimization Mode",
    "wind": "Wind Mode",
    "wind_speed": "Wind Speed (m/s)",
    "wind_direction": "Wind Direction (deg)",
    "uav_speed": "UAV Speed",
    "uav_cruise_speed": "UAV Cruise Speed",
    "uav_max_speed": "UAV Max Speed",
    "yaw_speed": "Yaw Speed",
    "battery_life": "Battery life (s)",
    "hovering_autonomy": "Hovering autonomy (s)",
    "cruise_autonomy": "Cruise autonomy (s)",
    "max_speed_autonomy": "Max velocity autonomy (s)",
}

# Claves de config.json que no elige el CCC y que el lanzamiento necesita asi
CONFIG_FIJA = {
    "OMNeT Mode": True,
    "DT Mode": True,
    "On Demand Mode": True,
    # Discrete solo tiene posicion en los instantes de los waypoints: no vale
    # con las ordenes del gemelo
    "Movement": "Continuous",
    "Wind Mode": False,          # lo pisa el parametro "wind" si se ofrece
    "Remote Server": False,
    "Local GUI": False,          # abre una ventana que espera al usuario
    "GUI Option": False,         # SUMO va sin ventana
}


# ================================== UTILIDADES =================================

class Parar(Exception):
    """El CCC ha pedido parar."""


class ErrorSimulacion(Exception):
    """Algo ha fallado. El texto es el que se manda al CCC."""


def log(texto):
    print(f"[ConfAdapter] {datetime.now():%H:%M:%S} {texto}", flush=True)


def ahora():
    return datetime.now(timezone.utc).isoformat(timespec="seconds")


def leer(ruta):
    with open(ruta, encoding="utf-8", newline="") as f:
        return f.read()


def escribir(ruta, texto):
    """Escritura atomica: nunca deja el fichero a medias."""
    tmp = ruta + ".tmp"
    with open(tmp, "w", encoding="utf-8", newline="") as f:
        f.write(texto)
    if os.path.exists(ruta):
        shutil.copymode(ruta, tmp)
    os.replace(tmp, ruta)


def cargar_mqtt_env():
    """Lee las lineas 'export CLAVE="valor"' de mqtt.env. Lo que ya este en el
    entorno tiene prioridad."""
    ruta = os.path.join(REPO, "mqtt.env")
    if not os.path.isfile(ruta):
        return
    for linea in leer(ruta).splitlines():
        try:
            partes = shlex.split(linea, comments=True)
        except ValueError:
            continue
        for p in partes:
            clave, igual, valor = p.partition("=")
            if igual and clave.startswith("PRISMAS_"):
                os.environ.setdefault(clave, valor)


def puerto_abierto(puerto):
    """True si algun proceso escucha en ese puerto TCP. Se mira en /proc en vez
    de conectar, porque sumo-launchd-multi tomaria la conexion por OMNeT++."""
    for tabla in ("/proc/net/tcp", "/proc/net/tcp6"):
        try:
            with open(tabla) as f:
                next(f)
                for linea in f:
                    campos = linea.split()
                    if campos[3] == "0A" and int(campos[1].rsplit(":", 1)[1], 16) == puerto:
                        return True
        except (OSError, StopIteration):
            pass
    return False


# =========================== CAPACIDADES Y VALIDACION ==========================

def mapas():
    """Escenarios completos de escenarios/."""
    necesarios = ("config_fragmento.json", "mapa.ini", "launch.xml")
    if not os.path.isdir(ESCENARIOS):
        return []
    return sorted(d for d in os.listdir(ESCENARIOS)
                  if not d.startswith(".")
                  and not os.path.exists(os.path.join(ESCENARIOS, d, MARCA_GENERANDO))
                  and all(os.path.isfile(os.path.join(ESCENARIOS, d, f)) for f in necesarios))


def capacidades():
    params = {k: dict(v) for k, v in PARAMS.items()}
    # Hace falta una base por UAV en uav_data
    n = len(json.loads(leer(CONFIG_JSON)).get("uav_data", {}))
    params["num_uavs"]["max"] = min(params["num_uavs"]["max"], n)
    params["num_uavs"]["default"] = min(params["num_uavs"]["default"], n)
    return {"scenarios": ["simulated"], "algorithms": list(ALGORITMOS),
            "maps": mapas(),
            "map_generation": {"max_km2": MAX_KM2} if MAX_KM2 else {},
            "map_management": {"actions": ["delete", "rename"], "protected": mapas_protegidos()},
            "params": params}


def mapas_protegidos():
    """Mapas que estan en git: no se borran ni se renombran desde el CCC."""
    try:
        p = subprocess.run(["git", "-C", REPO, "ls-files", "-z", "escenarios"],
                           capture_output=True, text=True, timeout=10)
        if p.returncode == 0:
            en_git = {f.split("/")[1] for f in p.stdout.split("\0") if f.count("/") >= 2}
            return sorted(en_git & set(mapas()))
    except (OSError, subprocess.SubprocessError):
        pass
    return [m for m in ("madrid",) if m in mapas()]


def mapa_activo():
    """Mapa al que apunta ahora config.json (el que se usa lanzando a mano)."""
    try:
        red = json.loads(leer(CONFIG_JSON)).get("Network file", "")
    except (OSError, ValueError):
        return None
    partes = red.replace("\\", "/").split("/")
    return partes[-2] if len(partes) >= 2 and "escenarios" in partes else None


def comprobar_nombre_nuevo(nombre):
    if not isinstance(nombre, str) or not NOMBRE_MAPA.fullmatch(nombre):
        raise ErrorSimulacion(f"Nombre de mapa no valido: {nombre!r} "
                              f"(solo letras, numeros, _ y -)")
    if os.path.exists(os.path.join(ESCENARIOS, nombre)):
        raise ErrorSimulacion(f"Ya existe un mapa llamado {nombre}")


def copiar_renombrado(viejo, nuevo, destino):
    """Copia escenarios/<viejo> en destino cambiando el nombre en los ficheros
    (<viejo>.net.xml...) y en las rutas de dentro (sumocfg, launch, mapa.ini...)."""
    shutil.copytree(os.path.join(ESCENARIOS, viejo), destino)
    # El nombre suelto, no dentro de otra palabra ni como extension (.net)
    nombre = re.compile(r"(?<![A-Za-z0-9_.-])" + re.escape(viejo) + r"(?=\.|_sin_coches)")
    for f in sorted(os.listdir(destino)):
        ruta = os.path.join(destino, f)
        if f.endswith((".sumocfg", ".ini", ".md")) or f in ("config_fragmento.json",) \
                or (f.startswith("launch") and f.endswith(".xml")):
            texto = leer(ruta)
            texto = texto.replace(f"escenarios/{viejo}/", f"escenarios/{nuevo}/")
            texto = nombre.sub(nuevo, texto)
            texto = re.sub(r"(['`])" + re.escape(viejo) + r"\1", rf"\g<1>{nuevo}\1", texto)
            escribir(ruta, texto)
        if nombre.match(f):
            os.rename(ruta, os.path.join(destino, nombre.sub(nuevo, f, count=1)))


def activar_mapa(mapa):
    """preparar_mapa.py --activar-existente: deja config.json y omnetpp.ini en ese mapa."""
    try:
        p = subprocess.run([PYTHON_PLUGIN, PREPARAR_MAPA, "--activar-existente", mapa], cwd=REPO,
                           capture_output=True, text=True, timeout=300)
    except (OSError, subprocess.SubprocessError) as e:
        raise ErrorSimulacion(f"No se ha podido activar el mapa {mapa}: {e}")
    if p.returncode != 0:
        lineas = [l.strip() for l in (p.stdout + p.stderr).splitlines() if l.strip()]
        motivo = next((l for l in reversed(lineas) if "ERROR" in l), lineas[-1] if lineas else "")
        raise ErrorSimulacion(f"No se ha podido activar el mapa {mapa}: {motivo[-300:]}")


def validar_generacion(datos):
    """Comprueba una orden generate_map. Devuelve (nombre, bbox)."""
    nombre = datos.get("map")
    comprobar_nombre_nuevo(nombre)
    bbox = datos.get("bbox")
    if (not isinstance(bbox, list) or len(bbox) != 4
            or not all(isinstance(v, (int, float)) and not isinstance(v, bool) for v in bbox)):
        raise ErrorSimulacion("bbox tiene que ser [oeste, sur, este, norte] en grados")
    oeste, sur, este, norte = (float(v) for v in bbox)
    if not (-180 <= oeste < este <= 180 and -85 <= sur < norte <= 85):
        raise ErrorSimulacion(f"bbox no valido: {bbox} (oeste < este, sur < norte)")
    ancho = (este - oeste) * 111.32 * math.cos(math.radians((sur + norte) / 2))
    alto = (norte - sur) * 110.57
    if MAX_KM2 and ancho * alto > MAX_KM2:
        raise ErrorSimulacion(f"La zona mide {ancho * alto:.1f} km2; el maximo es {MAX_KM2} km2")
    return nombre, [oeste, sur, este, norte]


def _valor_valido(nombre, valor, spec):
    if "values" in spec:
        # type(): para que 1 no pase por True
        if not any(type(valor) is type(v) and valor == v for v in spec["values"]):
            raise ErrorSimulacion(f"{nombre}: valor no permitido ({valor!r})")
        return valor
    if isinstance(valor, bool) or not isinstance(valor, (int, float)):
        raise ErrorSimulacion(f"{nombre}: tiene que ser un numero ({valor!r})")
    if not spec["min"] <= valor <= spec["max"]:
        raise ErrorSimulacion(f"{nombre}: {valor} fuera de rango [{spec['min']}, {spec['max']}]")
    if isinstance(spec["min"], int) and isinstance(spec["max"], int):
        if valor != int(valor):
            raise ErrorSimulacion(f"{nombre}: tiene que ser entero ({valor})")
        return int(valor)
    return valor


def validar(conf, algoritmo, caps):
    """Comprueba lo que ha llegado y devuelve los parametros que se aplican."""
    if algoritmo not in ALGORITMOS:
        raise ErrorSimulacion(f"Algoritmo desconocido o sin elegir: {algoritmo!r}")
    if conf.get("scenario") not in caps["scenarios"]:
        raise ErrorSimulacion(f"Escenario no disponible: {conf.get('scenario')!r}")
    if conf.get("map") not in caps["maps"]:
        raise ErrorSimulacion(f"Mapa no disponible: {conf.get('map')!r}")
    sobran = set(conf) - set(caps["params"]) - {"scenario", "map", "algorithm"}
    if sobran:
        raise ErrorSimulacion(f"Parametros desconocidos: {', '.join(sorted(sobran))}")

    out = {}
    for nombre, spec in caps["params"].items():     # en orden: un "when" mira a los anteriores
        cumple = all(out.get(k) == v for k, v in spec.get("when", {}).items())
        if cumple:
            if nombre not in conf:
                raise ErrorSimulacion(f"Falta el parametro {nombre}")
            out[nombre] = _valor_valido(nombre, conf[nombre], spec)
        elif spec.get("values") == [True, False]:
            if conf.get(nombre, False) is not False:
                raise ErrorSimulacion(f"{nombre} necesita {_texto_when(spec)}")
            out[nombre] = False
        elif nombre in conf:
            raise ErrorSimulacion(f"{nombre} necesita {_texto_when(spec)}")
    if out["uav_model"] == "Manual":
        for k in ("uav_speed", "uav_cruise_speed"):
            if out[k] > out["uav_max_speed"]:
                raise ErrorSimulacion(f"{k} no puede ser mayor que uav_max_speed")
    return out


def _texto_when(spec):
    return " y ".join(f"{k}={json.dumps(v)}" for k, v in spec["when"].items())


# ======================== TRADUCCION A config.json E .ini ======================

def poner_en_json(texto, clave, valor):
    """Cambia el valor de una clave de primer nivel sin tocar el resto del
    fichero, que esta formateado a mano."""
    nuevo = json.dumps(valor, ensure_ascii=False)
    pat = re.compile(r'("' + re.escape(clave) + r'"\s*:\s*)'
                     r'(\[[^\[\]]*\]|"(?:[^"\\]|\\.)*"|[^\s,\[\]{}"]+)')
    texto, n = pat.subn(lambda m: m.group(1) + nuevo, texto)
    if n == 0:
        texto = re.sub(r"\{", lambda m: "{\n    " + json.dumps(clave) + ": " + nuevo + ",",
                       texto, count=1)
    elif n > 1:
        raise ErrorSimulacion(f'config.json: la clave "{clave}" esta repetida')
    return texto


def traducir_config(params, host, puerto):
    cambios = dict(CONFIG_FIJA)
    cambios["DT Host"] = host
    cambios["DT Port"] = puerto
    for nombre, clave in CLAVES_CONFIG.items():
        if nombre in params:
            cambios[clave] = params[nombre]
    if "fov_h" in params:
        cambios["FOV (deg)"] = [params["fov_h"], params["fov_v"]]

    texto = leer(CONFIG_JSON)
    antes = json.loads(texto)
    for clave, valor in cambios.items():
        texto = poner_en_json(texto, clave, valor)
    # El resultado tiene que ser justo lo de antes con esos cambios
    if json.loads(texto) != {**antes, **cambios}:
        raise ErrorSimulacion("config.json: no se han podido aplicar los cambios")
    escribir(CONFIG_JSON, texto)


def generar_ini(config, total_uavs, num_uavs, host, puerto, prefijo):
    """Escribe omnetpp_ccc.ini: omnetpp.ini con la flota y el broker ajustados."""
    texto = leer(OMNET_INI)

    def cambia(patron, nuevo, que):
        nonlocal texto
        texto, n = re.subn(patron, nuevo, texto, flags=re.M)
        if n != 1:
            raise ErrorSimulacion(f"omnetpp.ini: esperaba una linea de {que} y hay {n}")

    if config == "General":
        # Un gNodeB por UAV y, en la ultima posicion, la torre fija
        m = re.search(r"^\*\.numGnb\s*=\s*\$\{N=(\d+)\}", texto, re.M)
        if not m:
            raise ErrorSimulacion("omnetpp.ini: no encuentro *.numGnb = ${N=...}")
        torre = int(m.group(1)) - 1
        fijos = re.findall(r'^\*\.gNodeB\[(\d+)\]\.mobility\.typename\s*=\s*"StationaryMobility"',
                           texto, re.M)
        if fijos not in ([], [str(torre)]):
            raise ErrorSimulacion(f"omnetpp.ini: la torre fija tiene que ser gNodeB[{torre}] "
                                  f"(numGnb - 1) y es {fijos}")
        n = total_uavs + len(fijos)
        cambia(r"^(\*\.numGnb\s*=\s*\$\{N=)\d+\}", rf"\g<1>{n}}}", "numGnb")
        if fijos:
            texto = re.sub(rf"^\*\.gNodeB\[{torre}\]", f"*.gNodeB[{n - 1}]", texto, flags=re.M)
    elif config == "IABCobertura":
        cambia(r"^(\*\.numUavs\s*=\s*\$\{U=)\d+\}", rf"\g<1>{total_uavs}}}", "numUavs")
    elif config == "IAB":
        # Puestos de la cadena: las parejas de relevo no cuentan
        cambia(r"^(\*\.numRelays\s*=\s*\$\{R=)\d+\}", rf"\g<1>{num_uavs}}}", "numRelays")

    cambia(r'^(\*\.server\.app\[1\]\.brokerHost\s*=\s*)"[^"]*"', rf'\g<1>"{host}"', "brokerHost")
    cambia(r"^(\*\.server\.app\[1\]\.brokerPort\s*=\s*)\d+",
           rf'\g<1>{puerto}\n*.server.app[1].topicPrefix = "{prefijo}"', "brokerPort")
    escribir(OMNET_INI_CCC, "# GENERADO por conf-adapter.py en cada lanzamiento: no editar.\n" + texto)


class FicherosOriginales:
    """Guarda config.json y omnetpp.ini antes de lanzar y los devuelve a como
    estaban al terminar. La copia va a disco, asi que si el adaptador muere de
    golpe se recuperan en el siguiente arranque."""

    RUTA = os.path.join(LOGS, "restaurar.json")
    FICHEROS = (CONFIG_JSON, OMNET_INI)

    @staticmethod
    def _huella(texto):
        return hashlib.sha256(texto.encode()).hexdigest()

    def guardar(self):
        self.datos = {f: {"antes": leer(f), "despues": None} for f in self.FICHEROS}
        escribir(self.RUTA, json.dumps(self.datos))

    def marcar(self):
        """Los cambios estan hechos: si luego el fichero no coincide con esto,
        es que lo ha editado alguien."""
        for f, d in self.datos.items():
            d["despues"] = self._huella(leer(f))
        escribir(self.RUTA, json.dumps(self.datos))

    def restaurar(self):
        if not os.path.isfile(self.RUTA):
            return
        for f, d in json.loads(leer(self.RUTA)).items():
            actual = leer(f)
            if actual == d["antes"]:
                continue
            if d["despues"] is None or self._huella(actual) == d["despues"]:
                escribir(f, d["antes"])
                log(f"{os.path.basename(f)} restaurado")
            else:
                copia = f + ".antes_ccc"
                escribir(copia, d["antes"])
                log(f"AVISO: {os.path.basename(f)} se ha editado durante la simulacion: no lo toco. "
                    f"La version anterior queda en {os.path.basename(copia)}")
        os.remove(self.RUTA)


# ================================== PROCESOS ===================================

class Proceso:
    """Proceso en su propio grupo, para poder parar tambien a sus hijos (SUMO)."""

    def __init__(self, nombre, orden, carpeta, entorno, carpeta_log, entrada=None):
        self.nombre = nombre
        self.ruta_log = os.path.join(carpeta_log, f"{nombre}.log")
        self.salida = open(self.ruta_log, "wb")
        self.salida.write(("$ " + " ".join(shlex.quote(o) for o in orden) + "\n\n").encode())
        self.salida.flush()
        try:
            self.p = subprocess.Popen(
                orden, cwd=carpeta, env=entorno, stdout=self.salida, stderr=subprocess.STDOUT,
                stdin=subprocess.PIPE if entrada else subprocess.DEVNULL, start_new_session=True)
        except OSError as e:
            self.salida.close()
            raise ErrorSimulacion(f"No se ha podido lanzar {nombre}: {e}")
        if entrada:
            self.p.stdin.write(entrada)
            self.p.stdin.close()
        log(f"{nombre} lanzado (pid {self.p.pid})")

    @property
    def codigo(self):
        return self.p.poll()

    def texto_log(self, maximo=200000):
        with open(self.ruta_log, "rb") as f:
            f.seek(0, os.SEEK_END)
            f.seek(max(0, f.tell() - maximo))
            return f.read().decode("utf-8", errors="replace")

    def motivo(self):
        """Linea del log que mejor explica por que ha terminado."""
        lineas = [l.strip() for l in self.texto_log().splitlines()[1:] if l.strip()]
        for patron in (r"<!>", r"UNEXPECTED ERROR", r"\bERROR\b", r"^\w*(Error|Exception)\b"):
            for l in reversed(lineas):
                if re.search(patron, l):
                    return l[-300:]
        return lineas[-1][-300:] if lineas else "sin salida"

    def _senal(self, s):
        try:
            os.killpg(self.p.pid, s)
        except (ProcessLookupError, PermissionError):
            pass

    def terminar(self, pasos):
        """pasos: [(senal o None, segundos de espera), ...]. None solo espera."""
        for senal, espera in pasos:
            if self.codigo is not None:
                break
            if senal is not None:
                self._senal(senal)
            try:
                self.p.wait(espera)
            except subprocess.TimeoutExpired:
                pass
        self._senal(signal.SIGKILL)      # lo que quede del grupo
        self.p.wait()
        self.salida.close()


# ================================== ADAPTADOR ==================================

class ConfAdapter:

    def __init__(self):
        self.host = os.environ.get("PRISMAS_MQTT_HOST", "138.4.1.40")
        self.puerto = int(os.environ.get("PRISMAS_MQTT_PORT", "41883"))
        self.prefijo = os.environ.get("PRISMAS_MQTT_PREFIX", "prismas").rstrip("/")
        p = self.prefijo
        self.t_algoritmo = f"{p}/dt/algorithm"
        self.t_conf = f"{p}/simu/conf"
        self.t_control = f"{p}/simu/control"
        self.t_status = f"{p}/simu/status"
        self.t_caps = f"{p}/simu/capabilities"
        self.t_telemetria = f"{p}/omnet/#"

        self.ordenes = queue.Queue()     # las atiende solo el hilo principal
        self.algoritmo = None            # ultimo valor de dt/algorithm
        self.vistos = deque(maxlen=200)  # command_id ya atendidos
        self.esperando_telemetria = False
        self.hay_telemetria = threading.Event()
        self.cerrojo = threading.Lock()
        self.estado = {"simulator": "online", "sim": "stopped", "conf": None, "algorithm": None,
                       "since": None, "error": None, "command_id": None,
                       "map": None, "detail": None}
        self.caps = capacidades()
        self.procesos = {}
        self.originales = FicherosOriginales()

        self.cliente = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2,
                                   client_id=f"{p}-conf-adapter-{os.getpid()}")
        usuario = os.environ.get("PRISMAS_MQTT_USER", "")
        if usuario:
            self.cliente.username_pw_set(usuario, os.environ.get("PRISMAS_MQTT_PASS", ""))
        self.cliente.will_set(self.t_status, json.dumps({"simulator": "offline"}), qos=1, retain=True)
        self.cliente.reconnect_delay_set(min_delay=1, max_delay=10)
        self.cliente.on_connect = self._al_conectar
        self.cliente.on_disconnect = self._al_desconectar
        self.cliente.on_message = self._al_recibir

    # ------------------------------------------------------------------- MQTT

    def _al_conectar(self, cliente, userdata, flags, codigo, propiedades):
        if codigo.is_failure:
            log(f"El broker rechazo la conexion: {codigo}")
            return
        cliente.subscribe([(self.t_algoritmo, 1), (self.t_conf, 1), (self.t_control, 1)])
        if self.esperando_telemetria:
            cliente.subscribe(self.t_telemetria, qos=0)
        self._publicar_capacidades()
        self.publicar()
        log(f"Conectado a {self.host}:{self.puerto}. Esperando ordenes en '{self.t_conf}'")

    def _al_desconectar(self, cliente, userdata, flags, codigo, propiedades):
        if codigo.is_failure:
            log(f"Conexion con el broker perdida ({codigo}); reintentando...")

    def _al_recibir(self, cliente, userdata, msg):
        # Hilo de paho: aqui solo se apunta lo que llega
        if msg.topic == self.t_algoritmo:
            self.algoritmo = msg.payload.decode("utf-8", errors="replace").strip() or None
            return
        if msg.topic not in (self.t_conf, self.t_control):
            self.hay_telemetria.set()
            return
        if msg.retain:
            log(f"Ignoro un mensaje retenido en {msg.topic}: no es una orden nueva")
            return
        try:
            datos = json.loads(msg.payload.decode("utf-8"))
        except ValueError:
            datos = None
        if not isinstance(datos, dict):
            log(f"Ignoro un mensaje en {msg.topic} que no es un objeto JSON")
            return
        if msg.topic == self.t_conf:
            # El algoritmo se fija al llegar la orden
            self.ordenes.put(("conf", datos, datos.get("algorithm", self.algoritmo)))
        elif datos.get("action") == "stop":
            self.ordenes.put(("stop", datos, None))
        elif datos.get("action") == "generate_map":
            self.ordenes.put(("generar", datos, None))
        elif datos.get("action") == "rename_map":
            self.ordenes.put(("renombrar", datos, None))
        elif datos.get("action") == "delete_map":
            self.ordenes.put(("borrar", datos, None))
        else:
            log(f"Accion desconocida: {datos.get('action')!r}")

    def _publicar_capacidades(self):
        self.cliente.publish(self.t_caps, json.dumps(self.caps), qos=1, retain=True)

    def publicar(self, **cambios):
        with self.cerrojo:
            anterior = self.estado["sim"]
            self.estado.update(cambios)
            mensaje = json.dumps(self.estado)
            sim, error = self.estado["sim"], self.estado["error"]
        # Sin conexion no se encola: al reconectar se publica el estado actual
        if self.cliente.is_connected():
            self.cliente.publish(self.t_status, mensaje, qos=1, retain=True)
        if cambios and (sim != anterior or error):
            log(f"Estado: {sim}" + (f" ({error})" if error else ""))

    # ---------------------------------------------------------------- ordenes

    def _repetida(self, datos):
        """QoS 1 puede entregar dos veces la misma orden."""
        cid = datos.get("command_id")
        if cid is None:
            return False
        if cid in self.vistos:
            return True
        self.vistos.append(cid)
        return False

    def _atender(self):
        """Ordenes que llegan con una simulacion en marcha."""
        while True:
            try:
                tipo, datos, _ = self.ordenes.get_nowait()
            except queue.Empty:
                return
            if self._repetida(datos):
                continue
            if tipo == "stop":
                self.publicar(command_id=datos.get("command_id"))
                raise Parar
            log(f"Hay una simulacion en marcha: ignoro la orden ({tipo})")

    def bucle(self):
        self.originales.restaurar()      # por si el adaptador murio a medias
        self._borrar_mapas_a_medias()
        self.cliente.connect_async(self.host, self.puerto, keepalive=30)
        self.cliente.loop_start()
        ultima_revision = time.monotonic()
        while True:
            try:
                tipo, datos, algoritmo = self.ordenes.get(timeout=1)
            except queue.Empty:
                if time.monotonic() - ultima_revision > 5:      # mapas nuevos
                    ultima_revision = time.monotonic()
                    self._revisar_capacidades()
                continue
            if self._repetida(datos):
                continue
            if tipo == "stop":
                self.publicar(sim="stopped", conf=None, algorithm=None, since=None, error=None,
                              command_id=datos.get("command_id"))
            elif tipo == "generar":
                self._generar_mapa(datos)
            elif tipo in ("renombrar", "borrar"):
                self._gestionar_mapa(tipo, datos)
            else:
                self._revisar_capacidades()
                self._lanzamiento(datos, algoritmo)

    def _revisar_capacidades(self):
        try:
            caps = capacidades()
        except (OSError, ValueError) as e:       # config.json a medio editar
            log(f"AVISO: no puedo leer config.json: {e}")
            return
        if caps != self.caps:
            self.caps = caps
            if self.cliente.is_connected():
                self._publicar_capacidades()
            log(f"Capacidades actualizadas. Mapas: {', '.join(caps['maps'])}")

    # ---------------------------------------------------------- generar mapa

    def _borrar_mapas_a_medias(self):
        """Mapas que se estaban generando cuando se cerro el adaptador."""
        if not os.path.isdir(ESCENARIOS):
            return
        for d in os.listdir(ESCENARIOS):
            if (os.path.exists(os.path.join(ESCENARIOS, d, MARCA_GENERANDO))
                    or d.startswith((".renombrando_", ".borrando_"))):
                shutil.rmtree(os.path.join(ESCENARIOS, d), ignore_errors=True)
                log(f"Borrado el mapa {d}, que se quedo a medias")

    def _generar_mapa(self, datos):
        """Crea escenarios/<map> con preparar_mapa.py. No lanza la simulacion."""
        cid = datos.get("command_id")
        try:
            if not cid:
                raise ErrorSimulacion("Falta command_id")
            nombre, bbox = validar_generacion(datos)
        except ErrorSimulacion as e:
            self.publicar(sim="error", conf=None, algorithm=None, since=None, error=str(e),
                          command_id=cid, map=None, detail=None)
            return

        log(f"Generando el mapa {nombre} en {bbox}")
        self.publicar(sim="generating_map", conf=None, algorithm=None, since=ahora(), error=None,
                      command_id=cid, map=nombre, detail="Preparando")
        carpeta = os.path.join(ESCENARIOS, nombre)
        os.makedirs(carpeta)
        open(os.path.join(carpeta, MARCA_GENERANDO), "w").close()
        entorno = dict(os.environ, PYTHONUNBUFFERED="1")
        # Bases y arista de insercion para la flota mas grande que se puede
        # elegir, para que el mapa valga para cualquier configuracion
        orden = [PYTHON_PLUGIN, PREPARAR_MAPA, "--bbox=" + ",".join(f"{v:.6f}" for v in bbox),
                 "--nombre", nombre, "--uavs", str(PARAMS["num_uavs"]["max"]), "--relevo",
                 "--tiempo-validacion", str(TIEMPO_VALIDACION_MAPA)]
        error, parado, p = None, None, None
        try:
            p = Proceso("generar-mapa", orden, REPO, entorno, self._carpeta_log())
            limite = time.monotonic() + ESPERA_GENERAR
            paso = None
            while p.codigo is None:
                parado = self._atender_generando()
                if parado is not None:
                    break
                if time.monotonic() > limite:
                    raise ErrorSimulacion(f"Tiempo agotado ({ESPERA_GENERAR} s) generando el mapa")
                nuevo = self._paso_mapa(p, paso)
                if nuevo != paso:
                    paso = nuevo
                    self.publicar(detail=paso)
                time.sleep(0.5)
            if parado is None and p.codigo != 0:
                raise ErrorSimulacion(f"No se ha podido generar el mapa {nombre}: {p.motivo()}")
        except ErrorSimulacion as e:
            error = str(e)
        except Exception as e:
            error = f"Error interno del conf-adapter: {type(e).__name__}: {e}"
        finally:
            _senales(signal.SIG_IGN)
            try:
                if p is not None:
                    p.terminar([(signal.SIGTERM, 5)])
                if error or parado is not None or p is None or p.codigo != 0:
                    shutil.rmtree(carpeta, ignore_errors=True)
                else:
                    os.remove(os.path.join(carpeta, MARCA_GENERANDO))
            finally:
                _senales(_interrumpir)

        if parado is not None:
            log(f"Generacion del mapa {nombre} cancelada")
            self.publicar(sim="stopped", since=None, error=None, command_id=parado,
                          map=None, detail=None)
        elif error:
            self.publicar(sim="error", since=None, error=error, map=None, detail=None)
        else:
            log(f"Mapa {nombre} generado")
            # Primero la lista con el mapa nuevo y luego el estado: el CCC
            # selecciona el mapa al ver su command_id
            self._revisar_capacidades()
            self.publicar(sim="stopped", since=None, error=None, map=None, detail=None)

    def _gestionar_mapa(self, tipo, datos):
        """rename_map y delete_map. Si falla, el mapa queda como estaba."""
        cid = datos.get("command_id")
        viejo, nuevo = datos.get("map"), datos.get("new_name")
        try:
            if not cid:
                raise ErrorSimulacion("Falta command_id")
            self._revisar_capacidades()
            if viejo not in self.caps["maps"]:
                raise ErrorSimulacion(f"Mapa no disponible: {viejo!r}")
            if viejo in self.caps["map_management"]["protected"]:
                raise ErrorSimulacion(f"El mapa {viejo} esta protegido (esta en git)")
            activo = mapa_activo() == viejo
            carpeta = os.path.join(ESCENARIOS, viejo)
            if tipo == "renombrar":
                comprobar_nombre_nuevo(nuevo)
                tmp = os.path.join(ESCENARIOS, f".renombrando_{nuevo}")
                try:
                    copiar_renombrado(viejo, nuevo, tmp)
                    os.rename(tmp, os.path.join(ESCENARIOS, nuevo))
                finally:
                    shutil.rmtree(tmp, ignore_errors=True)
                if activo:
                    try:
                        activar_mapa(nuevo)
                    except ErrorSimulacion:
                        shutil.rmtree(os.path.join(ESCENARIOS, nuevo), ignore_errors=True)
                        raise
                shutil.rmtree(carpeta)
                log(f"Mapa {viejo} renombrado a {nuevo}" + (" (activado)" if activo else ""))
            else:
                papelera = os.path.join(ESCENARIOS, f".borrando_{viejo}")
                os.rename(carpeta, papelera)
                if activo:
                    quedan = mapas()
                    otro = "madrid" if "madrid" in quedan else (quedan[0] if quedan else None)
                    try:
                        if otro:
                            activar_mapa(otro)
                    except ErrorSimulacion:
                        os.rename(papelera, carpeta)
                        raise
                    log(f"Borrado el mapa activo {viejo}; ahora esta activo {otro}")
                else:
                    log(f"Mapa {viejo} borrado")
                shutil.rmtree(papelera, ignore_errors=True)
        except ErrorSimulacion as e:
            self.publicar(sim="error", conf=None, algorithm=None, since=None, error=str(e),
                          command_id=cid, map=None, detail=None)
            return
        except Exception as e:
            self.publicar(sim="error", conf=None, algorithm=None, since=None,
                          error=f"Error interno del conf-adapter: {type(e).__name__}: {e}",
                          command_id=cid, map=None, detail=None)
            return
        # Primero la lista nueva y luego el estado, como al generar
        self._revisar_capacidades()
        self.publicar(sim="stopped", conf=None, algorithm=None, since=None, error=None,
                      command_id=cid, map=None, detail=None)

    def _atender_generando(self):
        """Ordenes mientras se genera un mapa. Devuelve el command_id del stop."""
        while True:
            try:
                tipo, datos, _ = self.ordenes.get_nowait()
            except queue.Empty:
                return None
            if self._repetida(datos):
                continue
            if tipo == "stop":
                return datos.get("command_id")
            log("Se esta generando un mapa: ignoro la orden")

    @staticmethod
    def _paso_mapa(p, anterior):
        paso = anterior
        for linea in p.texto_log(20000).splitlines():
            if not linea.startswith("[Mapa]"):
                continue
            for patron, texto in PASOS_MAPA:
                if re.search(patron, linea):
                    paso = texto
            m = re.search(r"validando\.\.\. t = (\d+) s", linea)
            if m:
                paso = f"Validando en SUMO (t = {m.group(1)} s de {TIEMPO_VALIDACION_MAPA})"
        return paso

    # ------------------------------------------------------------- lanzamiento

    def _lanzamiento(self, datos, algoritmo):
        """Una simulacion completa, de 'starting' a 'stopped' o 'error'."""
        cid = datos.get("command_id")
        conf = {k: v for k, v in datos.items() if k not in ("command_id", "at")}
        try:
            if not cid:
                raise ErrorSimulacion("Falta command_id")
            params = validar(conf, algoritmo, self.caps)
        except ErrorSimulacion as e:
            self.publicar(sim="error", conf=None, algorithm=None, since=None, error=str(e),
                          command_id=cid)
            return

        log(f"Lanzando con '{algoritmo}': {json.dumps(conf, ensure_ascii=False)}")
        self.publicar(sim="starting", conf=conf, algorithm=algoritmo, since=ahora(), error=None,
                      command_id=cid)
        error = None
        try:
            self._arrancar(conf["map"], params, algoritmo)
            self.publicar(sim="running", since=ahora())
            self._vigilar()
        except Parar:
            pass
        except ErrorSimulacion as e:
            error = str(e)
        except Exception as e:
            error = f"Error interno del conf-adapter: {type(e).__name__}: {e}"
        finally:
            # Tambien con Ctrl+C. Mientras se cierra, otro Ctrl+C no interrumpe
            _senales(signal.SIG_IGN)
            try:
                self.publicar(sim="stopping")
                self._cerrar()
            finally:
                _senales(_interrumpir)
        self._descartar_ordenes()
        if error:
            self.publicar(sim="error", error=error)
        else:
            self.publicar(sim="stopped", conf=None, algorithm=None, since=None, error=None)

    def _descartar_ordenes(self):
        """Lo que haya llegado mientras se cerraba."""
        while True:
            try:
                tipo, datos, _ = self.ordenes.get_nowait()
            except queue.Empty:
                return
            self._repetida(datos)
            if tipo != "stop":
                log("Ignoro una orden que ha llegado mientras se cerraba la simulacion")

    def _esperar(self, condicion, segundos, que):
        limite = time.monotonic() + segundos
        while not condicion():
            self._atender()
            for p in self.procesos.values():
                if p.codigo is not None:
                    raise ErrorSimulacion(f"{p.nombre} ha terminado al arrancar "
                                          f"(codigo {p.codigo}): {p.motivo()}")
            if time.monotonic() > limite:
                raise ErrorSimulacion(f"Tiempo agotado ({segundos} s) esperando a {que}")
            time.sleep(0.2)

    def _arrancar(self, mapa, params, algoritmo):
        for puerto in (PUERTO_OMNET, PUERTO_PLUGIN):
            if puerto_abierto(puerto):
                raise ErrorSimulacion(f"El puerto {puerto} esta ocupado: hay otro "
                                      f"sumo-launchd-multi abierto. Cierralo y vuelve a lanzar")
        config, script, opciones = ALGORITMOS[algoritmo]
        num = params["num_uavs"]
        total = 2 * num if params["battery_relay"] else num
        carpeta_log = self._carpeta_log()

        entorno = dict(os.environ)
        entorno.update({
            "PYTHONUNBUFFERED": "1",
            "PRISMAS_MQTT_HOST": self.host,
            "PRISMAS_MQTT_PORT": str(self.puerto),
            "PRISMAS_MQTT_PREFIX": self.prefijo,
            "PRISMAS_FLEET_SLOTS": str(num),
        })

        # 1) Ficheros de configuracion
        self.originales.guardar()
        self._activar_mapa(mapa, entorno, carpeta_log)
        traducir_config(params, self.host, self.puerto)
        self.originales.marcar()
        generar_ini(config, total, num, self.host, self.puerto, self.prefijo)
        log(f"Configuracion lista: mapa {mapa}, [{config}], {num} UAVs en servicio, {total} en total")

        # 2) Procesos. El "\n" contesta al "Presiona Enter para cerrar" del gemelo
        def lanzar(nombre, orden, carpeta, entrada=None):
            self.procesos[nombre] = Proceso(nombre, orden, carpeta, entorno, carpeta_log, entrada)

        self.hay_telemetria.clear()
        self.esperando_telemetria = True
        self.cliente.subscribe(self.t_telemetria, qos=0)
        try:
            lanzar("gemelo", [PYTHON_GEMELO, script, *opciones], DT_DIR, entrada=b"\n")
            lanzar("sumo-launchd", [PYTHON_PLUGIN, LAUNCHD, "-c", ruta_sumo()], REPO)
            self._esperar(lambda: puerto_abierto(PUERTO_OMNET), ESPERA_LAUNCHD, "sumo-launchd-multi")
            lanzar("omnet", [OMNET_EXE, "-u", "Cmdenv", "-c", config, "-r", "0",
                             "-n", ":".join(NED_PATH), "-x", NED_EXCLUIDOS,
                             f"--result-dir={OMNET_RESULTADOS}", os.path.basename(OMNET_INI_CCC)],
                   LAUNCH_DIR)
            # sumo-launchd-multi abre el puerto del plugin cuando OMNeT++ ya ha
            # conectado y SUMO esta en marcha
            self._esperar(lambda: puerto_abierto(PUERTO_PLUGIN), ESPERA_SUMO, "OMNeT++ y SUMO")
            # Agg: con "Optimization Mode" el plugin ensena el mapa de calor con
            # plt.show() y no sigue hasta que se cierra la ventana. Asi solo lo
            # guarda en snr_heatmap.png
            entorno["MPLBACKEND"] = "Agg"
            lanzar("plugin", [PYTHON_PLUGIN, "main_.py"], PLUGIN_DIR)
            self._esperar(self.hay_telemetria.is_set, ESPERA_TELEMETRIA, "la primera telemetria")
        finally:
            self.esperando_telemetria = False
            self.cliente.unsubscribe(self.t_telemetria)

    def _activar_mapa(self, mapa, entorno, carpeta_log):
        p = Proceso("mapa", [PYTHON_PLUGIN, PREPARAR_MAPA, "--activar-existente", mapa],
                    REPO, entorno, carpeta_log)
        try:
            while p.codigo is None:
                self._atender()
                time.sleep(0.2)
            if p.codigo != 0:
                raise ErrorSimulacion(f"No se ha podido activar el mapa {mapa}: {p.motivo()}")
        finally:
            p.terminar([(signal.SIGTERM, 3)])

    def _vigilar(self):
        """Vuelve cuando la simulacion acaba bien; si no, lanza el motivo."""
        while all(p.codigo is None for p in self.procesos.values()):
            self._atender()
            time.sleep(0.5)
        primero = next(p for p in self.procesos.values() if p.codigo is not None)
        # Al terminar uno caen los demas: se les deja un momento antes de juzgar
        time.sleep(3)
        omnet, plugin = self.procesos["omnet"], self.procesos["plugin"]
        # El plugin sale siempre con codigo 0, asi que se mira su log
        texto = plugin.texto_log()
        if "UNEXPECTED ERROR" in texto:
            raise ErrorSimulacion(f"El plugin ha fallado: {plugin.motivo()}")
        if omnet.codigo == 0 or "run_simulation finished" in texto:
            log("La simulacion ha llegado al final")
            return
        if omnet.codigo is not None:     # si cae OMNeT++, el plugin cae detras
            primero = omnet
        raise ErrorSimulacion(f"{primero.nombre} ha terminado con codigo {primero.codigo}: "
                              f"{primero.motivo()}")

    def _cerrar(self):
        ps, self.procesos = self.procesos, {}
        # OMNeT++ primero, con los demas vivos, para que guarde sus resultados.
        # Al irse el, el plugin suele terminar solo. El gemelo, el ultimo: con
        # SIGINT genera su informe.
        pasos = (
            ("omnet", [(signal.SIGINT, 10), (signal.SIGTERM, 3)]),
            ("plugin", [(None, 5), (signal.SIGTERM, 3)]),
            ("sumo-launchd", [(signal.SIGTERM, 3)]),
            ("gemelo", [(signal.SIGINT, 30), (signal.SIGTERM, 3)]),
        )
        for nombre, senales in pasos:
            if nombre in ps:
                ps[nombre].terminar(senales)
                log(f"{nombre} cerrado")
        self.originales.restaurar()

    def _carpeta_log(self):
        base = f"{datetime.now():%Y%m%d_%H%M%S}"
        carpeta = os.path.join(LOGS, base)
        n = 1
        while os.path.exists(carpeta):
            n += 1
            carpeta = os.path.join(LOGS, f"{base}_{n}")
        os.makedirs(carpeta)
        viejas = sorted(d for d in os.listdir(LOGS) if re.fullmatch(r"\d{8}_\d{6}(_\d+)?", d))
        for d in viejas[:-LOGS_QUE_SE_GUARDAN]:
            shutil.rmtree(os.path.join(LOGS, d), ignore_errors=True)
        log(f"Logs en {os.path.relpath(carpeta, REPO)}")
        return carpeta

    def salir(self):
        # Se publica a mano: el Last Will solo salta si la conexion se cae
        if self.cliente.is_connected():
            self.cliente.publish(self.t_status, json.dumps({"simulator": "offline"}),
                                 qos=1, retain=True).wait_for_publish(5)
        self.cliente.disconnect()
        self.cliente.loop_stop()


# ==================================== MAIN =====================================

def ruta_sumo():
    return shutil.which("sumo") or os.path.join(os.environ.get("SUMO_HOME", ""), "bin", "sumo")


def comprobar_entorno():
    """Devuelve la lista de problemas que impedirian lanzar."""
    mal = []
    for ruta in (CONFIG_JSON, OMNET_INI, LAUNCHD, PREPARAR_MAPA, OMNET_EXE, *NED_PATH,
                 *{os.path.join(DT_DIR, s) for _, s, _ in ALGORITMOS.values()}):
        if not os.path.exists(ruta):
            mal.append(f"No existe {ruta}")
    if not os.path.isdir(os.environ.get("SUMO_HOME", "")):
        mal.append("SUMO_HOME no esta definido o no existe (lo necesita preparar_mapa.py)")
    if not os.path.isfile(ruta_sumo()):
        mal.append("No encuentro el ejecutable sumo (ni en el PATH ni en SUMO_HOME/bin)")
    if not os.environ.get("DISPLAY"):
        mal.append("No hay DISPLAY: abrelo desde una terminal de la sesion grafica (Tkinter)")
    for python, modulos in (
            (PYTHON_PLUGIN, "paho.mqtt traci sumolib numpy ujson PIL matplotlib tkinter"),
            (PYTHON_GEMELO, "paho.mqtt networkx numpy matplotlib sklearn tkinter")):
        if not os.path.exists(python):
            mal.append(f"No existe {python}")
            continue
        prueba = ("import importlib.util, sys\n"
                  "def falta(m):\n"
                  "    try: return importlib.util.find_spec(m) is None\n"
                  "    except ImportError: return True\n"
                  "print(*[m for m in sys.argv[1:] if falta(m)])")
        p = subprocess.run([python, "-c", prueba, *modulos.split()], capture_output=True, text=True)
        if p.returncode != 0 or p.stdout.strip():
            mal.append(f"A {python} le faltan modulos: {p.stdout.strip() or p.stderr.strip()[-200:]}")
    if not mapas():
        mal.append(f"No hay ningun mapa completo en {ESCENARIOS}")
    return mal


def _interrumpir(signum, frame):
    raise KeyboardInterrupt


def _senales(manejador):
    for s in (signal.SIGINT, signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, manejador)


def main():
    ap = argparse.ArgumentParser(description="Configura y lanza la simulacion de PRISMAS desde el CCC")
    ap.add_argument("--comprobar", action="store_true", help="revisa el entorno y sale")
    args = ap.parse_args()

    cargar_mqtt_env()
    problemas = comprobar_entorno()
    for p in problemas:
        log(f"PROBLEMA: {p}")
    if problemas:
        sys.exit(1)
    if args.comprobar:
        log("Entorno correcto. Mapas: " + ", ".join(mapas()))
        return

    os.makedirs(LOGS, exist_ok=True)
    cerrojo = open(os.path.join(LOGS, "conf-adapter.lock"), "w")
    try:
        fcntl.flock(cerrojo, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        sys.exit("[ConfAdapter] Ya hay otro conf-adapter abierto en esta maquina")

    _senales(_interrumpir)
    adaptador = ConfAdapter()
    try:
        adaptador.bucle()
    except KeyboardInterrupt:
        log("Cerrando...")
    finally:
        adaptador.salir()


if __name__ == "__main__":
    main()
