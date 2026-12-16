#!/usr/bin/env python3
"""
preparar_mapa.py - Genera un escenario SUMO listo para PRISMAS a partir de un
mapa cualquiera (zona elegida en el osmWebWizard, fichero OSM, recuadro
lon/lat o red .net.xml ya hecha).

Reproduce lo que se hizo a mano con el escenario de Madrid y comprueba las
restricciones que impone que los UAVs sean vehiculos de SUMO:

  - Los UAVs se insertan con traci.vehicle.add() sobre una ruta "dummy" de una
    sola arista. Esa arista no puede ser interna (":..."), tiene que caber la
    flota entera (2N con relevo) y conviene que no la usen los coches. El
    script elige una y la deja en config.json como "UAV Spawn Edge".
  - moveToXY(keepRoute=2) "pega" el UAV a un carril si esta a menos de ~medio
    ancho de carril. Un UAV quieto sobre un carril de coches (por ejemplo en
    STANDBY en su base) bloquea el trafico para siempre, porque
    time-to-teleport = -1. Por eso las bases se colocan lejos de cualquier
    carril que admita coches (--dist-carretera) y se comprueba en SUMO que el
    UAV no queda pegado a ningun carril.
  - Con time-to-teleport = -1 un atasco en un cruce no se deshace nunca. La
    validacion ejecuta el escenario completo y avisa si quedan coches parados.
  - Todo lo que depende del tamano del mapa (playground de OMNeT++, posicion
    de espera de los gNodeB, limites xmin/xmax/ymin/ymax del plugin, area del
    gemelo) se calcula a partir de los limites de la red y el margen de Veins.

Que genera (en --salida, por defecto escenarios/<nombre>/ en la raiz del repo):
  <nombre>.net.xml, .poly.xml, .vtypes.xml, .trips.xml, .rou.xml
  <nombre>.sumocfg y <nombre>_sin_coches.sumocfg
  launch.xml y launch_sin_coches.xml   (rutas relativas a omnetpp/launch)
  mapa.ini                             (lineas del omnetpp.ini que dependen del mapa)
  config_fragmento.json                (claves de config.json que dependen del mapa;
                                        copiarlas a mano en SUMO-UAV-Py/config.json)
  informe.md                           (valores calculados y resultado de la validacion)

Uso (desde la raiz del repositorio PRISMAS):
  python3 herramientas/preparar_mapa.py --wizard --nombre valencia --activar
  python3 herramientas/preparar_mapa.py --activar-existente madrid
  python3 herramientas/preparar_mapa.py --wizard --nombre valencia
  python3 herramientas/preparar_mapa.py --osm mapa.osm --nombre valencia --uavs 3
  python3 herramientas/preparar_mapa.py --bbox -0.382,39.465,-0.365,39.478 --nombre valencia --uavs 3
  python3 herramientas/preparar_mapa.py --net red.net.xml --nombre prueba --uavs 3

Requiere SUMO (probado con 1.22) con SUMO_HOME definido, y numpy.
No modifica ningun fichero existente: solo escribe en la carpeta de salida.
config.json solo se lee (para sacar "Number of UAVs" y "Relay Mode").
"""

import argparse
import json
import math
import os
import shutil
import subprocess
import sys
import time
import xml.etree.ElementTree as ET

import numpy as np


# ---------------------------------------------------------------- SUMO

def sumo_home():
    home = os.environ.get("SUMO_HOME")
    if home and os.path.isdir(home):
        return home
    try:
        import sumo  # paquete pip eclipse-sumo
        return sumo.SUMO_HOME
    except ImportError:
        pass
    sys.exit("[Mapa] ERROR: define SUMO_HOME (p. ej. export SUMO_HOME=~/sumo-1.22.0)")


SUMO_HOME = sumo_home()
sys.path.append(os.path.join(SUMO_HOME, "tools"))
import sumolib  # noqa: E402
import traci    # noqa: E402


def sumo_bin(name):
    path = os.path.join(SUMO_HOME, "bin", name)
    if os.path.isfile(path) or os.path.isfile(path + ".exe"):
        return path
    found = shutil.which(name)
    if found:
        return found
    sys.exit(f"[Mapa] ERROR: no encuentro el ejecutable '{name}' de SUMO")


def run(cmd, desc):
    print(f"[Mapa] {desc}...")
    res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if res.returncode != 0:
        print(res.stdout[-4000:])
        sys.exit(f"[Mapa] ERROR en: {desc}")
    return res.stdout


# ---------------------------------------------------------------- red

# Opciones parecidas a las de osmWebWizard y a las del escenario de Madrid
# (sin cambios de sentido, esquinas con detalle 5, limitacion de velocidad en
# giros). --keep-edges.components 1 deja solo la componente conexa mas grande
# para que no haya trozos de red a los que los coches no pueden llegar.
NETCONVERT_OSM_OPTS = [
    "--geometry.remove", "--ramps.guess", "--roundabouts.guess",
    "--junctions.join", "--tls.guess-signals", "--tls.discard-simple",
    "--tls.join", "--tls.default-type", "actuated",
    "--no-turnarounds", "--junctions.corner-detail", "5",
    "--junctions.limit-turn-speed", "5.5",
    "--remove-edges.isolated", "--keep-edges.components", "1",
    "--output.street-names", "--output.original-names",
    "--no-warnings",
]


def download_osm(bbox, out_dir, name, mirrors):
    """bbox = 'oeste,sur,este,norte' en grados (lon,lat,lon,lat)."""
    import osmGet
    prefix = os.path.join(out_dir, name)
    osm = prefix + "_bbox.osm.xml"
    if not osm_get_with_fallback(osmGet.get, ["-b", bbox, "-p", prefix, "-s"], osm, mirrors):
        sys.exit("[Mapa] ERROR: ningun servidor Overpass ha devuelto el mapa. "
                 "Descargalo con Exportar en openstreetmap.org y usa --osm")
    return osm


# Servidor Overpass para descargar OSM. El oficial (overpass-api.de) bloquea
# IPs compartidas con muchas consultas (p. ej. la de la universidad); este es
# uno de los espejos que recomienda el propio osmGet.py de SUMO.
OVERPASS_MIRRORS = [
    "overpass.kumi.systems/api/interpreter",
    "maps.mail.ru/osm/tools/overpass/api/interpreter",
    "overpass.private.coffee/api/interpreter",
    "overpass-api.de/api/interpreter",
]


OSM_API = "https://api.openstreetmap.org/api/0.6/map?bbox={}"


def _osm_api_get(bbox):
    """Pide un recuadro a la API. Devuelve (codigo, datos)."""
    import urllib.error
    import urllib.request
    w, so, e, n = bbox
    url = OSM_API.format(f"{w:.7f},{so:.7f},{e:.7f},{n:.7f}")
    req = urllib.request.Request(url, headers={"User-Agent": "PRISMAS-preparar_mapa/1.0 (SUMO)"})
    for intento in range(3):
        try:
            with urllib.request.urlopen(req, timeout=180) as resp:
                return 200, resp.read()
        except urllib.error.HTTPError as exc:
            if exc.code in (429, 509) and intento < 2:   # limite de uso: esperar y repetir
                time.sleep(10 * (intento + 1))
                continue
            return exc.code, None
        except Exception as exc:
            if intento < 2:
                time.sleep(5)
                continue
            print(f"[Mapa]   fallo: {exc}", flush=True)
            return None, None
    return None, None


def _fetch_tiles(bbox, depth=0, max_depth=6):
    """Descarga el recuadro; si la API dice que es demasiado grande (400: mas
    de 50 000 nodos o mas de 0,25 grados cuadrados), lo parte en 4 y
    descarga cada trozo."""
    code, data = _osm_api_get(bbox)
    if code == 200 and data and b"<osm" in data[:500]:
        return [data]
    if code == 400 and depth < max_depth:
        w, so, e, n = bbox
        mx, my = (w + e) / 2, (so + n) / 2
        if depth == 0:
            print("[Mapa]   zona demasiado grande para una sola peticion: la descargo por trozos",
                  flush=True)
        out = []
        for i, sub in enumerate([(w, so, mx, my), (mx, so, e, my), (w, my, mx, n), (mx, my, e, n)]):
            got = _fetch_tiles(sub, depth + 1, max_depth)
            if got is None:
                return None
            out += got
            if depth == 0:
                print(f"[Mapa]   trozo {i + 1}/4 descargado", flush=True)
        return out
    print(f"[Mapa]   {code}", flush=True)
    return None


def _merge_osm(chunks):
    """Une varios ficheros OSM en uno sin duplicados. La API devuelve las vias
    que cruzan el borde de un trozo enteras, asi que la union queda completa."""
    import xml.etree.ElementTree as ET2
    elems = {"node": {}, "way": {}, "relation": {}}
    b = [180.0, 90.0, -180.0, -90.0]
    for data in chunks:
        root = ET2.fromstring(data)
        for el in root:
            if el.tag == "bounds":
                b = [min(b[0], float(el.get("minlon"))), min(b[1], float(el.get("minlat"))),
                     max(b[2], float(el.get("maxlon"))), max(b[3], float(el.get("maxlat")))]
            elif el.tag in elems:
                elems[el.tag].setdefault(el.get("id"), el)
    parts = [b'<?xml version="1.0" encoding="UTF-8"?>\n<osm version="0.6" generator="preparar_mapa">\n',
             f'  <bounds minlat="{b[1]}" minlon="{b[0]}" maxlat="{b[3]}" maxlon="{b[2]}"/>\n'.encode()]
    for tag in ("node", "way", "relation"):
        for _, el in sorted(elems[tag].items(), key=lambda kv: int(kv[0])):
            el.tail = "\n"
            parts.append(b"  " + ET2.tostring(el, encoding="utf-8"))
    parts.append(b"</osm>\n")
    n = {k: len(v) for k, v in elems.items()}
    return b"".join(parts), n


def download_osm_api(bbox, outfile):
    """Descarga el recuadro de la API principal de OpenStreetMap (lo mismo que
    el boton Exportar de openstreetmap.org). No usa Overpass, asi que no le
    afectan sus limites por IP. Si la zona es grande, la descarga por trozos
    y los une."""
    import gzip
    print("[Mapa] Descargando de api.openstreetmap.org ...", flush=True)
    try:
        box = tuple(float(v) for v in bbox.split(","))
    except ValueError:
        print(f"[Mapa]   recuadro no valido: {bbox}", flush=True)
        return False
    chunks = _fetch_tiles(box)
    if not chunks:
        return False
    if len(chunks) == 1:
        data = chunks[0]
    else:
        data, n = _merge_osm(chunks)
        print(f"[Mapa]   {len(chunks)} trozos unidos: {n['node']} nodos, {n['way']} vias", flush=True)
    with open(outfile, "wb") as f:
        f.write(gzip.compress(data) if outfile.endswith(".gz") else data)
    print(f"[Mapa]   descargado de api.openstreetmap.org ({len(data) // 1024} KB)", flush=True)
    return True


def bbox_from_args(args):
    for i, a in enumerate(args):
        if a.startswith("-b="):
            return a[3:]
        if a in ("-b", "--bbox") and i + 1 < len(args):
            return args[i + 1]
    return None


def osm_get_with_fallback(osm_get, args, outfile, mirrors):
    """Descarga el mapa: primero de la API de OpenStreetMap y, si falla, con
    osmGet.get() probando los servidores Overpass de la lista. osmGet no avisa
    si el servidor responde con error (solo no escribe el fichero), asi que se
    comprueba el fichero tras cada intento."""
    bbox = bbox_from_args(args)
    if bbox and download_osm_api(bbox.replace(" ", ""), outfile):
        return True
    for url in mirrors:
        print(f"[Mapa] Descargando de {url} ...", flush=True)
        try:
            osm_get(list(args) + ["-u", url, "-v"])
        except Exception as exc:   # sin conexion, SSL, etc.
            print(f"[Mapa]   fallo: {exc}", flush=True)
        if os.path.isfile(outfile) and os.path.getsize(outfile) > 500:
            print(f"[Mapa]   descargado de {url}", flush=True)
            return True
        print(f"[Mapa]   {url} no ha devuelto el mapa, pruebo el siguiente", flush=True)
    return False


# Lanzador del osmWebWizard de SUMO. Se cambia openSUMO() para que, al
# terminar, no abra sumo-gui con el escenario del wizard (no es el que se
# usa: solo interesa el .osm que descarga).
WIZARD_LAUNCHER = r"""
import sys
sys.path.insert(0, sys.argv[1])
import osmWebWizard as w
import json, os
_mirrors = json.loads(sys.argv[2])
sys.path.insert(0, sys.argv[3])
from preparar_mapa import osm_get_with_fallback
_get = w.osmGet.get
def _get_mirrors(args):
    # args del wizard: ["-b=...", "-p", prefijo, "-d", carpeta, "-z", ...]
    args = list(args)
    if "-u" in args:
        i = args.index("-u"); del args[i:i + 2]
    out = os.path.join(args[args.index("-d") + 1], args[args.index("-p") + 1] + "_bbox.osm.xml.gz")
    osm_get_with_fallback(_get, args, out, _mirrors)
w.osmGet.get = _get_mirrors
def _fin(self):
    self.report("Mapa descargado: vuelve a la terminal")
w.Builder.openSUMO = _fin
w.webbrowser.open = lambda *a, **k: True   # la pagina la abre preparar_mapa.py
w.main(w.get_options(sys.argv[4:]))
"""


def serve_wizard_page(tools):
    """Sirve la pagina del wizard por http://localhost. Si se abre como
    file:///usr/local/share/... el Firefox de Ubuntu (snap) no puede leerla
    porque esta fuera de la carpeta personal."""
    import functools
    import http.server
    import threading
    web = os.path.join(tools, "webWizard")
    class QuietHandler(http.server.SimpleHTTPRequestHandler):
        def log_message(self, *args):
            pass
    handler = functools.partial(QuietHandler, directory=web)
    httpd = http.server.ThreadingHTTPServer(("127.0.0.1", 0), handler)
    threading.Thread(target=httpd.serve_forever, daemon=True).start()
    return httpd, f"http://localhost:{httpd.server_address[1]}/index.html"


def select_with_wizard(out_dir, name, mirrors):
    """Abre el osmWebWizard en el navegador, espera a que el usuario genere el
    escenario y devuelve el .osm que ha descargado."""
    tools = os.path.join(SUMO_HOME, "tools")
    wdir = os.path.join(out_dir, "wizard")
    if os.path.exists(wdir):
        shutil.rmtree(wdir)   # el wizard no escribe en una carpeta que ya existe
    print("""
[Mapa] Se abre el OSM Web Wizard en el navegador:
         1. Mueve el mapa a la zona que quieras (tamano parecido a Madrid, ~1,5 x 1,2 km)
         2. Marca "Select Area" y ajusta el recuadro
         3. Pestana del coche ("Demand"): desmarca todos los vehiculos, no hacen falta
            (el trafico lo genera este script). Deja marcado "Add Polygons" (edificios)
         4. Pulsa "Generate Scenario" y espera a que termine
       Cuando acabe, el script sigue solo. Ctrl+C para cancelar.
""")
    here = os.path.dirname(os.path.abspath(__file__))
    proc = subprocess.Popen([sys.executable, "-c", WIZARD_LAUNCHER, tools, json.dumps(mirrors),
                             here, "-o", wdir])
    httpd, url = serve_wizard_page(tools)
    time.sleep(1.5)   # que el servidor del wizard (puerto 8010) este escuchando
    import webbrowser
    if not webbrowser.open(url):
        print(f"[Mapa] No he podido abrir el navegador: abre {url}")
    else:
        print(f"[Mapa] Wizard en {url} (si no se abre, copia esa direccion en el navegador)")
    done = os.path.join(wdir, "run.bat")   # lo ultimo que escribe el wizard
    try:
        while not os.path.isfile(done):
            if proc.poll() is not None:
                sys.exit("[Mapa] ERROR: el wizard se ha cerrado sin generar el mapa (mira el "
                         "error de arriba; p. ej. el puerto 8010 ocupado por otro wizard)")
            time.sleep(1)
        time.sleep(1)
    except KeyboardInterrupt:
        sys.exit("[Mapa] Cancelado")
    finally:
        httpd.shutdown()
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
    src = os.path.join(wdir, "osm_bbox.osm.xml.gz")
    if not os.path.isfile(src):
        sys.exit(f"[Mapa] ERROR: el wizard no ha dejado {src}")
    osm = os.path.join(out_dir, f"{name}.osm.xml.gz")
    shutil.copy(src, osm)
    shutil.rmtree(wdir, ignore_errors=True)   # el resto (red, rutas del wizard) no se usa
    print(f"[Mapa] Mapa guardado en {osm}")
    return osm


def build_net(osm, net_out):
    run([sumo_bin("netconvert"), "--osm-files", osm, "-o", net_out] + NETCONVERT_OSM_OPTS,
        "Convirtiendo OSM a red SUMO (netconvert)")


def build_polys(osm, net, poly_out):
    typemap = os.path.join(SUMO_HOME, "data", "typemap", "osmPolyconvert.typ.xml")
    run([sumo_bin("polyconvert"), "--net-file", net, "--osm-files", osm,
         "--type-file", typemap, "-o", poly_out, "--ignore-errors", "true"],
        "Generando edificios y zonas (polyconvert)")


def write_empty_polys(poly_out):
    with open(poly_out, "w") as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n<additional>\n</additional>\n')


# ---------------------------------------------------------------- tipos y rutas

def write_vtypes(path, prop_ue):
    # Igual que madrid.vtypes.xml de omnetpp/launch: el UAV es un "passenger"
    # pequeno y los coches salen de la distribucion car_type; Veins convierte
    # en UE solo los car_ue (moduleType en omnetpp.ini).
    p_ue = max(0.0, min(1.0, prop_ue))
    with open(path, "w") as f:
        f.write(f"""<vTypes>
    <vType id="uav_type"
       vClass="passenger"
       length="0.5"
       width="0.5"
       height="0.3"
       maxSpeed="20"
       guiShape="aircraft"/>

    <vTypeDistribution id="car_type">
        <vType id="car_ue"    vClass="passenger" probability="{p_ue:.3f}" color="0,200,0"/>
        <vType id="car_plain" vClass="passenger" probability="{1 - p_ue:.3f}"/>
    </vTypeDistribution>
</vTypes>
""")


def largest_scc(net, vclass="passenger"):
    """Mayor componente fuertemente conexa de las aristas por las que puede ir
    vclass. En los centros historicos (zonas peatonales, calles de sentido
    unico) la red de coches queda partida en trozos: si el origen y el destino
    de un viaje caen en trozos distintos no hay ruta. Solo se generan viajes
    dentro de esta componente."""
    edges = [e for e in net.getEdges(withInternal=False) if e.allows(vclass)]
    succ = {e.getID(): [o.getID() for o in e.getAllowedOutgoing(vclass) if o.allows(vclass)]
            for e in edges}
    index, low, on_stack, stack, comps, counter = {}, {}, set(), [], [], [0]
    for root in succ:
        if root in index:
            continue
        work = [(root, iter(succ[root]))]
        index[root] = low[root] = counter[0]; counter[0] += 1
        stack.append(root); on_stack.add(root)
        while work:
            v, it = work[-1]
            advanced = False
            for w in it:
                if w not in succ:
                    continue
                if w not in index:
                    index[w] = low[w] = counter[0]; counter[0] += 1
                    stack.append(w); on_stack.add(w)
                    work.append((w, iter(succ[w])))
                    advanced = True
                    break
                if w in on_stack:
                    low[v] = min(low[v], index[w])
            if advanced:
                continue
            work.pop()
            if work:
                low[work[-1][0]] = min(low[work[-1][0]], low[v])
            if low[v] == index[v]:
                comp = []
                while True:
                    w = stack.pop(); on_stack.discard(w); comp.append(w)
                    if w == v:
                        break
                comps.append(comp)
    best = max(comps, key=len) if comps else []
    return [net.getEdge(e) for e in best], len(edges)


def build_routes(net_file, net, vtypes, trips, rou, end, period, seed, min_dist):
    """Viajes aleatorios (como randomTrips) restringidos a la mayor componente
    fuertemente conexa de la red de coches, y rutas con duarouter."""
    print("[Mapa] Generando trafico...")
    comp, n_pass = largest_scc(net, "passenger")
    if len(comp) < 2:
        sys.exit("[Mapa] ERROR: la red no tiene calles conectadas para coches")
    print(f"[Mapa]   {len(comp)} de {n_pass} aristas de coches forman la mayor zona conexa")
    rng = np.random.default_rng(seed)
    lengths = np.array([e.getLength() for e in comp])
    prob = lengths / lengths.sum()
    mids = []
    for e in comp:
        shp = e.getShape()
        mids.append(shp[len(shp) // 2][:2])
    mids = np.array(mids)
    n_trips = int(end / period)
    with open(trips, "w") as f:
        f.write('<?xml version="1.0" encoding="UTF-8"?>\n<routes>\n')
        made = 0
        for k in range(n_trips):
            for _ in range(50):
                a, b = rng.choice(len(comp), size=2, p=prob)
                if a != b and np.hypot(*(mids[a] - mids[b])) >= min_dist:
                    break
            else:
                continue
            f.write(f'    <trip id="{k}" depart="{k * period:.2f}" from="{comp[a].getID()}" '
                    f'to="{comp[b].getID()}" type="car_type" departLane="best"/>\n')
            made += 1
        f.write("</routes>\n")
    run([sumo_bin("duarouter"), "-n", net_file, "--route-files", trips,
         "--additional-files", vtypes, "-o", rou, "--ignore-errors", "true",
         "--no-warnings", "true", "--no-step-log", "true", "--remove-loops", "true",
         "--write-trips.junctions", "false", "--alternatives-output", os.devnull,
         "--seed", str(seed)],
        "Calculando rutas (duarouter)")
    strip_vtypes_from_routes(rou)


def strip_vtypes_from_routes(rou):
    """duarouter copia car_type al .rou.xml; como el .sumocfg tambien carga el
    .vtypes.xml, SUMO se quejaria de tipos duplicados. Se quitan del .rou.xml."""
    tree = ET.parse(rou)
    root = tree.getroot()
    removed = 0
    for child in list(root):
        if child.tag in ("vType", "vTypeDistribution"):
            root.remove(child)
            removed += 1
    if removed:
        tree.write(rou, encoding="UTF-8", xml_declaration=True)


def count_vehicles(rou):
    return sum(1 for _ in sumolib.xml.parse_fast(rou, "vehicle", ["id"]))


def write_sumocfg(path, name, end, with_routes, teleport):
    routes = f'        <route-files value="{name}.rou.xml"/>\n' if with_routes else ""
    with open(path, "w") as f:
        f.write(f"""<?xml version="1.0" encoding="UTF-8"?>

<!-- Generado por preparar_mapa.py -->
<configuration>
    <input>
        <net-file value="{name}.net.xml"/>
{routes}        <additional-files value="{name}.poly.xml, {name}.vtypes.xml"/>
    </input>
    <time>
        <begin value="0"/>
        <end value="{end}"/>
    </time>

    <report>
        <no-warnings value="true"/>
        <no-step-log value="true"/>
    </report>

    <processing>
        <collision.action value="warn"/>
        <time-to-teleport value="{teleport}"/>
    </processing>

</configuration>
""")


# ---------------------------------------------------------------- geometria

def lane_segments(net, vclass="passenger"):
    """Segmentos (A, B, medio ancho) de todos los carriles (internos incluidos)
    por los que puede ir vclass."""
    a, b, hw = [], [], []
    for edge in net.getEdges(withInternal=True):
        for lane in edge.getLanes():
            if not lane.allows(vclass):
                continue
            shape = lane.getShape()
            for p, q in zip(shape[:-1], shape[1:]):
                a.append(p[:2])
                b.append(q[:2])
                hw.append(lane.getWidth() / 2.0)
    return np.array(a, float), np.array(b, float), np.array(hw, float)


def dist_to_lanes(points, segs, chunk=400):
    """Distancia de cada punto al borde del carril mas cercano (<0 = encima)."""
    a, b, hw = segs
    if len(a) == 0:
        return np.full(len(points), np.inf)
    ab = b - a
    ab2 = np.maximum((ab ** 2).sum(1), 1e-12)
    out = np.empty(len(points))
    for i in range(0, len(points), chunk):
        p = points[i:i + chunk, None, :]
        t = np.clip(((p - a) * ab).sum(2) / ab2, 0.0, 1.0)
        proj = a + t[..., None] * ab
        d = np.sqrt(((p - proj) ** 2).sum(2)) - hw
        out[i:i + chunk] = d.min(1)
    return out


def choose_bases(boundary, segs, n, min_dist, inset, step=10.0, fixed=()):
    """Puntos lejos de los carriles de coches, repartidos por el mapa
    (muestreo del punto mas lejano, empezando por el mas cercano al centro).
    Si se dan bases ya fijadas (fixed), se anaden n nuevas lejos de ellas."""
    xmin, ymin, xmax, ymax = boundary
    xs = np.arange(xmin + inset, xmax - inset + 1e-9, step)
    ys = np.arange(ymin + inset, ymax - inset + 1e-9, step)
    if len(xs) == 0 or len(ys) == 0:
        sys.exit("[Mapa] ERROR: el mapa es demasiado pequeno para el margen de las bases")
    gx, gy = np.meshgrid(xs, ys)
    cand = np.column_stack([gx.ravel(), gy.ravel()])
    d = dist_to_lanes(cand, segs)
    cand = cand[d >= min_dist]
    if len(cand) < n:
        sys.exit(f"[Mapa] ERROR: solo hay {len(cand)} puntos a mas de {min_dist} m de una "
                 f"carretera. Baja --dist-carretera o da las bases con --bases")
    if fixed:
        fx = np.array(fixed, float)
        mind = ((cand[:, None, :] - fx[None, :, :]) ** 2).sum(2).min(1)
        chosen = []
    else:
        centre = np.array([(xmin + xmax) / 2, (ymin + ymax) / 2])
        chosen = [int(np.argmin(((cand - centre) ** 2).sum(1)))]
        mind = ((cand - cand[chosen[0]]) ** 2).sum(1)
    while len(chosen) < n:
        k = int(np.argmax(mind))
        chosen.append(k)
        mind = np.minimum(mind, ((cand - cand[k]) ** 2).sum(1))
    return [(round(float(cand[k][0]), 2), round(float(cand[k][1]), 2)) for k in chosen]


def choose_spawn_edge(net, total_uavs, rou):
    """Arista para la ruta "dummy" de los UAVs: no interna, donde quepa la flota
    entera y, si se puede, que no usen los coches (calle peatonal, etc.)."""
    need = total_uavs * (0.5 + 2.5) + 5.0   # longitud + minGap por defecto
    used = set()
    if rou and os.path.isfile(rou):
        for r in sumolib.xml.parse_fast(rou, "route", ["edges"]):
            used.update(r.edges.split())
    best = None
    # El UAV es vClass passenger: SUMO no deja insertarlo en una arista que no
    # admita coches. Se busca una que admita coches pero que no use ninguna
    # ruta, para que la insercion no dependa del trafico.
    cands = [e for e in net.getEdges(withInternal=False)
             if e.getFunction() != "internal" and any(l.allows("passenger") for l in e.getLanes())]
    for e in cands:
        if e.getLength() < need:
            continue
        unused = e.getID() not in used
        score = (unused, -e.getPriority(), -abs(e.getLength() - 4 * need))
        if best is None or score > best[0]:
            best = (score, e)
    if best is None:
        e = max(cands, key=lambda x: x.getLength())
        print(f"[Mapa] AVISO: ninguna arista de coches mide {need:.0f} m; uso la mas larga ({e.getID()})")
        return e.getID(), e.getID() not in used
    (unused, _, _), e = best
    return e.getID(), unused


# ---------------------------------------------------------------- validacion

def validate(cfg, bases, total_uavs, spawn_edge, check_time, with_routes):
    """Arranca SUMO con el .sumocfg generado y hace lo mismo que el plugin:
    crea los UAVs como create_uav_vehicles() y los mantiene en su base con
    moveToXY(keepRoute=2) mientras pasa el trafico."""
    r = {"errores": [], "avisos": []}
    traci.start([sumo_bin("sumo"), "-c", cfg, "--no-step-log", "true"], label="validacion")
    try:
        edges = traci.edge.getIDList()

        # 1) Lo que haria el plugin sin cambios: ruta dummy sobre edges[20]
        if len(edges) <= 20:
            r["legacy"] = "NO funciona: la red tiene menos de 21 aristas (IndexError)"
        else:
            try:
                traci.route.add("dummy_legacy", [edges[20]])
                traci.vehicle.add("uav_legacy", "dummy_legacy", typeID="uav_type",
                                  depart="now", departPos="free", departSpeed=0)
                traci.vehicle.remove("uav_legacy")
                r["legacy"] = (f"funciona: edges[20] = '{edges[20]}' admite el UAV "
                               f"(por casualidad: depende del orden de la red)")
            except traci.TraCIException as exc:
                r["legacy"] = f"NO funciona: edges[20] = '{edges[20]}' -> {exc}"

        # 2) Insercion de la flota en la arista elegida
        traci.route.add("dummy", [spawn_edge])
        for i in range(total_uavs):
            traci.vehicle.add(f"uav{i}", "dummy", typeID="uav_type", depart="now",
                              departPos="free", departSpeed=0)
        traci.simulationStep()
        present = set(traci.vehicle.getIDList())
        missing = [f"uav{i}" for i in range(total_uavs) if f"uav{i}" not in present]
        if missing:
            r["errores"].append(f"No se han insertado {missing} en '{spawn_edge}'")
        for i in range(total_uavs):
            v = f"uav{i}"
            if v in present:
                traci.vehicle.setSpeed(v, 0)
                traci.vehicle.setSpeedMode(v, 0)
                traci.vehicle.setLaneChangeMode(v, 0)

        # 3) UAVs en su base: no deben quedar pegados a ningun carril
        n_bases = len(bases)
        snapped = set()
        steps = int(check_time) if with_routes else 5
        stuck_max = 0
        collisions = 0
        uav_coll = set()
        for step in range(steps):
            for i in range(total_uavs):
                v = f"uav{i}"
                if v not in present:
                    continue
                x, y = bases[i % n_bases]
                traci.vehicle.moveToXY(v, "", -1, x, y, keepRoute=2)
            traci.simulationStep()
            for c in traci.simulation.getCollidingVehiclesIDList():
                if c.startswith("uav"):
                    # En el primer paso los UAVs salen todos a la vez de la
                    # arista de insercion y SUMO avisa de una colision entre
                    # ellos: es inofensivo (collision.action = warn)
                    if step > 2:
                        uav_coll.add(c)
                else:
                    collisions += 1
            for i in range(total_uavs):
                v = f"uav{i}"
                if v in present and traci.vehicle.getLaneID(v):
                    snapped.add((i % n_bases, traci.vehicle.getLaneID(v)))
            if with_routes and step % 60 == 0:
                cars = [c for c in traci.vehicle.getIDList() if not c.startswith("uav")]
                stuck = sum(1 for c in cars if traci.vehicle.getWaitingTime(c) > 300)
                stuck_max = max(stuck_max, stuck)
            if with_routes and step % 600 == 0 and step:
                print(f"[Mapa]   validando... t = {step} s")
        for b, lane in sorted(snapped):
            r["errores"].append(f"El UAV de la base {b} {bases[b]} queda pegado al carril "
                                f"'{lane}': bloquearia el trafico. Muevela o sube --dist-carretera")

        # 4) Trafico
        if with_routes:
            cars = [c for c in traci.vehicle.getIDList() if not c.startswith("uav")]
            stuck_end = [c for c in cars if traci.vehicle.getWaitingTime(c) > 300]
            r["trafico"] = {
                "coches_insertados": None,
                "coches_en_red_al_final": len(cars),
                "coches_parados_>300s_al_final": len(stuck_end),
                "maximo_parados_>300s": stuck_max,
                "pendientes_de_insertar": len(traci.simulation.getPendingVehicles()),
                "colisiones_entre_coches": collisions,
            }
            if uav_coll:
                r["errores"].append(f"Colisiones de SUMO con UAVs: {sorted(uav_coll)}")
            if stuck_end:
                r["avisos"].append(
                    f"{len(stuck_end)} coches llevan mas de 300 s parados al final: hay un "
                    f"atasco que con time-to-teleport=-1 no se deshace. Prueba con mas "
                    f"--periodo (menos coches) o con --teleport 300")
            if r["trafico"]["pendientes_de_insertar"] > 20:
                r["avisos"].append("Muchos coches no consiguen entrar en la red: demasiada demanda")
    finally:
        traci.close()
    return r


def count_departed(cfg, check_time):
    """Cuenta coches que salen y llegan (ejecucion rapida sin TraCI)."""
    out = subprocess.run([sumo_bin("sumo"), "-c", cfg, "--end", str(check_time),
                          "--duration-log.statistics", "true", "--no-step-log", "true"],
                         stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True).stdout
    stats = {}
    for line in out.splitlines():
        line = line.strip()
        for key in ("Inserted:", "Running:", "Waiting:"):
            if line.startswith(key):
                stats[key[:-1]] = line[len(key):].strip()
    return stats


# ---------------------------------------------------------------- salida

def write_launch(path, rel, name, with_routes):
    files = [f"{name}.net.xml"] + ([f"{name}.rou.xml"] if with_routes else []) + \
            [f"{name}.poly.xml", f"{name}.vtypes.xml"]
    cfg = f"{name}.sumocfg" if with_routes else f"{name}_sin_coches.sumocfg"
    lines = ['<?xml version="1.0"?>',
             f"<!-- Escenario '{name}' generado por preparar_mapa.py. Las rutas son",
             "     relativas a omnetpp/launch (donde esta omnetpp.ini) -->",
             "<launch>"]
    for f in files:
        lines.append(f'    <copy file="{rel}/{f}" name="{f}" />')
    lines.append(f'    <copy file="{rel}/{cfg}" name="{cfg}" type="config" />')
    lines.append("</launch>\n")
    with open(path, "w") as fh:
        fh.write("\n".join(lines))


# ---------------------------------------------------------------- activacion

def _json_scalar_set(text, key, value):
    """Cambia el valor de una clave de primer nivel de config.json sin tocar
    el resto del fichero (esta formateado a mano). Si no existe, la anade
    detras de "Sumocfg file"."""
    import re
    pat = re.compile(r'^(\s*"' + re.escape(key) + r'"\s*:\s*)([^\n]*?)(\s*,?\s*)$', re.M)
    if isinstance(value, float) and value.is_integer():
        value = int(value)   # 250.0 -> 250, como estaba
    new_val = json.dumps(value, ensure_ascii=False)
    if pat.search(text):
        return pat.sub(lambda m: m.group(1) + new_val + m.group(3), text, count=1)
    anchor = re.search(r'^(\s*)"Sumocfg file"\s*:[^\n]*\n', text, re.M)
    if not anchor:
        sys.exit(f'[Mapa] ERROR: no encuentro "Sumocfg file" en config.json para anadir "{key}"')
    line = f'{anchor.group(1)}"{key}": {new_val},\n'
    return text[:anchor.end()] + line + text[anchor.end():]


def _set_homes(text, homes):
    """Cambia solo x, y del primer punto de cada entrada de uav_data (la base).
    El resto del fichero, incluido el formato, queda igual."""
    import re
    m = re.search(r'"uav_data"\s*:\s*\{', text)
    if not m:
        sys.exit('[Mapa] ERROR: no encuentro "uav_data" en config.json')
    entry = re.compile(r'("(\d+)"\s*:\s*\[\s*\[)([^\]]*)(\])')

    def fix(mm):
        k = mm.group(2)
        if k not in homes:
            return mm.group(0)
        parts = mm.group(3).split(",")
        x, y = homes[k]
        # conserva el ancho de cada campo para no descolocar las columnas
        parts[1] = f"{x:.2f}".rjust(len(parts[1]) if parts[1].strip() else 1)
        parts[2] = f"{y:.2f}".rjust(len(parts[2]) if parts[2].strip() else 1)
        parts[1] = parts[1] if parts[1].startswith(" ") else " " + parts[1]
        parts[2] = parts[2] if parts[2].startswith(" ") else " " + parts[2]
        return mm.group(1) + ",".join(parts) + mm.group(4)
    return text[:m.end()] + entry.sub(fix, text[m.end():])


def _ini_values(mapa_ini):
    """Lineas 'clave = valor' (sin comentarios) de un mapa.ini."""
    vals = {}
    with open(mapa_ini) as f:
        for line in f:
            line = line.strip()
            if line and not line.startswith("#") and "=" in line:
                k, v = line.split("=", 1)
                vals[k.strip()] = v.strip()
    return vals


def activate(scen_dir, launch_dir, plugin_dir):
    """Deja el escenario como activo: cambia en config.json y omnetpp.ini solo
    las lineas que dependen del mapa. Antes guarda config.json.bak y
    omnetpp.ini.bak."""
    import re
    name = os.path.basename(os.path.normpath(scen_dir))
    frag_path = os.path.join(scen_dir, "config_fragmento.json")
    ini_path = os.path.join(scen_dir, "mapa.ini")
    for f in (frag_path, ini_path):
        if not os.path.isfile(f):
            sys.exit(f"[Mapa] ERROR: falta {f}: no es un escenario generado")
    with open(frag_path) as f:
        frag = json.load(f)
    cfg_path = os.path.join(plugin_dir, "config.json")
    omnet_ini = os.path.join(launch_dir, "omnetpp.ini")

    # --- config.json
    with open(cfg_path, encoding="utf-8") as f:
        text = f.read()
    cfg = json.loads(text)
    keys = sorted(cfg.get("uav_data", {}), key=int)
    # Bases del escenario: lista "Bases" o, en escenarios antiguos, el primer
    # punto de su uav_data
    stored = [tuple(b[:2]) for b in frag.get("Bases", [])] or \
        [tuple(v[0][1:3]) for _, v in sorted(frag.get("uav_data", {}).items(), key=lambda kv: int(kv[0]))]
    net_file = os.path.normpath(os.path.join(plugin_dir, frag["Network file"]))
    net = sumolib.net.readNet(net_file, withInternal=True)
    bxmin, bymin, bxmax, bymax = net.getBoundary()
    need = max((int(k) for k in keys), default=-1) + 1
    if need > len(stored):
        # Faltan bases: se calculan ahora sobre la red, lejos de las calles y
        # de las que ya hay
        W, H = bxmax - bxmin, bymax - bymin
        extra = choose_bases((bxmin, bymin, bxmax, bymax), lane_segments(net, "passenger"),
                             need - len(stored), 15.0, max(40.0, 0.15 * min(W, H)),
                             fixed=stored)
        print(f"[Mapa] El escenario tenia {len(stored)} bases; calculadas {len(extra)} mas "
              f"para las {need} entradas de uav_data")
        stored += extra
    homes = {k: stored[int(k)] for k in keys}
    outside = [k for k in keys for p in cfg["uav_data"][k][1:]
               if not (bxmin <= p[1] <= bxmax and bymin <= p[2] <= bymax)]
    shutil.copy(cfg_path, cfg_path + ".bak")
    for key in ("Network file", "Sumocfg file", "xmin", "xmax", "ymin", "ymax",
                "Veins Margin (m)", "UAV Spawn Edge"):
        if key in frag:
            text = _json_scalar_set(text, key, frag[key])
    text = _set_homes(text, homes)
    new_cfg = json.loads(text)   # sigue siendo JSON valido
    for k in keys:                # y solo ha cambiado la base de cada UAV
        a, b = cfg["uav_data"][k], new_cfg["uav_data"][k]
        assert len(a) == len(b) and a[1:] == b[1:] and a[0][3:] == b[0][3:], k
    with open(cfg_path, "w", encoding="utf-8") as f:
        f.write(text)

    # --- omnetpp.ini
    vals = _ini_values(ini_path)
    with open(omnet_ini, encoding="utf-8") as f:
        lines = f.read().split("\n")
    shutil.copy(omnet_ini, omnet_ini + ".bak")
    first_cfg = next((i for i, l in enumerate(lines) if l.startswith("[Config")), len(lines))
    changed = []
    for key, val in vals.items():
        if key.endswith("mobility.initialX") and "[*]" in key:
            continue   # posicion de espera: se aplica abajo a todas las flotas
        pat = re.compile(r"^" + re.escape(key) + r"\s*=")
        for i in range(first_cfg):   # solo en [General]
            if pat.match(lines[i]):
                lines[i] = f"{key} = {val}"
                changed.append(key)
                break
        else:
            print(f"[Mapa] AVISO: no encuentro '{key}' en [General] de omnetpp.ini")
    # Posicion de espera fuera del mapa de todas las flotas (gNodeB[*], relay*[*],
    # uavDu[*], uavMt[*]...), en todas las secciones
    wait = next((v for k, v in vals.items() if k.endswith("mobility.initialX") and "[*]" in k), None)
    if wait:
        wpat = re.compile(r"^(\*\.[A-Za-z_*]+\[\*\]\.mobility\.initialX\s*=\s*)\d+(\.\d+)?m(.*)$")
        for i, l in enumerate(lines):
            m = wpat.match(l)
            if m:
                lines[i] = m.group(1) + wait + m.group(3)
    # Variante sin coches (p. ej. [Config IABCoberturaLejos])
    sin = re.compile(r'xmldoc\("[^"]*/escenarios/[^/"]+/launch_sin_coches\.xml"\)')
    lines = [sin.sub(f'xmldoc("../../escenarios/{name}/launch_sin_coches.xml")', l) for l in lines]
    with open(omnet_ini, "w", encoding="utf-8") as f:
        f.write("\n".join(lines))

    print(f"\n[Mapa] Escenario '{name}' ACTIVO")
    print(f"[Mapa]   config.json: rutas, limites, UAV Spawn Edge y la base (x, y del primer "
          f"punto) de las {len(keys)} entradas de uav_data (copia en config.json.bak)")
    if outside:
        print(f"[Mapa]   AVISO: las trayectorias de los UAVs {sorted(set(outside), key=int)} "
              f"tienen puntos fuera de este mapa (x=[{bxmin:.0f}, {bxmax:.0f}], "
              f"y=[{bymin:.0f}, {bymax:.0f}]). En modo bajo demanda no importa: solo se usa la base")
    print(f"[Mapa]   omnetpp.ini: {', '.join(changed)} y espera de las flotas = {wait} "
          f"(copia en omnetpp.ini.bak)")
    print("[Mapa]   Sin tocar: numGnb y las posiciones fijas de torres / gNB de las "
          "configuraciones IAB (ver informe.md del escenario)")


# Demanda de trafico por defecto: coches por hora y km de carril de la red de
# coches conexa. Calibrado con Malaga (2,8 km de carril: sin atascos a partir
# de un coche cada ~11 s) y Torredonjimeno (8,8 km: sin atascos con uno cada 5 s)
CARS_PER_LANE_KM_H = 100.0


# Raiz del repositorio PRISMAS: el script vive en PRISMAS/herramientas/, asi
# que las carpetas por defecto no dependen de desde donde se lance
REPO = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    src = ap.add_mutually_exclusive_group(required=False)
    src.add_argument("--wizard", action="store_true",
                     help="elegir la zona en el navegador con el osmWebWizard de SUMO")
    src.add_argument("--osm", help="fichero .osm exportado de OpenStreetMap")
    src.add_argument("--bbox", help="descargar OSM: 'oeste,sur,este,norte' (lon,lat,lon,lat)")
    src.add_argument("--net", help="red SUMO ya hecha (.net.xml)")
    ap.add_argument("--nombre", help="nombre del escenario (sin espacios)")
    ap.add_argument("--activar", action="store_true",
                    help="al terminar, dejar el escenario como activo en config.json y omnetpp.ini "
                         "(guarda antes config.json.bak y omnetpp.ini.bak)")
    ap.add_argument("--activar-existente", metavar="NOMBRE",
                    help="solo activar un escenario ya generado de escenarios/ (p. ej. madrid)")
    ap.add_argument("--overpass", default=None,
                    help="servidor Overpass a usar (--wizard y --bbox). Por defecto prueba "
                         "varios espejos en orden hasta que uno funciona")
    ap.add_argument("--uavs", type=int, help="Number of UAVs (una base por UAV)")
    ap.add_argument("--relevo", action="store_true",
                    help="Relay Mode: el plugin crea 2N UAVs (la pareja comparte base)")
    ap.add_argument("--bases", help="bases a mano en coordenadas SUMO: 'x1,y1;x2,y2;...'")
    ap.add_argument("--dist-carretera", type=float, default=15.0,
                    help="distancia minima de una base al borde de un carril de coches (m)")
    ap.add_argument("--margen-bases", type=float, default=40.0,
                    help="distancia minima de una base al borde del mapa (m)")
    ap.add_argument("--fin", type=int, default=3600, help="fin de la simulacion SUMO (s)")
    ap.add_argument("--periodo", type=float, default=None,
                    help="un coche nuevo cada PERIODO segundos. Por defecto se calcula segun "
                         "las calles para coches (~100 coches/h por km de carril) y, si la "
                         "validacion encuentra atascos, se generan menos coches automaticamente")
    ap.add_argument("--prop-ue", type=float, default=0.3, help="proporcion de coches car_ue")
    ap.add_argument("--teleport", type=int, default=-1,
                    help="time-to-teleport de SUMO (-1 como en Madrid = nunca)")
    ap.add_argument("--semilla", type=int, default=42)
    ap.add_argument("--margen-veins", type=float, default=250.0, help="*.manager.margin")
    ap.add_argument("--launch-dir", default=os.path.join(REPO, "omnetpp", "launch"),
                    help="carpeta del omnetpp.ini")
    ap.add_argument("--plugin-dir", default=os.path.join(REPO, "SUMO-UAV-Py"),
                    help="carpeta de main_.py")
    ap.add_argument("--config-json", default=None,
                    help="config.json del que leer Number of UAVs y Relay Mode "
                         "(por defecto <plugin-dir>/config.json); no se modifica")
    ap.add_argument("--salida", help="carpeta de salida (por defecto escenarios/<nombre>)")
    ap.add_argument("--sin-poligonos", action="store_true", help="no generar edificios")
    ap.add_argument("--sin-validar", action="store_true")
    ap.add_argument("--tiempo-validacion", type=int, default=None,
                    help="segundos a simular al validar (por defecto --fin)")
    args = ap.parse_args()

    if args.activar_existente:
        scen = os.path.join(REPO, "escenarios", args.activar_existente)
        if not os.path.isdir(scen):
            disp = sorted(d for d in os.listdir(os.path.join(REPO, "escenarios"))
                          if os.path.isfile(os.path.join(REPO, "escenarios", d, "mapa.ini")))
            sys.exit(f"[Mapa] ERROR: no existe {scen}. Escenarios disponibles: {', '.join(disp)}")
        activate(scen, os.path.abspath(args.launch_dir), os.path.abspath(args.plugin_dir))
        return
    if not (args.wizard or args.osm or args.bbox or args.net):
        ap.error("indica el mapa con --wizard, --osm, --bbox o --net (o usa --activar-existente)")
    if not args.nombre:
        ap.error("falta --nombre")

    name = args.nombre
    mirrors = [args.overpass] if args.overpass else OVERPASS_MIRRORS
    out = os.path.abspath(args.salida or os.path.join(REPO, "escenarios", name))
    os.makedirs(out, exist_ok=True)
    launch_dir = os.path.abspath(args.launch_dir)
    plugin_dir = os.path.abspath(args.plugin_dir)
    p = lambda ext: os.path.join(out, f"{name}{ext}")  # noqa: E731

    cfg_in = args.config_json or os.path.join(plugin_dir, "config.json")
    base_cfg = None
    if os.path.isfile(cfg_in):
        with open(cfg_in) as f:
            base_cfg = json.load(f)
        print(f"[Mapa] Usando {cfg_in} como config.json de partida")

    if args.bases:
        bases_manual = [tuple(float(v) for v in b.split(",")) for b in args.bases.split(";") if b.strip()]
    else:
        bases_manual = None
    n_uavs = args.uavs or (len(bases_manual) if bases_manual else None) or \
        (base_cfg or {}).get("Number of UAVs")
    if not n_uavs:
        sys.exit(f"[Mapa] ERROR: no encuentro {cfg_in} para leer \"Number of UAVs\". "
                 f"Indica --uavs N o --config-json <ruta>")
    if bases_manual and len(bases_manual) != n_uavs:
        sys.exit(f"[Mapa] ERROR: {len(bases_manual)} bases para {n_uavs} UAVs")
    relay = args.relevo or bool((base_cfg or {}).get("Relay Mode", False))
    total_uavs = 2 * n_uavs if relay else n_uavs

    # 1) Red y poligonos
    net_file = p(".net.xml")
    osm = None
    if args.wizard:
        osm = select_with_wizard(out, name, mirrors)
    elif args.bbox:
        osm = download_osm(args.bbox, out, name, mirrors)
    elif args.osm:
        osm = args.osm
    if osm:
        build_net(osm, net_file)
    else:
        if os.path.abspath(args.net) != net_file:
            shutil.copy(args.net, net_file)
    if osm and not args.sin_poligonos:
        build_polys(osm, net_file, p(".poly.xml"))
    else:
        write_empty_polys(p(".poly.xml"))

    net = sumolib.net.readNet(net_file, withInternal=True)
    xmin, ymin, xmax, ymax = net.getBoundary()
    W, H = xmax - xmin, ymax - ymin
    n_edges = len(net.getEdges(withInternal=False))
    print(f"[Mapa] Red: {n_edges} aristas, limites x=[{xmin:.2f}, {xmax:.2f}] "
          f"y=[{ymin:.2f}, {ymax:.2f}] ({W:.0f} x {H:.0f} m)")

    # 2) Tipos y trafico
    write_vtypes(p(".vtypes.xml"), args.prop_ue)
    min_dist = min(300.0, 0.3 * math.hypot(W, H))
    auto_period = args.periodo is None
    if auto_period:
        # Demanda proporcional a la red de coches util: con 5 s fijos, mapas con
        # pocas calles (centros peatonales) se atascan para siempre
        comp, _ = largest_scc(net, "passenger")
        lane_km = sum(e.getLength() * e.getLaneNumber() for e in comp) / 1000.0
        period = round(max(2.0, min(30.0, 3600.0 / (CARS_PER_LANE_KM_H * max(lane_km, 0.1)))), 1)
        print(f"[Mapa] Calles para coches: {lane_km:.1f} km de carril -> un coche cada {period:g} s")
    else:
        period = args.periodo
    build_routes(net_file, net, p(".vtypes.xml"), p(".trips.xml"), p(".rou.xml"),
                 args.fin, period, args.semilla, min_dist)
    n_cars = count_vehicles(p(".rou.xml"))
    print(f"[Mapa] {n_cars} coches con ruta valida")
    write_sumocfg(p(".sumocfg"), name, args.fin, True, args.teleport)
    write_sumocfg(p("_sin_coches.sumocfg"), name, args.fin, False, args.teleport)

    # 3) Bases y arista de insercion de los UAVs
    segs = lane_segments(net, "passenger")
    if bases_manual:
        bases = bases_manual
        d = dist_to_lanes(np.array(bases, float), segs)
        for b, dist in zip(bases, d):
            if dist < args.dist_carretera:
                print(f"[Mapa] AVISO: la base {b} esta a {dist:.1f} m de un carril de coches")
            if not (xmin <= b[0] <= xmax and ymin <= b[1] <= ymax):
                print(f"[Mapa] AVISO: la base {b} esta fuera de los limites de la red")
    else:
        # Margen al borde: el mayor entre --margen-bases y el 15 % del lado
        # corto, para que las bases no acaben en las esquinas del mapa
        inset = max(args.margen_bases, 0.15 * min(W, H))
        # Se guardan al menos 10 bases para que al activar el mapa haya una
        # para cada entrada de uav_data aunque cambie el numero de UAVs
        bases = choose_bases((xmin, ymin, xmax, ymax), segs, max(n_uavs, 10),
                             args.dist_carretera, inset)
    base_dist = dist_to_lanes(np.array(bases, float), segs)
    spawn_edge, spawn_clean = choose_spawn_edge(net, total_uavs, p(".rou.xml"))
    print(f"[Mapa] Bases: {bases}")
    print(f"[Mapa] Arista de insercion de los UAVs: {spawn_edge}")

    # 4) Valores que dependen del tamano del mapa
    m = args.margen_veins
    pg_x = int(math.ceil((W + 2 * m) / 10.0) * 10)
    pg_y = int(math.ceil((H + 2 * m) / 10.0) * 10)
    wait_x = pg_x + 200
    to_omnet = lambda x, y: (x - xmin + m, ymax - y + m)  # noqa: E731
    cx, cy = to_omnet((xmin + xmax) / 2, (ymin + ymax) / 2)
    num_gnb = total_uavs

    rel_launch = os.path.relpath(out, launch_dir).replace(os.sep, "/")
    write_launch(os.path.join(out, "launch.xml"), rel_launch, name, True)
    write_launch(os.path.join(out, "launch_sin_coches.xml"), rel_launch, name, False)

    with open(os.path.join(out, "mapa.ini"), "w") as f:
        f.write(f"""# Lineas de omnetpp.ini que dependen del mapa '{name}' (preparar_mapa.py).
# Ponerlas justo debajo de [General] (o: include {rel_launch}/mapa.ini) y
# quitar/comentar las equivalentes de Madrid. En OMNeT++ gana la primera
# linea que coincide, asi que tienen que ir antes que las de Madrid.
*.playgroundSizeX = {pg_x}m
*.playgroundSizeY = {pg_y}m
*.manager.launchConfig = xmldoc("{rel_launch}/launch.xml")
*.manager.margin = {m:g}
# Posicion de espera de los gNodeB hasta que el plugin crea los UAV (fuera del mapa)
*.gNodeB[*].mobility.initialX = {wait_x}m
*.gNodeB[*].mobility.initialY = 100m + 80m * parentIndex()
# numGnb = total de UAVs del plugin ({n_uavs} UAVs{' x2 por Relay Mode' if relay else ''}):
#   *.numGnb = ${{N={num_gnb}}}
# Centro del mapa en coordenadas OMNeT++ (para torres / gNB fijos):
#   initialX = {cx:.0f}m, initialY = {cy:.0f}m
# Para la variante sin coches: *.manager.launchConfig = xmldoc("{rel_launch}/launch_sin_coches.xml")
""")

    frag = {
        "Network file": os.path.relpath(net_file, plugin_dir).replace(os.sep, "/"),
        "Sumocfg file": os.path.relpath(p(".sumocfg"), plugin_dir).replace(os.sep, "/"),
        "Veins Margin (m)": int(m) if float(m).is_integer() else m,
        "xmin": round(xmin, 2), "xmax": round(xmax, 2),
        "ymin": round(ymin, 2), "ymax": round(ymax, 2),
        "Number of UAVs": n_uavs,
        "UAV Spawn Edge": spawn_edge,
        "Bases": [list(b) for b in bases],
        "uav_data": {str(i): [[0, bases[i][0], bases[i][1], 0, 0]] for i in range(n_uavs)},
    }
    with open(os.path.join(out, "config_fragmento.json"), "w") as f:
        json.dump(frag, f, indent=4)

    # 5) Validacion
    val = None
    if not args.sin_validar:
        t_val = args.tiempo_validacion or args.fin
        for intento in range(4):
            print(f"[Mapa] Validando en SUMO ({t_val} s con trafico, {total_uavs} UAVs)...")
            val = validate(p(".sumocfg"), bases, total_uavs, spawn_edge, t_val, True)
            stats = count_departed(p(".sumocfg"), t_val)
            if val.get("trafico") is not None:
                val["trafico"]["coches_insertados"] = stats.get("Inserted", "?")
            tr = val.get("trafico") or {}
            atasco = (tr.get("coches_parados_>300s_al_final", 0) > 0
                      or tr.get("pendientes_de_insertar", 0) > 20)
            if not (auto_period and atasco) or intento == 3:
                break
            period = round(period * 1.5, 1)
            print(f"[Mapa] Hay atascos: genero menos coches (uno cada {period:g} s) y vuelvo a validar")
            build_routes(net_file, net, p(".vtypes.xml"), p(".trips.xml"), p(".rou.xml"),
                         args.fin, period, args.semilla, min_dist)
            n_cars = count_vehicles(p(".rou.xml"))
        v2 = validate(p("_sin_coches.sumocfg"), bases, total_uavs, spawn_edge, 5, False)
        val["errores"] += [e + " (sin coches)" for e in v2["errores"]]

    # 6) Informe
    calc_txt = ", calculado" if auto_period else ""
    lines = [f"# Escenario `{name}`", "",
             "## Red", f"- Aristas: {n_edges}",
             f"- Limites SUMO: x = [{xmin:.2f}, {xmax:.2f}], y = [{ymin:.2f}, {ymax:.2f}]  ({W:.0f} x {H:.0f} m)",
             f"- Coches con ruta: {n_cars} (uno cada {period:g} s{calc_txt}, {args.prop_ue:.0%} car_ue)", "",
             "## UAVs",
             f"- Number of UAVs: {n_uavs}  (Relay Mode: {'si' if relay else 'no'}, total en SUMO: {total_uavs})",
             f"- Arista de insercion (`UAV Spawn Edge`): `{spawn_edge}`"
             + ("" if spawn_clean else "  (AVISO: la usan coches)"), "- Bases (coordenadas SUMO):"]
    for i, (b, dd) in enumerate(zip(bases, base_dist)):
        ox, oy = to_omnet(*b)
        lines.append(f"  - base {i}: ({b[0]}, {b[1]})  -> OMNeT ({ox:.0f}, {oy:.0f}); "
                     f"a {dd:.1f} m del carril de coches mas cercano")
    lines += ["", "## config.json (copiar a mano estas claves, ver `config_fragmento.json`)"]
    for k in ("Network file", "Sumocfg file", "xmin", "xmax", "ymin", "ymax", "UAV Spawn Edge"):
        lines.append(f"- \"{k}\": {json.dumps(frag[k])}")
    lines.append("- \"uav_data\": solo cambia el primer punto (la base) de cada UAV, ver arriba")
    lines += ["", "## OMNeT++ (`mapa.ini`)",
              f"- playgroundSizeX/Y = {pg_x} m / {pg_y} m (red + 2 x margen {m:g})",
              f"- Espera de gNodeB: initialX = {wait_x} m",
              f"- numGnb = {num_gnb}",
              f"- Centro del mapa en coordenadas OMNeT++: ({cx:.0f}, {cy:.0f})", "",
              "## Gemelo digital",
              f"- El mapa ocupa x = [{m:g}, {m + W:.0f}], y = [{m:g}, {m + H:.0f}] en coordenadas OMNeT++.",
              f"- `AREA_SIZE_X/Y` de los `digital_twin_*.py`: {pg_x} / {pg_y} para cubrirlo entero "
              f"(ahora estan puestos al tamano de Madrid sin margen: 1410 / 1212).", ""]
    if val is not None:
        lines += ["## Validacion en SUMO", f"- Plugin sin cambios: {val.get('legacy')}"]
        for k, v in (val.get("trafico") or {}).items():
            lines.append(f"- {k}: {v}")
        lines += [f"- ERROR: {e}" for e in val["errores"]]
        lines += [f"- AVISO: {a}" for a in val["avisos"]]
        if not val["errores"] and not val["avisos"]:
            lines.append("- Todo correcto")
    with open(os.path.join(out, "informe.md"), "w") as f:
        f.write("\n".join(lines) + "\n")

    print("\n" + "\n".join(lines))
    print(f"\n[Mapa] Escenario generado en {out}")
    if val is not None and val["errores"]:
        if args.activar:
            print("[Mapa] No se activa porque la validacion ha dado errores")
        sys.exit(1)
    if args.activar:
        activate(out, launch_dir, plugin_dir)


if __name__ == "__main__":
    main()
