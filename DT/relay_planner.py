"""
relay_planner.py - colocacion de los UAV relay (modo IAB) desde el gemelo digital.

ESCENARIO
    Una estacion base sin cable al nucleo (estacion AISLADA: gnbIso + su MT,
    mtIso) se conecta al DONANTE (gnbDonor + duDonor, con cable al UPF) por una
    cadena de UAVs relay. Cada UAV lleva un MT (se engancha al nodo anterior de
    la cadena) y un DU (da servicio al MT del nodo siguiente). Los UAVs no dan
    cobertura a los coches: solo hacen de backhaul.

        duDonor ))) relay 0 ))) relay 1 ))) ... ))) relay K-1 ))) mtIso
         salto 0     salto 1     salto 2             salto K

    La cadena es fija (la marca el .ini: relayMt[0] cuelga de duDonor,
    relayMt[i] de relayDu[i-1] y mtIso del ultimo relay), asi que el relay i es
    siempre el i-esimo empezando por el donante. Este modulo decide DONDE va
    cada relay y CUANTOS harian falta.

MODELO DE ENLACE
    Reproduce el calculo de la simulacion (UavChannelModel + Simu5G):
      - perdidas segun el tipo de enlace (torre <-> UAV: 3GPP TR 36.777 UMa-AV;
        UAV <-> UAV: espacio libre; torre <-> torre: 3GPP TR 38.901 UMa, que es
        lo que hace UavChannelModel con dos torres, con la altura de UE de
        Simu5G), con la probabilidad de LoS de cada modelo;
      - SINR = potencia + ganancias - perdida de cable - perdidas - ruido, con
        las constantes por defecto de Simu5G (ganancia gNB 18 dBi, ruido
        termico -104.5 dBm, figura de ruido 7 dB en UE y 5 dB en gNB, cable 2 dB).
        Las interferencias estan desactivadas en el .ini (opcion por defecto de
        Simu5G), asi que la SINR es la relacion senal/ruido.
    De cada salto se toma la peor direccion (subida o bajada) menos un margen
    de desvanecimiento (MARGIN_DB). La perdida media combina LoS y NLoS con su
    probabilidad (en dB), como hace Al-Hourani.

COLOCACION (maximo de la SINR minima)
    Los relays van a la altura RELAY_ALTITUDE sobre la recta donante-aislada.
    Para K relays se busca la mayor SINR S tal que exista una colocacion con
    todos los saltos >= S: se coloca cada relay lo mas lejos posible del
    anterior cumpliendo S (con perdidas crecientes con la distancia, esa
    estrategia voraz es optima) y se comprueba que el ultimo salto llega. S se
    ajusta por biseccion. El resultado equilibra los saltos: ninguno queda
    mucho peor que los demas.

NUMERO NECESARIO
    El menor K (0, 1, 2...) cuya SINR minima alcanza HOP_SINR_TARGET_DB. Con
    K = 0 el MT de la estacion aislada habla directamente con el donante.
    Se informa aunque la flota tenga otro numero de UAVs: la simulacion
    funciona con los que haya y el informe dice cuantos harian falta.

CORRECCION CON MEDIDAS
    El MT_Report de cada MT trae la SINR medida en su salto. Cuando el relay
    esta en su sitio, la diferencia entre medida y prediccion se acumula (media
    movil) como correccion de ese salto, y cada PLAN_INTERVAL se vuelve a
    colocar la cadena con el modelo corregido. Si algun objetivo cambia mas de
    MOVE_TOL, se manda un MOVE_BATCH.

ORDENES AL PLUGIN (las mismas del modo bajo demanda)
    DEPLOY al relay en STANDBY (con su posicion de la cadena), MOVE_BATCH a los
    relays en MISSION cuyo objetivo cambia.

PUESTOS Y RELEVOS
    El relay i de la cadena es un PUESTO (relayMt[i] + relayDu[i]). Con el
    "Relay Mode" del plugin, el puesto va en uav<i> o en su pareja
    uav<i+N>: cuando el UAV de servicio cruza el umbral de relevo, el plugin
    manda a la pareja a su posicion, y cuando el primero se retira el equipo
    de red pasa a la pareja (UavFollowerMobility.partnerSumoId). El
    GNB_Report de relayDu[i] trae en "sumo_id" el UAV que ocupa el puesto, y
    las ordenes se mandan a ese UAV. Si no hay relevo disponible, el puesto
    queda vacio y la cadena se corta en ese salto hasta que se pueda
    desplegar otro UAV.

Coordenadas de OMNeT++, como el resto del gemelo.
"""

import math


# ================= CONFIGURACION DEL MODO IAB =================

ENABLE_IAB = True

# Posiciones de las estaciones fijas (deben coincidir con el [Config IAB] de
# omnetpp.ini). Hacen falta aqui porque la telemetria de la estacion aislada
# solo llega al gemelo a traves de la cadena de relays: al empezar, con los
# UAVs en la base, no hay forma de saber de ella por la red.
DONOR_POS = (700.0, 605.0, 25.0)     # duDonor (DU de backhaul del donante)
ISO_MT_POS = (1250.0, 955.0, 25.0)   # mtIso (MT de la estacion aislada)
DONOR_NODE = "duDonor"               # nombres de modulo, para comprobar las
ISO_NODE = "gnbIso"                  # posiciones cuando lleguen sus reports

RELAY_ALTITUDE = 100.0               # m. Altura de vuelo de los relays

# Portadoras de backhaul: el salto k usa BACKHAUL_FREQS_GHZ[k % 2] (como el .ini)
BACKHAUL_FREQS_GHZ = (3.5, 3.7)

# Potencias (dBm), iguales que el .ini
P_GNB = 46.0
P_MT = 30.0

# Constantes de Simu5G (LteChannelModel.ned, valores por defecto)
G_GNB = 18.0           # antennGainEnB
G_UE = 0.0             # antennaGainUe
CABLE_LOSS = 2.0
THERMAL_NOISE = -104.5
NF_UE = 7.0
NF_GNB = 5.0
SIMU5G_UE_HEIGHT = 1.5      # ue_height: la usa UMa en enlaces torre-torre
SIMU5G_NODEB_HEIGHT = 25.0  # nodeb_height

# Clasificacion por altura de UavChannelModel
GROUND_MAX_HEIGHT = 5.0
TOWER_MAX_HEIGHT = 35.0

HOP_SINR_TARGET_DB = 20.0   # SINR minima por salto para considerar el backhaul bueno
MARGIN_DB = 3.0             # margen de desvanecimiento sobre la SINR media
MAX_RELAYS_SEARCH = 10      # tope al calcular cuantos harian falta

PLAN_INTERVAL = 10.0        # s de simulacion entre recolocaciones
MOVE_TOL = 25.0             # m. Cambio minimo de objetivo para mandar MOVE
ARRIVAL_RADIUS = 30.0       # m. Distancia 2D a su objetivo para "en posicion"
CORRECTION_ALPHA = 0.2      # peso de cada medida en la correccion del salto
CORRECTION_MAX = 15.0       # dB. Tope de la correccion (evita valores raros)
MT_STALE_TIME = 5.0         # s. Medida de un MT mas antigua: no se usa
DEPLOY_RETRY = 15.0         # s. Sin despegue tras un DEPLOY: se vuelve a mandar
RELAY_SPEED = 20.0          # m/s (informativo, el plugin usa su modelo)

UAV_STATES = ("MISSION", "RETURNING", "CHARGING", "STANDBY", "ABSENT")


# =============================================================================
#   MODELO DE ENLACE (igual que la simulacion)
# =============================================================================

def _log10(x):
    return math.log10(max(x, 1e-9))


def _classify(z):
    if z <= GROUND_MAX_HEIGHT:
        return "ground"
    if z <= TOWER_MAX_HEIGHT:
        return "tower"
    return "air"


def fspl(d3d, fc):
    """Espacio libre (UavChannelModel::freeSpacePathLoss)."""
    return 20.0 * _log10(max(d3d, 1.0)) + 20.0 * _log10(fc) + 32.45


def pl_uma_av(d3d, h_uav, fc, los):
    """3GPP TR 36.777 UMa-AV (UavChannelModel::pathLossUMaAV)."""
    h = min(max(h_uav, 22.5), 300.0)
    d = max(d3d, 1.0)
    pl_los = 28.0 + 22.0 * _log10(d) + 20.0 * _log10(fc)
    if los:
        return pl_los
    pl_nlos = -17.5 + (46.0 - 7.0 * _log10(h)) * _log10(d) + 20.0 * _log10(40.0 * math.pi * fc / 3.0)
    return max(pl_los, pl_nlos)


def p_los_uma_av(d2d, h_uav):
    """TR 36.777 UMa-AV (UavChannelModel::losProbUMaAV)."""
    if h_uav > 100.0:
        return 1.0
    h = max(h_uav, 22.5)
    d1 = max(460.0 * _log10(h) - 700.0, 18.0)
    p1 = 4300.0 * _log10(h) - 3800.0
    if d2d <= d1:
        return 1.0
    return d1 / d2d + math.exp(-d2d / p1) * (1.0 - d1 / d2d)


def pl_uma(d3d, d2d, fc, los):
    """3GPP TR 38.901 UMa tal como lo calcula Simu5G
    (NRChannelModel_3GPP38_901::computeUrbanMacro, con la altura de UE de Simu5G)."""
    d2d = max(d2d, 10.0)
    d3d = max(d3d, 10.0)
    h_bs, h_ue = SIMU5G_NODEB_HEIGHT, SIMU5G_UE_HEIGHT
    h_env = 1.0
    dbp = 4.0 * (h_bs - h_env) * (h_ue - h_env) * (fc * 1e9) / 299792458.0
    if d2d < dbp:
        pl_los = 28.0 + 22.0 * _log10(d3d) + 20.0 * _log10(fc)
    else:
        pl_los = (28.0 + 40.0 * _log10(d3d) + 20.0 * _log10(fc)
                  - 9.0 * _log10(dbp * dbp + (h_bs - h_ue) ** 2))
    if los:
        return pl_los
    pl_nlos = 13.54 + 39.08 * _log10(d3d) + 20.0 * _log10(fc) - 0.6 * (h_ue - 1.5)
    return max(pl_los, pl_nlos)


def p_los_uma(d2d):
    """TR 38.901 UMa, UE a menos de 13 m (UavChannelModel::losProbUMa)."""
    if d2d <= 18.0:
        return 1.0
    return 18.0 / d2d + math.exp(-d2d / 63.0) * (1.0 - 18.0 / d2d)


def mean_path_loss(a, b, fc):
    """Perdida media (dB) entre dos puntos (x, y, z), segun el tipo de enlace."""
    d2d = math.hypot(a[0] - b[0], a[1] - b[1])
    d3d = math.sqrt(d2d * d2d + (a[2] - b[2]) ** 2)
    ca, cb = _classify(a[2]), _classify(b[2])
    if ca == "air" and cb == "air":
        return fspl(d3d, fc)
    if ca == "air" or cb == "air":
        other = cb if ca == "air" else ca
        h_high = max(a[2], b[2])
        if other == "ground":
            # Al-Hourani (aire-suelo): no se usa en la cadena, por completitud
            theta = math.degrees(math.atan2(abs(a[2] - b[2]), max(d2d, 1e-6)))
            pa, pb = 9.61, 0.16
            p = 1.0 / (1.0 + pa * math.exp(-pb * (theta - pa)))
            return fspl(d3d, fc) + p * 1.0 + (1.0 - p) * 20.0
        p = p_los_uma_av(d2d, h_high)
        return p * pl_uma_av(d3d, h_high, fc, True) + (1.0 - p) * pl_uma_av(d3d, h_high, fc, False)
    p = p_los_uma(d2d)
    return p * pl_uma(d3d, d2d, fc, True) + (1.0 - p) * pl_uma(d3d, d2d, fc, False)


def hop_sinr(parent, child, fc):
    """SINR prevista de un salto (padre = DU, hijo = MT): la peor direccion.
    Devuelve (sinr_min, sinr_bajada, sinr_subida) en dB, sin margen."""
    pl = mean_path_loss(parent, child, fc)
    dl = P_GNB + G_GNB + G_UE - CABLE_LOSS - pl - (THERMAL_NOISE + NF_UE)
    ul = P_MT + G_UE + G_GNB - CABLE_LOSS - pl - (THERMAL_NOISE + NF_GNB)
    return min(dl, ul), dl, ul


# =============================================================================
#   COLOCACION
# =============================================================================

def _point(start, end, t, z):
    return (start[0] + t * (end[0] - start[0]), start[1] + t * (end[1] - start[1]), z)


def _hop_ok(parent, child, k, target, corr):
    fc = BACKHAUL_FREQS_GHZ[k % 2]
    s = hop_sinr(parent, child, fc)[0] - MARGIN_DB + corr.get(k, 0.0)
    return s >= target


def _place_greedy(donor, iso, k_relays, target, alt, corr):
    """Coloca k_relays lo mas lejos posible uno de otro con todos los saltos
    >= target. Devuelve la lista de puntos o None si no se llega."""
    relays = []
    prev = donor
    t_prev = 0.0
    for k in range(k_relays):
        # Buscar el t mas alto en [t_prev, 1] con salto k >= target
        if not _hop_ok(prev, _point(donor, iso, t_prev, alt), k, target, corr):
            return None
        lo, hi = t_prev, 1.0
        if _hop_ok(prev, _point(donor, iso, hi, alt), k, target, corr):
            lo = hi
        else:
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                if _hop_ok(prev, _point(donor, iso, mid, alt), k, target, corr):
                    lo = mid
                else:
                    hi = mid
        p = _point(donor, iso, lo, alt)
        relays.append(p)
        prev, t_prev = p, lo
    if not _hop_ok(prev, iso, k_relays, target, corr):
        return None
    return relays


def _spread(donor, iso, relays, target, alt, corr):
    """La voraz deja a los relays lo mas lejos posible del donante; si sobra
    margen (S por encima del necesario), se reparte hacia el otro lado
    haciendo la misma colocacion desde la estacion aislada y promediando."""
    back = _place_greedy_reverse(donor, iso, len(relays), target, alt, corr)
    if back is None:
        return relays
    return [((a[0] + b[0]) / 2, (a[1] + b[1]) / 2, alt) for a, b in zip(relays, back)]


def _place_greedy_reverse(donor, iso, k_relays, target, alt, corr):
    """Igual que _place_greedy pero empezando por la estacion aislada."""
    relays = []
    nxt = iso
    t_next = 1.0
    for j in range(k_relays):
        k = k_relays - j          # salto entre este relay y el siguiente
        lo, hi = 0.0, t_next      # buscamos el t mas bajo con salto >= target
        if not _hop_ok(_point(donor, iso, t_next, alt), nxt, k, target, corr):
            return None
        if _hop_ok(_point(donor, iso, lo, alt), nxt, k, target, corr):
            hi = lo
        else:
            for _ in range(40):
                mid = 0.5 * (lo + hi)
                if _hop_ok(_point(donor, iso, mid, alt), nxt, k, target, corr):
                    hi = mid
                else:
                    lo = mid
        p = _point(donor, iso, hi, alt)
        relays.insert(0, p)
        nxt, t_next = p, hi
    if not _hop_ok(donor, nxt, 0, target, corr):
        return None
    return relays


def chain_sinrs(donor, iso, relays, corr=None):
    """SINR prevista de cada salto (con margen y correcciones)."""
    corr = corr or {}
    nodes = [donor] + list(relays) + [iso]
    out = []
    for k in range(len(nodes) - 1):
        fc = BACKHAUL_FREQS_GHZ[k % 2]
        out.append(hop_sinr(nodes[k], nodes[k + 1], fc)[0] - MARGIN_DB + corr.get(k, 0.0))
    return out


def plan_chain(donor, iso, k_relays, alt=RELAY_ALTITUDE, corr=None):
    """Mejor colocacion de k_relays (maximo de la SINR minima).
    Devuelve (lista de puntos, SINR minima prevista en dB)."""
    corr = corr or {}
    if k_relays == 0:
        return [], min(chain_sinrs(donor, iso, [], corr))
    lo, hi = -40.0, 120.0
    best = None
    for _ in range(50):
        mid = 0.5 * (lo + hi)
        placed = _place_greedy(donor, iso, k_relays, mid, alt, corr)
        if placed is not None:
            lo, best = mid, placed
        else:
            hi = mid
    if best is None:
        # Ni con -40 dB: se reparten uniformemente (no deberia pasar)
        best = [_point(donor, iso, (i + 1) / (k_relays + 1), alt) for i in range(k_relays)]
    else:
        best = _spread(donor, iso, best, lo, alt, corr)
    return best, min(chain_sinrs(donor, iso, best, corr))


def relays_needed(donor, iso, alt=RELAY_ALTITUDE, target=HOP_SINR_TARGET_DB, corr=None):
    """Menor numero de relays con todos los saltos >= target (o None si ni con
    MAX_RELAYS_SEARCH). Devuelve (n, sinr_minima_con_n)."""
    for k in range(MAX_RELAYS_SEARCH + 1):
        _, s = plan_chain(donor, iso, k, alt, corr)
        if s >= target:
            return k, s
    return None, None


# =============================================================================
#   GESTOR DE LA CADENA (se llama desde el gemelo)
# =============================================================================

class RelayPlanner:

    def __init__(self, dt):
        self.dt = dt
        self.enabled = ENABLE_IAB
        self.donor = DONOR_POS
        self.iso = ISO_MT_POS
        self.corr = {}               # salto -> correccion (dB) aprendida
        self.mt_reports = {}         # nodo MT -> ultimo MT_Report
        self.targets = {}            # indice relay -> (x, y, z) objetivo actual
        self.pending = {}            # puesto -> t del DEPLOY sin confirmar
        self.last_state = {}
        self.last_uav = {}           # puesto -> UAV que lo ocupaba
        self._last_plan = None
        self._k_seen = None
        self.events = []
        self.plan_log = []
        self.needed = None
        if self.enabled:
            n, s = relays_needed(self.donor, self.iso)
            self.needed = n
            d = math.hypot(self.donor[0] - self.iso[0], self.donor[1] - self.iso[1])
            direct = chain_sinrs(self.donor, self.iso, [])[0]
            print(f"[IAB] Donante {self.donor[:2]} -> aislada {self.iso[:2]}: {d:.0f} m, "
                  f"enlace directo {direct:.1f} dB (objetivo {HOP_SINR_TARGET_DB:.0f} dB por salto)")
            if n is None:
                print(f"[IAB] Ni con {MAX_RELAYS_SEARCH} relays se llega al objetivo")
            else:
                print(f"[IAB] Relays necesarios segun el modelo: {n} "
                      f"(SINR minima prevista {s:.1f} dB)")

    # ------------------------------------------------------------- lectura

    def on_mt_report(self, data):
        node = data.get("node") or f"mt{data.get('ue_index')}"
        self.mt_reports[node] = data

    def _relays(self):
        """Relays (DU de cada UAV) segun los GNB_Report: gnb_index -> datos."""
        out = {}
        for _, nd in self.dt.G.nodes(data=True):
            if nd.get('node_type') != 'gnb':
                continue
            node = nd.get('node_name', '')
            if not node.startswith('relayDu'):
                continue
            idx = nd.get('gnb_index')
            sumo_id = nd.get('sumo_id', '')
            try:
                uav = int(sumo_id[3:]) if sumo_id.startswith('uav') else idx
            except ValueError:
                uav = idx
            out[idx] = {
                'uav': uav,                       # UAV que ocupa el puesto
                'state': nd.get('uav_state', 'UNKNOWN'),
                'x': nd.get('pos_x', 0.0), 'y': nd.get('pos_y', 0.0),
                'z': nd.get('pos_z', 0.0),
                'last_update': nd.get('last_update', 0.0)}
        return out

    def _check_fixed(self):
        """Avisa si las posiciones de las estaciones fijas no son las del .ini."""
        for _, nd in self.dt.G.nodes(data=True):
            name = nd.get('node_name')
            if name not in (DONOR_NODE, ISO_NODE) or nd.get('_checked'):
                continue
            ref = self.donor if name == DONOR_NODE else self.iso
            d = math.hypot(nd.get('pos_x', 0) - ref[0], nd.get('pos_y', 0) - ref[1])
            if d > 20.0:
                print(f"[IAB] AVISO: {name} esta en ({nd.get('pos_x'):.0f}, {nd.get('pos_y'):.0f}) "
                      f"y el planificador usa ({ref[0]:.0f}, {ref[1]:.0f}). Revisa "
                      f"DONOR_POS / ISO_MT_POS en relay_planner.py")
            nd['_checked'] = True

    # -------------------------------------------------------- bucle principal

    def update(self, sim_time):
        if not self.enabled or sim_time is None:
            return
        relays = self._relays()
        if not relays:
            return
        self._check_fixed()
        k = len(relays)
        if k != self._k_seen:
            self._k_seen = k
            self._announce(k)

        self._track_states(relays, sim_time)
        self._learn(relays, sim_time)

        replan = self._last_plan is None or sim_time - self._last_plan >= PLAN_INTERVAL
        if replan:
            self._last_plan = sim_time
            self._plan(relays, k, sim_time)
        self._deploy(relays, sim_time)

    def _announce(self, k):
        pts, s = plan_chain(self.donor, self.iso, k)
        print(f"[IAB] {k} UAV relay disponibles. SINR minima prevista con {k}: {s:.1f} dB")
        if self.needed is not None:
            if k < self.needed:
                print(f"[IAB] Faltan {self.needed - k} relays para {HOP_SINR_TARGET_DB:.0f} dB "
                      f"por salto; la cadena funciona con los {k} disponibles")
            elif k > self.needed:
                print(f"[IAB] Sobran {k - self.needed} relays respecto al minimo; "
                      f"se usan todos para mejorar los saltos")
        for i, p in enumerate(pts):
            print(f"[IAB]   relay {i} -> ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f})")

    def _track_states(self, relays, t):
        for idx, r in relays.items():
            prev_uav = self.last_uav.get(idx)
            if prev_uav is not None and r['uav'] != prev_uav:
                print(f"[IAB] t={t:.0f}s relevo en el relay {idx}: UAV {prev_uav} -> "
                      f"UAV {r['uav']} ({r['state']})")
                self._log(t, 'RELIEF', idx, uav_from=prev_uav, uav_to=r['uav'], state=r['state'])
                self.pending.pop(idx, None)
            self.last_uav[idx] = r['uav']

            prev = self.last_state.get(idx)
            st = r['state']
            if prev is not None and st != prev:
                if prev == 'MISSION' and st != 'MISSION':
                    print(f"[IAB] t={t:.0f}s relay {idx} deja la cadena ({st}): "
                          f"backhaul cortado en el salto {idx}")
                    self._log(t, 'BREAK', idx, state=st)
                if st == 'MISSION':
                    self.pending.pop(idx, None)
                    self._log(t, 'TAKEOFF', idx)
            self.last_state[idx] = st

    def _arrived(self, idx, r):
        tgt = self.targets.get(idx)
        return (tgt is not None and r['state'] == 'MISSION'
                and math.hypot(r['x'] - tgt[0], r['y'] - tgt[1]) <= ARRIVAL_RADIUS)

    def _learn(self, relays, t):
        """Correccion por salto con la SINR medida por el MT de ese salto,
        solo si los dos extremos estan en su sitio."""
        k = len(relays)
        nodes = {i: relays[i] for i in relays}
        for hop in range(k + 1):
            mt = f"relayMt[{hop}]" if hop < k else "mtIso"
            rep = self.mt_reports.get(mt)
            if not rep or t - rep.get('timestamp', 0) > MT_STALE_TIME:
                continue
            sinr = rep.get('network', {}).get('sinr', -999.0)
            if sinr is None or sinr <= -900:
                continue
            parent_ok = hop == 0 or self._arrived(hop - 1, nodes.get(hop - 1, {'state': ''}))
            child_ok = hop == k or self._arrived(hop, nodes.get(hop, {'state': ''}))
            if not (parent_ok and child_ok):
                continue
            parent = self.donor if hop == 0 else (nodes[hop - 1]['x'], nodes[hop - 1]['y'], nodes[hop - 1]['z'])
            child = self.iso if hop == k else (nodes[hop]['x'], nodes[hop]['y'], nodes[hop]['z'])
            fc = BACKHAUL_FREQS_GHZ[hop % 2]
            # La medida que llega es la de subida (measuredSinrUl)
            predicted_ul = hop_sinr(parent, child, fc)[2]
            err = sinr - predicted_ul
            old = self.corr.get(hop, 0.0)
            new = (1 - CORRECTION_ALPHA) * old + CORRECTION_ALPHA * err
            self.corr[hop] = max(-CORRECTION_MAX, min(CORRECTION_MAX, new))

    def _plan(self, relays, k, t):
        pts, s = plan_chain(self.donor, self.iso, k, corr=self.corr)
        sinrs = chain_sinrs(self.donor, self.iso, pts, self.corr)
        moves = []
        for idx in range(k):
            p = pts[idx]
            old = self.targets.get(idx)
            changed = old is None or math.hypot(p[0] - old[0], p[1] - old[1]) > MOVE_TOL
            if not changed:
                continue
            self.targets[idx] = p
            r = relays.get(idx)
            if r and r['state'] == 'MISSION' and old is not None:
                # La orden va al UAV que ocupa el puesto ahora
                moves.append({'gnb_index': r['uav'], 'x': round(p[0], 3), 'y': round(p[1], 3),
                              'z': round(p[2], 3), 'speed': RELAY_SPEED, '_slot': idx})
        self.plan_log.append({'sim_time': t, 'targets': [list(p) for p in pts],
                              'min_sinr': s, 'hop_sinr': sinrs,
                              'corrections': dict(self.corr)})
        if moves:
            print(f"[IAB] t={t:.0f}s recolocacion (SINR minima prevista {s:.1f} dB, "
                  f"correcciones {self._fmt_corr()}):")
            for m in moves:
                print(f"[IAB]   relay {m['_slot']} (UAV {m['gnb_index']}) -> ({m['x']:.0f}, {m['y']:.0f})")
            slots = [m.pop('_slot') for m in moves]
            self.dt.send_move_batch(moves)
            for s_idx, m in zip(slots, moves):
                self._log(t, 'MOVE', s_idx, uav=m['gnb_index'], x=m['x'], y=m['y'])

    def _deploy(self, relays, t):
        for idx, r in sorted(relays.items()):
            if r['state'] != 'STANDBY':
                continue
            sent = self.pending.get(idx)
            if sent is not None and t - sent < DEPLOY_RETRY:
                continue
            p = self.targets.get(idx)
            if p is None:
                continue
            uav = r['uav']
            reason = (f"Relay {idx} de la cadena IAB: salto {idx} "
                      f"({'donante' if idx == 0 else f'relay {idx - 1}'} -> relay {idx})")
            if self.dt.plugin.send_deploy(uav, p[0], p[1], p[2], RELAY_SPEED, reason=reason):
                self.pending[idx] = t
                print(f"[IAB] t={t:.0f}s DEPLOY relay {idx} (UAV {uav}) -> "
                      f"({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f})")
                self._log(t, 'DEPLOY', idx, uav=uav, x=p[0], y=p[1])

    # -------------------------------------------------------------- informe

    def _fmt_corr(self):
        if not self.corr:
            return "ninguna"
        return ", ".join(f"salto {k}: {v:+.1f} dB" for k, v in sorted(self.corr.items()))

    def _log(self, t, action, idx, **extra):
        e = {'sim_time': t, 'action': action, 'relay': idx}
        e.update(extra)
        self.events.append(e)

    def summary(self):
        k = self._k_seen or 0
        hops = {}
        for hop in range(k + 1):
            mt = f"relayMt[{hop}]" if hop < k else "mtIso"
            rep = self.mt_reports.get(mt)
            if rep:
                hops[hop] = {'mt': mt, 'last_sinr': rep.get('network', {}).get('sinr'),
                             'parent_id': rep.get('network', {}).get('master_id')}
        return {
            'donor': self.donor, 'isolated': self.iso,
            'altitude': RELAY_ALTITUDE, 'target_db': HOP_SINR_TARGET_DB,
            'margin_db': MARGIN_DB,
            'relays_available': k, 'relays_needed': self.needed,
            'targets': {i: list(p) for i, p in self.targets.items()},
            'corrections_db': self.corr,
            'hops_measured': hops,
            'events': self.events,
            'plans': self.plan_log[-20:],
        }


# =============================================================================
#   Prueba sin simulador:  python relay_planner.py
# =============================================================================

if __name__ == "__main__":
    d = math.hypot(DONOR_POS[0] - ISO_MT_POS[0], DONOR_POS[1] - ISO_MT_POS[1])
    print(f"Donante {DONOR_POS} -> aislada {ISO_MT_POS}: {d:.0f} m, "
          f"relays a {RELAY_ALTITUDE:.0f} m, objetivo {HOP_SINR_TARGET_DB} dB, "
          f"margen {MARGIN_DB} dB\n")
    for k in range(0, 5):
        pts, s = plan_chain(DONOR_POS, ISO_MT_POS, k)
        sinrs = chain_sinrs(DONOR_POS, ISO_MT_POS, pts)
        print(f"K={k}: SINR minima {s:5.1f} dB | saltos " +
              " ".join(f"{x:5.1f}" for x in sinrs))
        for i, p in enumerate(pts):
            print(f"      relay {i}: ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f})")
    n, s = relays_needed(DONOR_POS, ISO_MT_POS)
    print(f"\nRelays necesarios: {n} (SINR minima {s:.1f} dB)")
