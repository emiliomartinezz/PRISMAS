"""
iab_coverage.py - modo IAB con cobertura: topologia de backhaul de los UAVs.

ESCENARIO
    Los UAVs dan cobertura a los coches igual que en el modo normal (los
    despliega el fleet manager y los recoloca el algoritmo de Lucas), pero no
    tienen cable al nucleo. Cada UAV es un nodo IAB: un MT que se engancha por
    radio a su PADRE y un DU que da servicio a los coches y, si hace falta, a
    los MT de otros UAVs. La unica estacion con cable es la torre (donante).

        tower ))) UAV a ))) coches                     (1 salto de backhaul)
              ))) UAV b ))) UAV c ))) coches           (2 saltos)

REGLAS
    1. Cuantos menos saltos, mejor. El padre de cada UAV es el que le da el
       camino mas corto hasta la torre (busqueda en anchura sobre los enlaces
       que llegan a HOP_SINR_TARGET_DB). A igualdad de saltos, el de mejor SINR.
       Si un UAV puede conectarse directamente a la torre, no hay saltos.
    2. Solo se despliegan UAVs relay cuando el fleet manager manda un UAV a dar
       cobertura a un sitio al que no llega ni la torre ni ningun UAV en
       mision (ni a traves de otros). Los relays los coloca la cadena (maximo
       de la SINR minima, relay_planner.plan_chain) entre el nodo conectado
       que da menos saltos y el destino, tambien dan cobertura a los coches y
       el algoritmo de Lucas no los mueve.
    3. Los movimientos del algoritmo de Lucas se limitan para no perder el
       backhaul: si en el destino el UAV no tiene ningun padre posible con
       los mismos saltos (o menos) que ahora, o alguno de sus hijos se queda
       sin enlace, se recorta sobre la recta hasta el punto mas lejano que lo
       mantiene. Un movimiento nunca alarga el camino hasta la torre.

COMO SE APLICA EN LA RED
    El gemelo manda al plugin {"type": "IAB_PARENTS", "parents": [...]}; el
    plugin lo publica en SUMO como parametro "iab_parent" de cada UAV
    ("tower" o "uav<k>") y IabParentController (OMNeT++) hace el cambio de
    padre del MT (handover forzado).

MEDIDAS Y MODELO DE ENLACE
    Como en un despliegue IAB real, el padre se elige con MEDIDAS: cada MT
    mide la senal de todas las estaciones que oye (torre y DUs) en la
    portadora de backhaul y las manda en su MT_Report ("candidates",
    NRPhyUeIab). Esas medidas ya incluyen todo lo que hace el canal en ese
    sitio (LoS o NLoS, shadowing, fading), asi que un UAV cerca de la torre
    pero en sombra puede tener mejor enlace con otro UAV, y al reves.

    Para lo que aun no se puede medir (el enlace en el destino de un
    movimiento, en un despliegue o en la posicion de un relay) se usa el
    modelo de relay_planner.py (UavChannelModel + constantes de Simu5G) con
    margen MARGIN_DB, calibrado con todas las medidas: la diferencia media
    entre medida y modelo (model_bias) se suma a las predicciones.

RELEVOS Y RETIRADAS
    - Un relay que se retira (bateria) cede su papel a su pareja de relevo
      ("Relay Mode") si esta ya esta en mision; si no, el puesto se pierde y,
      si algun UAV se queda sin backhaul, se despliega otro relay (reparacion).
    - Un relay sin UAVs que dependan de el durante RELAY_IDLE_TIME (pasado
      RELAY_GRACE desde su despliegue) vuelve a la base.
    - El fleet manager no puede retirar un UAV del que dependen otros sin
      otro padre posible, ni un relay en uso.

Coordenadas de OMNeT++, como el resto del gemelo.
"""

import math
import re

import fleet_manager
import relay_planner as rp
from fleet_manager import FleetManager


# ================= CONFIGURACION DEL MODO IAB CON COBERTURA =================

ENABLE_IAB_COVERAGE = True

# Torre (donante). Debe coincidir con [Config IABCobertura] de omnetpp.ini
TOWER_POS = (700.0, 600.0, 25.0)
TOWER_NODE = "tower"        # nombre del modulo (GNB_Report "node")
TOWER_NAME = "tower"        # valor del parametro iab_parent para la torre

# Portadora de backhaul (componentCarrier[1] del .ini)
BACKHAUL_FREQ_GHZ = 28.0

UAV_ALTITUDE = 100.0        # m. Altura de los UAVs ("Deploy Altitude (m)" del plugin)

HOP_SINR_TARGET_DB = 20.0   # SINR minima (medida o prevista) para usar un enlace de backhaul
MARGIN_DB = 3.0             # margen de desvanecimiento sobre la SINR media
HYSTERESIS_DB = 3.0         # el enlace con el padre actual se mantiene hasta
                            # HOP_SINR_TARGET_DB - HYSTERESIS_DB (evita cambios
                            # de padre continuos en el limite)

TOPO_INTERVAL = 2.0         # s de simulacion entre decisiones de topologia
PARENT_HOLD = 6.0           # s seguidos con un camino mas corto antes de cambiar
                            # de un padre que sigue funcionando
MIN_PARENT_DWELL = 4.0      # s minimos con un padre antes de cambiarlo (salvo
                            # que el padre deje de servir)
PARENT_REFRESH = 20.0       # s. Se reenvian todos los padres cada tanto

MT_STALE_TIME = 3.0         # s. MT_Report mas antiguo: no se usa
MEAS_MAX_AGE = 3.0          # s. Medida de un candidato mas antigua: no se usa
BIAS_ALPHA = 0.02           # peso de cada medida en la calibracion del modelo
BIAS_MAX = 10.0             # dB. Tope de la calibracion
STATIONARY_TOL = 5.0        # m entre ciclos para considerar quieto a un UAV

RELAY_SPEED = 20.0          # m/s (informativo, el plugin usa su modelo)
MAX_RELAYS = 6              # tope de relays para llegar a un destino
RELAY_GRACE = 120.0         # s tras el despliegue en los que un relay no se retira
RELAY_IDLE_TIME = 30.0      # s sin UAVs que dependan de el antes de retirarlo
PENDING_TIMEOUT = 30.0      # s. DEPLOY de un relay sin despegue: se da por perdido
UNREACH_TIME = 8.0          # s quieto y sin backhaul antes de mandarle relays
MIN_CLIP_MOVE = 10.0        # m. Un movimiento recortado mas corto se descarta

UAV_STATES = fleet_manager.UAV_STATES

# El modelo de enlace y la colocacion de cadenas son los de relay_planner, en
# una sola portadora de backhaul
rp.BACKHAUL_FREQS_GHZ = (BACKHAUL_FREQ_GHZ, BACKHAUL_FREQ_GHZ)
rp.MARGIN_DB = MARGIN_DB
rp.MAX_RELAYS_SEARCH = MAX_RELAYS


def _dist2d(a, b):
    return math.hypot(a[0] - b[0], a[1] - b[1])


def _lerp(a, b, s, z):
    return (a[0] + s * (b[0] - a[0]), a[1] + s * (b[1] - a[1]), z)


def _name(p):
    return TOWER_NAME if p == 'tower' else f"uav{p}"


# =============================================================================
#   TOPOLOGIA DE BACKHAUL
# =============================================================================

class IabTopology:

    def __init__(self, dt):
        self.dt = dt
        self.enabled = ENABLE_IAB_COVERAGE
        self.uavs = {}              # indice UAV -> {'state', 'pos', 'gnb_id'}
        self.tower_id = 1           # macNodeId de la torre (del GNB_Report)
        self.parent = {}            # UAV -> 'tower' o indice del UAV padre
        self.parent_since = {}
        self.better_since = {}
        self.bfs_depth = {}         # saltos minimos posibles (BFS)
        self.depth = {}             # saltos con los padres asignados
        self.children = {}
        self.sent = {}              # UAV -> ultimo padre enviado al plugin
        self._last_send = None
        self.meas = {}              # UAV hijo -> {padre: SINR medida (dB, eq. subida)}
        self.bias = 0.0             # dB. Calibracion del modelo con las medidas
        self.bias_samples = 0
        self.mt_reports = {}        # UAV -> ultimo MT_Report
        self.relays = {}            # UAV -> {'pos', 't', 'idle_since', 'for'}
        self.pending = {}           # UAV -> t del DEPLOY de relay sin confirmar
        self.client_pending = {}    # UAV -> t del DEPLOY de cobertura sin confirmar
        self.client_dest = {}       # UAV -> destino de ese DEPLOY
        self.prev_flying = set()    # UAVs en el aire en el ciclo anterior
        self.last_pos = {}
        self.moving = set()
        self.unreach_since = {}
        self.skip_filter = False
        self._last_run = None
        self._last_tree = None
        self._tower_checked = False
        self._throttle = {}
        self.max_depth_seen = 0
        self.events = []
        self.stats = {'parent_changes': 0, 'moves_clipped': 0, 'moves_dropped': 0,
                      'relay_moves_dropped': 0, 'relays_deployed': 0,
                      'relays_recalled': 0, 'recalls_blocked': 0,
                      'deploys_with_relays': 0, 'deploys_clipped': 0}
        if self.enabled:
            reach = self._direct_reach()
            print(f"[IAB-C] Modo IAB con cobertura: torre en ({TOWER_POS[0]:.0f}, "
                  f"{TOWER_POS[1]:.0f}), backhaul a {BACKHAUL_FREQ_GHZ:g} GHz, "
                  f"objetivo {HOP_SINR_TARGET_DB:.0f} dB por salto (margen {MARGIN_DB:.0f} dB)")
            print(f"[IAB-C] Un UAV a {UAV_ALTITUDE:.0f} m llega directamente a la torre "
                  f"hasta unos {reach:.0f} m; mas lejos hacen falta saltos")

    # ------------------------------------------------------------ utilidades

    @staticmethod
    def _direct_reach():
        d = 0.0
        for step in range(10, 5001, 10):
            p = (TOWER_POS[0] + step, TOWER_POS[1], UAV_ALTITUDE)
            if rp.hop_sinr(TOWER_POS, p, BACKHAUL_FREQ_GHZ)[0] - MARGIN_DB < HOP_SINR_TARGET_DB:
                break
            d = step
        return d

    def _say(self, key, text, every=30.0, t=None):
        """print limitado: el mismo aviso como mucho una vez cada 'every' s."""
        t = t if t is not None else (self.dt.grid.last_update_time or 0.0)
        last = self._throttle.get(key)
        if last is None or t - last >= every:
            self._throttle[key] = t
            print(text)

    def _log(self, t, action, uav, **extra):
        e = {'sim_time': t, 'action': action, 'uav': uav}
        e.update(extra)
        self.events.append(e)

    def pos_of(self, k, planned=None):
        if k == 'tower':
            return TOWER_POS
        if planned and k in planned:
            return planned[k]
        return self.uavs[k]['pos']

    def _at_current(self, k, pos):
        """True si 'pos' es la posicion actual de k (donde se ha medido)."""
        if k == 'tower':
            return True
        u = self.uavs.get(k)
        return u is not None and _dist2d(pos, u['pos']) < 1.0

    def link(self, p, c, planned=None, ppos=None, cpos=None):
        """SINR (dB, equivalente de subida) del enlace padre p -> hijo c.
        En las posiciones actuales, la medida del MT de c si la hay; si no (o
        en posiciones futuras), el modelo con margen y calibracion."""
        a = ppos if ppos is not None else self.pos_of(p, planned)
        b = cpos if cpos is not None else self.pos_of(c, planned)
        if self._at_current(p, a) and self._at_current(c, b):
            m = self.meas.get(c, {}).get(p)
            if m is not None:
                return m
        return self.predict(a, b)

    def predict(self, a, b):
        """SINR prevista por el modelo calibrado entre dos posiciones."""
        return rp.hop_sinr(a, b, BACKHAUL_FREQ_GHZ)[0] - MARGIN_DB + self.bias

    def _chain_corr(self):
        """Calibracion para planificar cadenas de relays (todos sus saltos)."""
        return {k: self.bias for k in range(MAX_RELAYS + 2)}

    def _edge_ok(self, p, c, planned=None, cpos=None):
        # Histeresis solo para el padre con el que ya estaba volando
        keep = c in self.prev_flying and self.parent.get(c) == p
        thr = HOP_SINR_TARGET_DB - (HYSTERESIS_DB if keep else 0.0)
        return self.link(p, c, planned, cpos=cpos) >= thr

    def _state(self, k):
        u = self.uavs.get(k)
        return u['state'] if u else 'ABSENT'

    def _mission(self):
        return {i for i, u in self.uavs.items() if u['state'] == 'MISSION'}

    def _flying(self):
        # Los que vuelven a la base siguen dando cobertura: necesitan padre,
        # pero no pueden ser padres de nadie
        return {i for i, u in self.uavs.items() if u['state'] in ('MISSION', 'RETURNING')}

    def _allowed_parent(self, p):
        return p == 'tower' or self._state(p) == 'MISSION'

    def subtree(self, u):
        out, stack = set(), list(self.children.get(u, []))
        while stack:
            c = stack.pop()
            if c not in out:
                out.add(c)
                stack.extend(self.children.get(c, []))
        return out

    def _creates_cycle(self, c, p, assign):
        seen = set()
        while p != 'tower' and p is not None:
            if p == c or p in seen:
                return True
            seen.add(p)
            p = assign.get(p, self.parent.get(p, 'tower'))
        return False

    def partner(self, u):
        fleet = self.dt.fleet
        if not getattr(fleet, 'relay_pairs', False):
            return None
        s = fleet_manager.FLEET_SLOTS
        return u + s if u < s else u - s

    # ------------------------------------------------------------- lectura

    def on_mt_report(self, data):
        m = re.search(r'\[(\d+)\]', str(data.get('node', '')))
        if m:
            self.mt_reports[int(m.group(1))] = data

    def _snapshot(self):
        uavs = {}
        for _, nd in self.dt.G.nodes(data=True):
            if nd.get('node_type') != 'gnb':
                continue
            if nd.get('node_name') == TOWER_NODE:
                self.tower_id = nd.get('gnb_id', self.tower_id)
                if not self._tower_checked:
                    d = _dist2d((nd.get('pos_x', 0), nd.get('pos_y', 0)), TOWER_POS)
                    if d > 20.0:
                        print(f"[IAB-C] AVISO: la torre esta en ({nd.get('pos_x'):.0f}, "
                              f"{nd.get('pos_y'):.0f}) y el gemelo usa TOWER_POS = "
                              f"({TOWER_POS[0]:.0f}, {TOWER_POS[1]:.0f}). Revisa iab_coverage.py")
                    self._tower_checked = True
                continue
            idx = nd.get('gnb_index', -1)
            state = nd.get('uav_state', 'UNKNOWN')
            if idx is None or idx < 0 or state not in UAV_STATES:
                continue
            uavs[idx] = {'state': state, 'gnb_id': nd.get('gnb_id'),
                         'pos': (nd.get('pos_x', 0.0), nd.get('pos_y', 0.0),
                                 nd.get('pos_z', 0.0) or UAV_ALTITUDE)}
        self.uavs = uavs

    # -------------------------------------------------------- bucle principal

    def update(self, sim_time):
        if not self.enabled or sim_time is None:
            return
        if self._last_run is not None and sim_time - self._last_run < TOPO_INTERVAL:
            return
        self._last_run = t = sim_time
        self._snapshot()
        if not self.uavs:
            return
        self.moving = {i for i, u in self.uavs.items()
                       if i in self.last_pos and _dist2d(u['pos'], self.last_pos[i]) > STATIONARY_TOL}

        self._refresh_pending(t)
        self._relay_reliefs(t)
        self._collect_measurements(t)
        self._compute_tree(t)
        self._send_parents(t)
        self._manage_relays(t)
        self._repair(t)

        self.last_pos = {i: u['pos'] for i, u in self.uavs.items()}
        self.prev_flying = self._flying()

    # --------------------------------------------------------------- medidas

    def _collect_measurements(self, t):
        """Medidas de los padres candidatos de cada UAV (MT_Report "candidates")
        y calibracion del modelo con ellas."""
        id2key = {self.tower_id: 'tower'}
        id2key.update({u['gnb_id']: i for i, u in self.uavs.items() if u.get('gnb_id') is not None})
        flying = self._flying()
        meas = {}
        for i, rep in self.mt_reports.items():
            if i not in flying or t - rep.get('timestamp', -1e9) > MT_STALE_TIME:
                continue
            rp_pos = rep.get('position') or {}
            cpos = (rp_pos.get('x', 0.0), rp_pos.get('y', 0.0), rp_pos.get('z', UAV_ALTITUDE))
            for cand in rep.get('candidates', []):
                k = id2key.get(cand.get('id'))
                if k is None or k == i or cand.get('age', 99.0) > MEAS_MAX_AGE:
                    continue
                if k != 'tower' and self._state(k) not in ('MISSION', 'RETURNING'):
                    continue    # DU aparcado
                # La medida es la SINR de bajada; el enlace lo limita la subida
                # (MT a 30 dBm), con la misma perdida: misma diferencia que el modelo
                dl, ul = rp.hop_sinr(self.pos_of(k), cpos, BACKHAUL_FREQ_GHZ)[1:3]
                measured_ul = cand['sinr_dl'] - (dl - ul)
                meas.setdefault(i, {})[k] = measured_ul
                if i not in self.moving:
                    err = measured_ul - ul
                    self.bias = max(-BIAS_MAX, min(BIAS_MAX,
                                    (1 - BIAS_ALPHA) * self.bias + BIAS_ALPHA * err))
                    self.bias_samples += 1
        self.meas = meas

    # ------------------------------------------------------------- arbol

    def _compute_tree(self, t):
        flying = self._flying()
        mission = self._mission()

        # Saltos minimos posibles: BFS desde la torre por enlaces validos
        depth = {'tower': 0}
        frontier = ['tower']
        while frontier:
            nxt = []
            for p in frontier:
                for c in sorted(flying):
                    if c in depth or c == p:
                        continue
                    if self._edge_ok(p, c):
                        depth[c] = depth[p] + 1
                        if c in mission:
                            nxt.append(c)
            frontier = nxt
        self.bfs_depth = depth

        assign = {}
        for c in sorted(flying, key=lambda k: (depth.get(k, 99), k)):
            cur = self.parent.get(c, 'tower')
            cur_ok = (self._allowed_parent(cur) and cur != c
                      and self._edge_ok(cur, c) and not self._creates_cycle(c, cur, assign))
            if c in depth:
                cands = [p for p in ['tower'] + sorted(mission)
                         if p != c and depth.get(p) == depth[c] - 1 and self._edge_ok(p, c)]
                if cur in cands:
                    choice = cur
                    self.better_since.pop(c, None)
                else:
                    best = max(cands, key=lambda p: self.link(p, c))
                    if cur_ok:
                        # El padre actual sigue sirviendo, pero hay un camino mas
                        # corto: se cambia si se mantiene PARENT_HOLD segundos
                        since = self.better_since.setdefault(c, t)
                        choice = best if t - since >= PARENT_HOLD else cur
                    else:
                        choice = best
            else:
                # Sin backhaul posible: se mantiene el padre si sigue en mision;
                # si no, el de mejor SINR (aunque no llegue al objetivo)
                if self._allowed_parent(cur) and cur != c and not self._creates_cycle(c, cur, assign):
                    choice = cur
                else:
                    opts = [p for p in ['tower'] + sorted(mission)
                            if p != c and not self._creates_cycle(c, p, assign)]
                    choice = max(opts, key=lambda p: self.link(p, c))
            if (choice != cur and cur_ok
                    and t - self.parent_since.get(c, -1e9) < MIN_PARENT_DWELL):
                choice = cur
            assign[c] = choice

        for i in self.uavs:
            if i not in flying:
                assign[i] = 'tower'      # en la base: su DU esta aparcado

        for i, p in assign.items():
            old = self.parent.get(i)
            if old is not None and p != old:
                self.parent_since[i] = t
                self.better_since.pop(i, None)
                if i in flying:
                    self.stats['parent_changes'] += 1
                    self._log(t, 'PARENT', i, old=_name(old), new=_name(p))
            elif old is None:
                self.parent_since[i] = t
        self.parent = assign

        # Saltos reales y arbol de hijos
        self.children = {}
        for c, p in assign.items():
            if c in flying and p != 'tower':
                self.children.setdefault(p, []).append(c)
        self.depth = {}
        for c in flying:
            d, p, seen = 1, assign[c], set()
            while p != 'tower' and p not in seen:
                seen.add(p)
                d += 1
                p = assign.get(p, 'tower')
            self.depth[c] = d
            self.max_depth_seen = max(self.max_depth_seen, d)

        tree = tuple(sorted((c, assign[c], c in depth) for c in flying))
        if tree != self._last_tree:
            self._last_tree = tree
            parts = []
            for c in sorted(flying, key=lambda k: (self.depth[k], k)):
                tag = "" if c in depth else " SIN BACKHAUL"
                role = " (relay)" if c in self.relays else ""
                parts.append(f"uav{c}{role} <- {_name(assign[c])} "
                             f"[{self.depth[c]} salto(s), {self.link(assign[c], c):.0f} dB{tag}]")
            print(f"[IAB-C] t={t:.0f}s backhaul: " + ("; ".join(parts) if parts else "ningun UAV en el aire"))

    def _send_parents(self, t):
        changed = {i: _name(p) for i, p in self.parent.items() if self.sent.get(i) != _name(p)}
        refresh = self._last_send is None or t - self._last_send >= PARENT_REFRESH
        if not changed and not refresh:
            return
        todo = {i: _name(p) for i, p in self.parent.items()} if refresh else changed
        msg = [{'gnb_index': int(i), 'parent': name} for i, name in sorted(todo.items())]
        if self.dt.plugin.send_parents(msg):
            self.sent.update(todo)
            self._last_send = t

    # ----------------------------------------------------- planes de enlace

    def _anchors(self, exclude):
        """Nodos con backhaul que pueden ser padre: la torre y los UAVs en mision
        alcanzables, menos los excluidos. -> [(nodo, saltos)]"""
        out = [('tower', 0)]
        for k in sorted(self._mission()):
            if k in exclude or k not in self.bfs_depth:
                continue
            out.append((k, self.bfs_depth[k]))
        return out

    def plan_for(self, u, target):
        """Como conectar el UAV u en 'target': directo a un nodo con backhaul o
        con una cadena de relays desde el que de menos saltos."""
        exclude = {u} | self.subtree(u)
        anchors = self._anchors(exclude)
        direct = [(d + 1, -self.link(a, u, cpos=target), a) for a, d in anchors
                  if self.link(a, u, cpos=target) >= HOP_SINR_TARGET_DB]
        if direct:
            hops, _, a = min(direct)
            return {'kind': 'direct', 'parent': a, 'hops': hops}
        def d_of(a):
            return 0 if a == 'tower' else self.bfs_depth.get(a, 0)
        best = None
        for a, d in anchors:
            n, _ = rp.relays_needed(self.pos_of(a), target, UAV_ALTITUDE, HOP_SINR_TARGET_DB,
                                    self._chain_corr())
            if n is None:
                continue
            key = (d + n + 1, n)
            if best is None or key < best[0]:
                best = (key, a, n)
        if best is None:
            return None
        (hops, n), a, n = best
        # Si el enlace directo no llega (medido) pero el modelo cree que si,
        # hace falta al menos un relay
        n = max(n, 1)
        return {'kind': 'relays', 'anchor': a, 'n': n, 'hops': d_of(a) + n + 1}

    def _chain_ok(self, apos, target, k):
        if k == 0:
            return self.predict(apos, target) >= HOP_SINR_TARGET_DB
        return rp.plan_chain(apos, target, k, UAV_ALTITUDE, self._chain_corr())[1] >= HOP_SINR_TARGET_DB

    def _reachable_point(self, apos, target, k):
        """Punto mas lejano de la recta ancla -> destino al que se llega con k relays."""
        lo, hi = 0.0, 1.0
        for _ in range(25):
            mid = 0.5 * (lo + hi)
            if self._chain_ok(apos, _lerp(apos, target, mid, target[2]), k):
                lo = mid
            else:
                hi = mid
        return _lerp(apos, target, lo, target[2])

    def _free_standby(self, exclude=()):
        """UAVs en STANDBY cuyo puesto esta libre (mismo criterio que el fleet manager)."""
        fleet = self.dt.fleet
        busy = set()
        for i, u in self.uavs.items():
            if u['state'] == 'MISSION' and i not in fleet.recalled:
                busy.add(fleet.slot_of(i))
        busy |= {fleet.slot_of(i) for i in fleet.pending}
        busy |= {fleet.slot_of(i) for i in self.pending}
        busy |= {fleet.slot_of(i) for i in self.client_pending}
        busy |= {fleet.slot_of(i) for i in exclude}
        return [i for i, u in sorted(self.uavs.items())
                if u['state'] == 'STANDBY' and i not in fleet.pending
                and i not in self.pending and i not in self.client_pending
                and fleet.slot_of(i) not in busy]

    def _deploy_chain(self, anchor, target, k, free, client, t):
        """Despliega k relays (de 'free') en la cadena ancla -> target."""
        if k <= 0:
            return []
        pts, s = rp.plan_chain(self.pos_of(anchor), target, k, UAV_ALTITUDE, self._chain_corr())
        used = []
        fleet = self.dt.fleet
        avail = list(free)
        for j, p in enumerate(pts):
            if not avail:
                break
            r = min(avail, key=lambda i: (_dist2d(self.uavs[i]['pos'], p), i))
            avail = [i for i in avail if fleet.slot_of(i) != fleet.slot_of(r)]
            reason = (f"Relay IAB {j + 1}/{k} para el UAV {client}: backhaul "
                      f"{_name(anchor)} -> UAV {client} (SINR minima prevista {s:.0f} dB)")
            if self.dt.plugin.real.send_deploy(r, p[0], p[1], p[2], RELAY_SPEED, reason):
                self.relays[r] = {'pos': p, 't': t, 'idle_since': None, 'for': client}
                self.pending[r] = t
                used.append(r)
                self.stats['relays_deployed'] += 1
                self._log(t, 'RELAY_DEPLOY', r, x=p[0], y=p[1], client=client, anchor=_name(anchor))
                print(f"[IAB-C] t={t:.0f}s >>> DEPLOY relay UAV {r} -> ({p[0]:.0f}, {p[1]:.0f}, "
                      f"{p[2]:.0f}) ({j + 1}/{k}, para el UAV {client} desde {_name(anchor)})")
        return used

    # ------------------------------------------- ordenes del fleet manager

    def handle_deploy(self, u, x, y, z, speed, reason):
        """DEPLOY del fleet manager: se comprueba si el destino tiene backhaul y,
        si no, se despliegan antes los relays necesarios."""
        real = self.dt.plugin.real
        t = self.dt.grid.last_update_time or 0.0
        if not self.enabled or u not in self.uavs:
            return real.send_deploy(u, x, y, z, speed, reason)
        if u in self.pending or u in self.relays or self.partner(u) in self.pending:
            return False       # ese UAV (o su pareja) acaba de salir como relay
        target = (float(x), float(y), float(z) if z and z > 0 else UAV_ALTITUDE)
        plan = self.plan_for(u, target)
        if plan is not None and plan['kind'] == 'direct':
            note = f"backhaul {_name(plan['parent'])} ({plan['hops']} salto(s))"
            print(f"[IAB-C] t={t:.0f}s DEPLOY UAV {u} -> ({x:.0f}, {y:.0f}): {note}")
            self.client_pending[u] = t
            self.client_dest[u] = target
            return real.send_deploy(u, x, y, z, speed, f"{reason}. {note}" if reason else note)

        if plan is None:
            anchor, need = min(self._anchors({u}),
                               key=lambda ad: _dist2d(self.pos_of(ad[0]), target))[0], MAX_RELAYS + 1
        else:
            anchor, need = plan['anchor'], plan['n']
        free = self._free_standby(exclude={u})
        k = min(need, len(free), MAX_RELAYS)
        dest = target
        if k < need:
            dest = self._reachable_point(self.pos_of(anchor), target, k)
            # Si ya hay un UAV en mision cerca del punto al que se puede llegar,
            # mandar otro no aporta nada
            near = [i for i in self._mission()
                    if _dist2d(self.uavs[i]['pos'], dest) <= fleet_manager.DEPLOY_RADIUS]
            near += [i for i, d in self.client_dest.items()
                     if i in self.client_pending and _dist2d(d, dest) <= fleet_manager.DEPLOY_RADIUS]
            self._say(f"short:{round(x, -2)},{round(y, -2)}",
                      f"[IAB-C] t={t:.0f}s ({x:.0f}, {y:.0f}) necesita {need} relay(s) y solo hay "
                      f"{len(free)} UAV(s) libres: el UAV llegaria hasta ({dest[0]:.0f}, {dest[1]:.0f})"
                      + ("; ya hay un UAV cerca, no se despliega" if near else ""), t=t)
            if near:
                return False
        used = self._deploy_chain(anchor, dest, k, free, u, t)
        if k:
            self.stats['deploys_with_relays'] += 1
        if dest is not target:
            self.stats['deploys_clipped'] += 1
        note = (f"backhaul {_name(anchor)} + {len(used)} relay(s)"
                + ("" if dest is target else f", destino limitado a ({dest[0]:.0f}, {dest[1]:.0f})"))
        print(f"[IAB-C] t={t:.0f}s DEPLOY UAV {u} -> ({dest[0]:.0f}, {dest[1]:.0f}): {note}")
        self.client_pending[u] = t
        self.client_dest[u] = dest
        return real.send_deploy(u, dest[0], dest[1], z, speed, f"{reason}. {note}" if reason else note)

    def can_recall(self, u):
        """No se retira un relay en uso ni un UAV del que dependen otros que no
        tienen otro padre posible."""
        t = self.dt.grid.last_update_time or 0.0
        if u in self.relays:
            info = self.relays[u]
            if self.children.get(u) or t - info['t'] < RELAY_GRACE:
                return False
        if u not in self.uavs:
            return True
        sub = {u} | self.subtree(u)
        for c in self.children.get(u, []):
            if not any(self._edge_ok(p, c) for p in ['tower'] + sorted(self._mission())
                       if p not in sub):
                return False
        return True

    def on_recall(self, u):
        if u in self.relays:
            del self.relays[u]

    # ------------------------------------------ movimientos (algoritmo de Lucas)

    def _valid_at(self, u, pos, planned):
        # Padres posibles sin aumentar los saltos que tiene ahora el UAV: un
        # movimiento no puede alargar su camino hasta la torre
        sub = {u} | self.subtree(u)
        max_hops = self.depth.get(u, 99) if u in self.bfs_depth else 99
        parents = ['tower'] + [k for k in sorted(self._mission())
                               if k not in sub and k in self.bfs_depth
                               and self.bfs_depth[k] + 1 <= max_hops]
        if not any(self.link(p, u, planned, cpos=pos) >= HOP_SINR_TARGET_DB for p in parents):
            return False
        for c in self.children.get(u, []):
            if self.link(u, c, planned, ppos=pos) >= HOP_SINR_TARGET_DB:
                continue
            # Otro padre para el hijo, sin alargar su camino
            c_hops = self.depth.get(c, 99)
            alt = ['tower'] + [k for k in sorted(self._mission())
                               if k not in sub and k in self.bfs_depth
                               and self.bfs_depth[k] + 1 <= c_hops]
            if not any(self.link(p, c, planned) >= HOP_SINR_TARGET_DB for p in alt):
                return False
        return True

    def clip(self, u, target, planned):
        """Destino permitido para el UAV u: el mismo si mantiene el backhaul, el
        punto mas lejano de la recta que lo mantiene, o None (no moverlo)."""
        if self._valid_at(u, target, planned):
            return target
        p0 = self.pos_of(u, planned)
        if not self._valid_at(u, p0, planned):
            # Ya esta sin backhaul: solo se le deja ir hacia un sitio mejor
            def best(pos):
                return max(self.link(p, u, planned, cpos=pos)
                           for p in ['tower'] + [k for k in self._mission() if k != u])
            return target if best(target) >= best(p0) else None
        s_ok, s_bad = 0.0, 1.0
        for k in range(1, 21):
            s = k / 20.0
            if self._valid_at(u, _lerp(p0, target, s, target[2]), planned):
                s_ok = s
            else:
                s_bad = s
                break
        for _ in range(12):
            mid = 0.5 * (s_ok + s_bad)
            if self._valid_at(u, _lerp(p0, target, mid, target[2]), planned):
                s_ok = mid
            else:
                s_bad = mid
        end = _lerp(p0, target, s_ok, target[2])
        if _dist2d(p0, end) < MIN_CLIP_MOVE:
            return None
        return end

    def filter_moves(self, moves):
        """Aplica las reglas a una lista de MOVE (de Lucas o del fleet manager)."""
        if not self.enabled or not self.uavs:
            return moves
        t = self.dt.grid.last_update_time or 0.0
        planned, out = {}, []
        order = sorted(moves, key=lambda m: (self.depth.get(int(m['gnb_index']), 99),
                                             int(m['gnb_index'])))
        for m in order:
            u = int(m['gnb_index'])
            if u in self.relays or u in self.pending:
                self.stats['relay_moves_dropped'] += 1
                self._say(f"relaymove:{u}", f"[IAB-C] t={t:.0f}s UAV {u} es relay de backhaul: "
                          f"no se mueve (lo coloca la cadena)", t=t)
                continue
            if u not in self.uavs or u not in self._flying():
                out.append(m)
                continue
            z = float(m.get('z') or 0.0) or self.uavs[u]['pos'][2]
            target = (float(m['x']), float(m['y']), z)
            end = self.clip(u, target, planned)
            if end is None:
                self.stats['moves_dropped'] += 1
                self._say(f"drop:{u}", f"[IAB-C] t={t:.0f}s UAV {u}: movimiento a ({target[0]:.0f}, "
                          f"{target[1]:.0f}) descartado (perderia el backhaul)", every=10.0, t=t)
                continue
            if end is not target:
                self.stats['moves_clipped'] += 1
                self._log(t, 'CLIP', u, x=target[0], y=target[1], cx=end[0], cy=end[1])
                print(f"[IAB-C] t={t:.0f}s UAV {u}: movimiento a ({target[0]:.0f}, {target[1]:.0f}) "
                      f"limitado a ({end[0]:.0f}, {end[1]:.0f}) para no perder el backhaul")
                m = dict(m, x=round(end[0], 3), y=round(end[1], 3))
            planned[u] = end
            out.append(m)
        return out

    # ------------------------------------------------------------- relays

    def _refresh_pending(self, t):
        for u in list(self.client_pending):
            if self._state(u) == 'MISSION' or t - self.client_pending[u] > PENDING_TIMEOUT:
                del self.client_pending[u]
        for r in list(self.pending):
            if self._state(r) == 'MISSION':
                del self.pending[r]
                if r in self.relays:
                    self.relays[r]['t'] = t
            elif t - self.pending[r] > PENDING_TIMEOUT:
                print(f"[IAB-C] t={t:.0f}s el relay UAV {r} no ha despegado; se descarta")
                del self.pending[r]
                self.relays.pop(r, None)

    def _relay_reliefs(self, t):
        """Un relay que deja la mision cede su papel a su pareja de relevo si
        esta ya esta en mision (relevo por bateria del plugin)."""
        for r in list(self.relays):
            if r in self.pending or self._state(r) == 'MISSION':
                continue
            info = self.relays.pop(r)
            p = self.partner(r)
            if p is not None and self._state(p) == 'MISSION' and p not in self.relays:
                self.relays[p] = dict(info, t=t, idle_since=None)
                self._log(t, 'RELAY_RELIEF', p, old=r)
                print(f"[IAB-C] t={t:.0f}s relevo del relay: UAV {r} -> UAV {p}")
            else:
                self._log(t, 'RELAY_LOST', r, state=self._state(r))
                print(f"[IAB-C] t={t:.0f}s el relay UAV {r} deja la mision ({self._state(r)}) "
                      f"sin relevo")

    def _manage_relays(self, t):
        for r, info in list(self.relays.items()):
            if r in self.pending:
                continue
            if self.children.get(r):
                info['idle_since'] = None
                continue
            if t - info['t'] < RELAY_GRACE:
                continue
            if info['idle_since'] is None:
                info['idle_since'] = t
            if t - info['idle_since'] < RELAY_IDLE_TIME:
                continue
            reason = f"Relay IAB sin UAVs que dependan de el desde hace {t - info['idle_since']:.0f} s"
            if self.dt.plugin.real.send_recall(r, reason):
                del self.relays[r]
                self.stats['relays_recalled'] += 1
                self._log(t, 'RELAY_RECALL', r)
                print(f"[IAB-C] t={t:.0f}s <<< RECALL relay UAV {r}: {reason}")

    def _repair(self, t):
        """UAVs en mision quietos y sin backhaul (p. ej. se ha ido su relay):
        se les despliegan los relays que falten."""
        if self.pending:
            return      # hay relays en camino
        for i in sorted(self._mission()):
            if i in self.relays or i in self.bfs_depth or i in self.moving:
                self.unreach_since.pop(i, None)
                continue
            since = self.unreach_since.setdefault(i, t)
            if t - since < UNREACH_TIME:
                continue
            self.unreach_since.pop(i, None)
            plan = self.plan_for(i, self.uavs[i]['pos'])
            if plan is None or plan['kind'] != 'relays':
                continue
            free = self._free_standby(exclude={i})
            if len(free) < plan['n']:
                self._say(f"repair:{i}", f"[IAB-C] t={t:.0f}s UAV {i} sin backhaul: harian falta "
                          f"{plan['n']} relay(s) y hay {len(free)} UAV(s) libres", t=t)
                continue
            print(f"[IAB-C] t={t:.0f}s UAV {i} lleva {UNREACH_TIME:.0f} s sin backhaul: "
                  f"se despliegan {plan['n']} relay(s) desde {_name(plan['anchor'])}")
            self._deploy_chain(plan['anchor'], self.uavs[i]['pos'], plan['n'], free, i, t)
            return      # uno por ciclo: los siguientes ya cuentan con estos

    # -------------------------------------------------------------- informe

    def summary(self):
        return {
            'tower': TOWER_POS, 'backhaul_freq_ghz': BACKHAUL_FREQ_GHZ,
            'target_db': HOP_SINR_TARGET_DB, 'margin_db': MARGIN_DB,
            'direct_reach_m': self._direct_reach(),
            'parents': {i: _name(p) for i, p in self.parent.items()},
            'hops': dict(self.depth),
            'max_hops_seen': self.max_depth_seen,
            'relays': {i: {'pos': list(r['pos']), 'for': r['for']} for i, r in self.relays.items()},
            'model_bias_db': round(self.bias, 2),
            'model_bias_samples': self.bias_samples,
            'measured_links_db': {f"uav{c}<-{_name(p)}": round(v, 1)
                                  for c, d in self.meas.items() for p, v in d.items()},
            'stats': dict(self.stats),
            'events': self.events[-300:],
        }

    def print_summary(self):
        s = self.summary()
        print("=" * 60)
        print("   IAB CON COBERTURA")
        print("=" * 60)
        print(f"Backhaul a {s['backhaul_freq_ghz']:g} GHz, objetivo {s['target_db']:.0f} dB por salto, "
              f"alcance directo a la torre ~{s['direct_reach_m']:.0f} m")
        print(f"Maximo de saltos visto: {s['max_hops_seen']}")
        for i in sorted(s['parents']):
            hops = s['hops'].get(i)
            print(f"  uav{i}: padre {s['parents'][i]}"
                  + (f", {hops} salto(s)" if hops else " (en la base)")
                  + (" [relay]" if i in s['relays'] else ""))
        st = s['stats']
        print(f"  Cambios de padre: {st['parent_changes']} | movimientos limitados: "
              f"{st['moves_clipped']} | descartados: {st['moves_dropped']}")
        print(f"  Relays desplegados: {st['relays_deployed']} | retirados: {st['relays_recalled']} | "
              f"despliegues con relays: {st['deploys_with_relays']} | destinos limitados: "
              f"{st['deploys_clipped']}")
        print(f"  Calibracion del modelo con las medidas: {s['model_bias_db']:+.1f} dB "
              f"({s['model_bias_samples']} medidas)")
        print("=" * 60 + "\n")


# =============================================================================
#   ENLACE CON EL PLUGIN Y FLEET MANAGER
# =============================================================================

class IabPluginProxy:
    """Envuelve el PluginLink del gemelo para que todas las ordenes (del
    algoritmo de Lucas y del fleet manager) pasen por las reglas de backhaul."""

    def __init__(self, real, topo):
        self.real = real
        self._topo = topo

    def __getattr__(self, name):
        return getattr(self.real, name)

    def send_moves(self, move_list):
        if not self._topo.skip_filter:
            move_list = self._topo.filter_moves(move_list)
        if not move_list:
            return False
        return self.real.send_moves(move_list)

    def send_deploy(self, gnb_index, x, y, z=0.0, speed=0.0, reason=""):
        return self._topo.handle_deploy(int(gnb_index), x, y, z, speed, reason)

    def send_recall(self, gnb_index, reason=""):
        u = int(gnb_index)
        if not self._topo.can_recall(u):
            self._topo.stats['recalls_blocked'] += 1
            self._topo._say(f"norecall:{u}", f"[IAB-C] RECALL del UAV {u} bloqueado: "
                            f"otros UAVs dependen de el para el backhaul")
            return False
        ok = self.real.send_recall(u, reason)
        if ok:
            self._topo.on_recall(u)
        return ok

    def send_parents(self, parents):
        """[{'gnb_index': i, 'parent': 'tower' | 'uav<k>'}, ...]"""
        if not parents:
            return False
        return self.real._publish({"type": "IAB_PARENTS", "parents": parents})


class IabFleetManager(FleetManager):
    """El fleet manager de siempre, mas la topologia de backhaul en cada ciclo.
    Los relays no se usan para atender demandas en otro sitio (no se mueven)."""

    def __init__(self, dt, topo):
        super().__init__(dt)
        self.topo = topo

    def update(self, sim_time=None):
        super().update(sim_time)
        self.topo.update(sim_time)

    def _retarget_transit(self, demand, t):
        fixed = set(self.topo.relays) | set(self.topo.pending)
        saved = getattr(self, '_airborne', {})
        self._airborne = {k: v for k, v in saved.items() if k not in fixed}
        for k in fixed:
            self.transit.pop(k, None)
        try:
            return super()._retarget_transit(demand, t)
        finally:
            self._airborne = saved
