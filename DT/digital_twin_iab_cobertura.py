#!/usr/bin/env python3
"""
===============================================================================
  GEMELO DIGITAL - MODO IAB CON COBERTURA
===============================================================================
  Lanza el gemelo de Lucas Vilarino con el algoritmo elegido (centroide,
  centroide ponderado o k-means), sin tocar esos ficheros, y le anade la
  topologia de backhaul de los UAVs (iab_coverage.py):

    - Los UAVs dan cobertura como siempre: el fleet manager decide cuales
      vuelan y el algoritmo de Lucas los recoloca.
    - Cada UAV se conecta por radio a la torre, directamente o a traves de
      otros UAVs, con el menor numero de saltos posible. El gemelo decide el
      padre de cada UAV y lo manda al plugin (IAB_PARENTS).
    - Los movimientos que dejarian a un UAV sin backhaul se limitan.
    - Si un UAV tiene que ir a un sitio al que no llega el backhaul, se
      despliegan antes los relays necesarios.
    - Se aceptan los MT_Report de los MT de los UAVs (SINR de su backhaul).

  Uso:   python DT/digital_twin_iab_cobertura.py [--algo centroide|ponderado|kmeans]
                     [--tower X,Y[,Z]] [--slots N]
         --algo   algoritmo de Lucas (por defecto, centroide)
         --tower  posicion de la torre si no es la de iab_coverage.TOWER_POS
                  (tiene que coincidir con la del .ini)
         --slots  puestos de la flota si no son los de fleet_manager.FLEET_SLOTS
                  ("Number of UAVs" del plugin)
===============================================================================
"""

import importlib
import json
import sys

import fleet_manager
import iab_coverage
from iab_coverage import IabTopology, IabPluginProxy, IabFleetManager

ALGORITHMS = {
    'centroide': 'digital_twin_centroide',
    'ponderado': 'digital_twin_centroide_ponderado',
    'kmeans': 'digital_twin_kmeans',
}


def _parse_args(argv):
    """Saca de argv las opciones de este modo; el resto se queda para el gemelo."""
    opts = {'algo': 'centroide', 'tower': None, 'slots': None}
    rest = [argv[0]]
    i = 1
    while i < len(argv):
        a = argv[i]
        key = a[2:].split('=', 1)[0] if a.startswith('--') else None
        if key in opts:
            if '=' in a:
                opts[key] = a.split('=', 1)[1]
            elif i + 1 < len(argv):
                opts[key] = argv[i + 1]
                i += 1
        else:
            rest.append(a)
        i += 1
    if opts['algo'] not in ALGORITHMS:
        sys.exit(f"Algoritmo desconocido '{opts['algo']}'. Opciones: {', '.join(ALGORITHMS)}")
    if opts['tower']:
        try:
            v = [float(x) for x in opts['tower'].split(',')]
            if len(v) == 2:
                v.append(iab_coverage.TOWER_POS[2])
            if len(v) != 3:
                raise ValueError
            opts['tower'] = tuple(v)
        except ValueError:
            sys.exit("--tower debe ser X,Y o X,Y,Z (coordenadas de OMNeT++)")
    if opts['slots']:
        try:
            opts['slots'] = int(opts['slots'])
        except ValueError:
            sys.exit("--slots debe ser un numero entero")
    return opts, rest


def build_twin_class(base):

    class IabCovDigitalTwin(base.DigitalTwin):

        def __init__(self):
            super().__init__()
            self.topo = IabTopology(self)
            self.plugin = IabPluginProxy(self.plugin, self.topo)
            self.fleet = IabFleetManager(self, self.topo)
            print("[DigitalTwin] Modo IAB con cobertura: backhaul de los UAVs hasta la torre")

        # -------------------------------------------------------- mensajes

        def handleGNB_ReportMessage(self, message):
            ok = super().handleGNB_ReportMessage(message)
            if ok:
                data = json.loads(message)
                node = f"gNB_{data.get('gnb_id')}"
                if node in self.G:
                    # Nombre del modulo (tower, uavDu[i]) y UAV que lo lleva
                    self.G.nodes[node]['node_name'] = str(data.get('node', ''))
                    self.G.nodes[node]['sumo_id'] = str(data.get('sumo_id', ''))
            return ok

        def process_message(self, message):
            try:
                data = json.loads(message)
            except json.JSONDecodeError as e:
                print(f"[Servidor] JSON invalido: {e}")
                return {"status": "error", "message": "Invalid JSON"}
            if data.get("type") == "MT_Report":
                self.topo.on_mt_report(data)
                ts = data.get("timestamp")
                if ts is not None and (self.grid.last_update_time is None
                                       or ts > self.grid.last_update_time):
                    self.grid.last_update_time = ts
                return {"status": "ok"}
            return super().process_message(message)

        # -------------------------------------------- reposicionamiento

        def send_move_batch(self, move_list):
            # Las ordenes de Lucas se limitan aqui (para que el registro de
            # movimientos guarde el destino real) y no otra vez en el proxy
            move_list = self.topo.filter_moves(move_list)
            if not move_list:
                print("[IAB-C] Ningun movimiento de la optimizacion mantiene el backhaul")
                return False
            self.topo.skip_filter = True
            try:
                return super().send_move_batch(move_list)
            finally:
                self.topo.skip_filter = False

        # ---------------------------------------------------------- informe

        def get_summary_report(self):
            report = super().get_summary_report()
            report['iab_cobertura'] = self.topo.summary()
            return report

        def print_summary(self):
            super().print_summary()
            self.topo.print_summary()

    return IabCovDigitalTwin


if __name__ == "__main__":
    opts, sys.argv = _parse_args(sys.argv)
    algo = opts['algo']
    if opts['tower']:
        iab_coverage.TOWER_POS = opts['tower']
        print(f"[DigitalTwin] Torre en {opts['tower']} (--tower)")
    if opts['slots']:
        fleet_manager.FLEET_SLOTS = opts['slots']
        print(f"[DigitalTwin] {opts['slots']} puestos en la flota (--slots)")
    base = importlib.import_module(ALGORITHMS[algo])
    base.OPTIMIZER_NAME = f"{base.OPTIMIZER_NAME} + IAB con cobertura"
    # El main() del gemelo de Lucas crea "DigitalTwin()": se sustituye por esta clase
    base.DigitalTwin = build_twin_class(base)
    print(f"[DigitalTwin] Algoritmo de reposicionamiento: {algo} ({ALGORITHMS[algo]}.py)")
    base.main()
