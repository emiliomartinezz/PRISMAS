#!/usr/bin/env python3
"""
===============================================================================
  GEMELO DIGITAL - MODO IAB (UAVs como relays de backhaul)
===============================================================================
  Lanza el gemelo de siempre (digital_twin_centroide.py, de Lucas Vilarino)
  con dos cambios, sin tocar ese fichero:

    - Los UAVs no dan cobertura: no se ejecuta el reposicionamiento de
      Lucas ni el modo bajo demanda (fleet_manager). En su lugar,
      relay_planner.RelayPlanner coloca la cadena de relays entre el
      donante y la estacion aislada.
    - Se aceptan los MT_Report de los MT (relayMt[i] y mtIso), con la SINR
      medida en cada salto de la cadena.

  Todo lo demas (mapa de cobertura con los UE_Report de los coches, huecos
  de cobertura, informe final y graficas) funciona igual.

  Uso:   python DT/digital_twin_iab.py
===============================================================================
"""

import json

import digital_twin_centroide as base
from relay_planner import RelayPlanner


base.OPTIMIZER_NAME = "IAB: cadena de UAV relay (relay_planner)"
base.ENABLE_TOPOLOGY_OPTIMIZATION = False


class IabDigitalTwin(base.DigitalTwin):

    def __init__(self):
        super().__init__()
        self.fleet.enabled = False          # los UAVs no dan cobertura
        self.relays = RelayPlanner(self)
        print("[DigitalTwin] Modo IAB: los UAVs son relays de backhaul")

    # ------------------------------------------------------------ mensajes

    def handleGNB_ReportMessage(self, message):
        ok = super().handleGNB_ReportMessage(message)
        if ok:
            # Nombre del modulo (gnbDonor, duDonor, gnbIso, relayDu[i]...)
            data = json.loads(message)
            node = f"gNB_{data.get('gnb_id')}"
            if node in self.G:
                self.G.nodes[node]['node_name'] = str(data.get('node', ''))
                # UAV que lleva ahora este equipo (cambia con los relevos)
                self.G.nodes[node]['sumo_id'] = str(data.get('sumo_id', ''))
        return ok

    def process_message(self, message):
        try:
            data = json.loads(message)
        except json.JSONDecodeError as e:
            print(f"[Servidor] JSON invalido: {e}")
            return {"status": "error", "message": "Invalid JSON"}
        if data.get("type") == "MT_Report":
            self.relays.on_mt_report(data)
            ts = data.get("timestamp")
            if ts is not None and (self.grid.last_update_time is None
                                   or ts > self.grid.last_update_time):
                self.grid.last_update_time = ts
            return {"status": "ok"}
        return super().process_message(message)

    # ------------------------------------------------------- bucle principal

    def run_mqtt_loop(self):
        print("=" * 60)
        print(f"[MQTT] Broker: {self.plugin.host}:{self.plugin.port}")
        print(f"[MQTT] Telemetria: {self.plugin.topic_telemetry}")
        print(f"[MQTT] Ordenes:    {self.plugin.topic_moves}")
        print(f"[MQTT] Session: {base.SESSION_TIMESTAMP}")
        print("[MQTT] Modo IAB: colocacion de relays con relay_planner")
        print("=" * 60)

        while self.server_running:
            messages = self.plugin.get_telemetry(timeout=1.0)
            if not messages:
                continue
            for msg in messages:
                self.process_message(msg)
            self.relays.update(self.grid.last_update_time)

    # ---------------------------------------------------------------- informe

    def get_summary_report(self):
        report = super().get_summary_report()
        report['iab'] = self.relays.summary()
        return report

    def print_summary(self):
        super().print_summary()
        s = self.relays.summary()
        print("=" * 60)
        print("   CADENA IAB")
        print("=" * 60)
        print(f"Relays disponibles: {s['relays_available']}  |  "
              f"necesarios segun el modelo: {s['relays_needed']}")
        for i, p in sorted(s['targets'].items()):
            print(f"  relay {i}: objetivo ({p[0]:.0f}, {p[1]:.0f}, {p[2]:.0f})")
        for hop, h in sorted(s['hops_measured'].items()):
            print(f"  salto {hop} ({h['mt']}): ultima SINR medida {h['last_sinr']} dB "
                  f"(padre macNodeId={h['parent_id']})")
        if s['corrections_db']:
            print("  Correcciones del modelo: " + ", ".join(
                f"salto {k}: {v:+.1f} dB" for k, v in sorted(s['corrections_db'].items())))
        print(f"  Eventos: {len(s['events'])}")
        print("=" * 60 + "\n")


# El main() del gemelo de Lucas crea "DigitalTwin()": se sustituye por la clase IAB
base.DigitalTwin = IabDigitalTwin

if __name__ == "__main__":
    base.main()
