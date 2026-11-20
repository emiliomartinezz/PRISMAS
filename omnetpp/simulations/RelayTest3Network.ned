//
// RelayTest3Network.ned - Relay, paso 3: UAV relay en medio (multisalto)
//
//   car ))) gnbB ══ mtB ))) duU ══ mtU ))) gnbA ══ upf ══ router ══ server
//           └─ nodo IAB ─┘  └─ UAV relay ─┘  donante
//
// - gnbA: donante, el unico con cable al nucleo.
// - mtU + duU: el UAV relay. mtU se engancha por radio a gnbA; duU es el
//   DU del UAV y solo da servicio a mtB (no a coches: es backhaul).
// - mtB + gnbB: la estacion base sin cable del paso 2, que ahora llega al
//   donante a traves del UAV. gnbB da servicio al coche.
//
// Tres portadoras (ver relay_test3.ini): acceso, salto UAV-donante y
// salto nodoB-UAV. Asi el MT y el DU del UAV, pegados, no se interfieren.
//
// IMPORTANTE: el orden de declaracion de las estaciones base fija los ids
// del Binder que usa el .ini: gnbA = 1, duU = 2, gnbB = 3.
//
// Red de prueba independiente: no usa SUMO, Veins, el plugin ni el gemelo.
//

package dronestfg.simulations;

import inet.networklayer.configurator.ipv4.Ipv4NetworkConfigurator;
import inet.node.ethernet.Eth10G;
import inet.node.inet.Router;
import inet.node.inet.StandardHost;
import simu5g.common.binder.Binder;
import simu5g.common.carrierAggregation.CarrierAggregation;
import simu5g.nodes.NR.gNodeB;
import simu5g.nodes.NR.NRUe;
import simu5g.world.radio.LteChannelControl;
import dronestfg.nodes.RelayMt;
import dronestfg.nodes.RelayUpf;
import dronestfg.apps.RelayRegistrar;

network RelayTest3Network
{
    parameters:
        @display("bgb=1300,500");

    submodules:
        channelControl: LteChannelControl {
            @display("p=60,40;is=s");
        }
        binder: Binder {
            @display("p=60,100;is=s");
        }
        carrierAggregation: CarrierAggregation {
            @display("p=60,160;is=s");
        }
        configurator: Ipv4NetworkConfigurator {
            @display("p=60,220;is=s");
        }
        relayRegistrar: RelayRegistrar {
            @display("p=60,280;is=s");
        }

        server: StandardHost {
            @display("p=200,80;i=device/server");
        }
        router: Router {
            @display("p=350,80");
        }
        upf: RelayUpf {
            @display("p=500,80");
        }

        // Estaciones base en este orden (ids 1, 2, 3)
        gnbA: gNodeB {          // donante
            @display("p=300,300");
        }
        duU: gNodeB {           // DU del UAV
            @display("p=650,200;i=device/antennatower,#0080ff,30");
        }
        gnbB: gNodeB {          // DU del nodo IAB, sin cable al nucleo
            @display("p=1000,320");
        }

        mtU: RelayMt {          // MT del UAV
            @display("p=610,200");
        }
        mtB: RelayMt {          // MT del nodo IAB
            @display("p=960,320");
        }
        car: NRUe {
            @display("p=1200,320;i=block/circle");
        }

    connections:
        server.pppg++ <--> Eth10G <--> router.pppg++;
        router.pppg++ <--> Eth10G <--> upf.filterGate;
        upf.pppg++ <--> Eth10G <--> gnbA.ppp;

        // Cables internos: MT <-> DU dentro del UAV y dentro del nodo IAB
        mtU.ppp <--> Eth10G <--> duU.ppp;
        mtB.ppp <--> Eth10G <--> gnbB.ppp;
}
