//
// RelayTest4Network.ned - IAB con cobertura, paso 4 (prueba aislada)
//
//   server ═ router ═ upf ═ gnbA (torre) ))) car1
//                            ))) mtA ═ duA (UAV A)
//                                      ))) mtB ═ duB (UAV B) ))) car2
//
// Comprueba las dos piezas nuevas del modo IAB con cobertura:
//   1) Estaciones con dos portadoras: la 0 (2,6 GHz) para los coches y la 1
//      (3,5 GHz) para los MT. gnbA, duA y duB sirven coches y MT a la vez.
//   2) Cambio de padre forzado (NRPhyUeIab): mtB empieza colgando de duA
//      (car2 a 3 saltos de radio), a t = 10 s pasa a gnbA (2 saltos) y a
//      t = 20 s vuelve a duA. El trafico de car2 debe seguir llegando.
//
// Orden de las estaciones (ids del Binder): gnbA = 1, duA = 2, duB = 3.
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
import dronestfg.apps.IabParentScheduler;

network RelayTest4Network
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
        parentScheduler: IabParentScheduler {
            @display("p=60,340;is=s");
        }

        server: StandardHost {
            @display("p=200,60;i=device/server");
        }
        router: Router {
            @display("p=330,60");
        }
        upf: RelayUpf {
            @display("p=460,60");
        }

        // Estaciones en este orden (ids 1, 2, 3)
        gnbA: gNodeB {          // torre donante, con cable
            @display("p=250,300");
        }
        duA: gNodeB {           // DU del UAV A
            @display("p=640,200;i=device/antennatower,#0080ff,30");
        }
        duB: gNodeB {           // DU del UAV B
            @display("p=1040,200;i=device/antennatower,#0080ff,30");
        }

        mtA: RelayMt {
            @display("p=600,200");
        }
        mtB: RelayMt {
            @display("p=1000,200");
        }
        car1: NRUe {
            @display("p=300,380;i=block/circle");
        }
        car2: NRUe {
            @display("p=1100,380;i=block/circle");
        }

    connections:
        server.pppg++ <--> Eth10G <--> router.pppg++;
        router.pppg++ <--> Eth10G <--> upf.filterGate;
        upf.pppg++ <--> Eth10G <--> gnbA.ppp;

        // Cables internos MT <-> DU de cada UAV
        mtA.ppp <--> Eth10G <--> duA.ppp;
        mtB.ppp <--> Eth10G <--> duB.ppp;

        // X2 entre todas las estaciones (los cambios de padre son handovers)
        gnbA.x2++ <--> Eth10G <--> duA.x2++;
        gnbA.x2++ <--> Eth10G <--> duB.x2++;
        duA.x2++ <--> Eth10G <--> duB.x2++;
}
