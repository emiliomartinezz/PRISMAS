//
// DronesIabNetwork.ned - Modo IAB: los UAVs son relays de backhaul
//
// Misma base que DronesNetwork (Veins + Simu5G), pero los UAVs no dan
// cobertura: conectan una estacion base sin cable al nucleo con la
// estacion donante.
//
//   server ═ router ═ upf ═╦═ gnbDonor   ))) coches          (acceso, 2,6 GHz)
//                          ╚═ duDonor    ))) relayMt[0]      (backhaul)
//                 relayMt[0] ═ relayDu[0] ))) relayMt[1]      (UAV 0)
//                 relayMt[1] ═ relayDu[1] ))) ...             (UAV 1)
//                         ... relayDu[K-1] ))) mtIso          (UAV K-1)
//                                 mtIso ═ gnbIso ))) coches   (acceso, 2,6 GHz)
//
// - Donante: dos celdas en la misma torre, las dos con cable al UPF:
//   gnbDonor da cobertura a los coches y duDonor es el DU de backhaul que
//   sirve al primer UAV. (Un gNB real tendria las dos celdas; Simu5G no
//   permite fijar cada UE a una portadora concreta del mismo gNB, asi que
//   se separan en dos modulos.)
// - Estacion aislada: gnbIso da cobertura a los coches y no tiene cable al
//   nucleo; su unico cable va a su MT (mtIso), que se engancha al ultimo
//   UAV de la cadena.
// - UAV i: relayMt[i] (MT, se engancha al nodo anterior) + relayDu[i] (DU,
//   sirve al MT del nodo siguiente), unidos por un cable interno. Los dos
//   siguen al UAV "uav<i>" de SUMO (UavFollowerMobility).
//   Ademas, relayDu[i] tiene un cable al router (pppMEHost) que hace de
//   enlace de mando y control (C2) del UAV: solo lo usa su telemetria
//   (ver RelayRegistrar.managementHost); el trafico va por el MT.
// - El donante tiene tambien su cable pppMEHost al router (como los
//   gNodeB de la red principal) para su propia telemetria.
// - X2 directo gnbDonor <-> gnbIso para los handovers de los coches.
//   (Simplificacion: en IAB el X2 tambien iria por el backhaul.)
//
// Orden de las estaciones base: fija los ids del Binder que usa el .ini
// (gnbDonor = 1, duDonor = 2, gnbIso = 3, relayDu[i] = 4 + i). No cambiarlo.
//

package dronestfg.simulations;

import org.car2x.veins.subprojects.veins_inet.VeinsInetManager;
import org.car2x.veins.visualizer.roads.RoadsCanvasVisualizer;
import inet.networklayer.configurator.ipv4.Ipv4NetworkConfigurator;
import inet.node.ethernet.Eth10G;
import inet.node.inet.Router;
import inet.node.inet.StandardHost;
import simu5g.common.binder.Binder;
import simu5g.common.carrierAggregation.CarrierAggregation;
import simu5g.world.radio.LteChannelControl;
import dronestfg.nodes.UAV;
import dronestfg.nodes.MobileGnb;
import dronestfg.nodes.CarUE;
import dronestfg.nodes.RelayMt;
import dronestfg.nodes.RelayUpf;
import dronestfg.apps.RelayRegistrar;


network DronesIabNetwork
{
    parameters:
        double playgroundSizeX @unit(m);
        double playgroundSizeY @unit(m);
        double playgroundSizeZ @unit(m);

        // Numero de UAV relay: debe coincidir con "Number of UAVs" del
        // config.json del plugin (con "Relay Mode": false)
        int numRelays = default(2);

        @display("bgb=1500,1300");

    submodules:
        // ---------------- Veins ----------------
        manager: VeinsInetManager {
            parameters:
                @display("p=50,50");
        }
        roadsVisualizer: RoadsCanvasVisualizer {
            parameters:
                @display("p=100,100");
        }

        // ---------------- Simu5G ----------------
        channelControl: LteChannelControl {
            @display("p=-300,50;is=s");
        }
        binder: Binder {
            @display("p=-300,125;is=s");
        }
        carrierAggregation: CarrierAggregation {
            @display("p=-300,200;is=s");
        }
        configurator: Ipv4NetworkConfigurator {
            @display("p=-300,275;is=s");
        }
        relayRegistrar: RelayRegistrar {
            @display("p=-300,350;is=s");
        }
        upf: RelayUpf {
            @display("p=-300,450");
        }
        router: Router {
            @display("p=-300,550");
        }
        server: StandardHost {
            @display("p=-300,650;i=device/server");
        }

        // ---------------- Estaciones base (en este orden) ----------------
        gnbDonor: MobileGnb {                  // id 1: acceso del donante
            @display("p=700,600");
        }
        duDonor: MobileGnb {                   // id 2: backhaul del donante
            @display("p=700,605;i=device/antennatower,#0080ff,30");
        }
        gnbIso: MobileGnb {                    // id 3: estacion aislada
            @display("p=1250,950;i=device/antennatower,#ff8000,30");
        }
        relayDu[numRelays]: MobileGnb {        // ids 4, 5...: DU de cada UAV
            @display("p=300,200;i=device/antennatower,#0080ff,30");
        }

        // ---------------- MTs ----------------
        relayMt[numRelays]: RelayMt {          // MT de cada UAV
            @display("p=300,250");
        }
        mtIso: RelayMt {                       // MT de la estacion aislada
            @display("p=1250,955");
        }

        // ---------------- Vectores dinamicos (los rellena Veins) ----------------
        uav[0]: UAV {
            @display("p=200,200");
        }
        car[0]: CarUE {
            parameters:
                @display("p=-1000,-1000;is=vs");
        }

    connections allowunconnected:
        server.pppg++ <--> Eth10G <--> router.pppg++;
        router.pppg++ <--> Eth10G <--> upf.filterGate;

        // Donante: las dos celdas con cable al UPF
        upf.pppg++ <--> Eth10G <--> gnbDonor.ppp;
        upf.pppg++ <--> Eth10G <--> duDonor.ppp;

        // Cable de gestion del donante al router, como los gNodeB de la red
        // principal: su propia telemetria va por aqui. (El UPF no reenvia
        // por IP hacia el router: su interfaz de ese lado solo la usan el
        // filtro de trafico y el GTP.)
        router.pppg++ <--> Eth10G <--> gnbDonor.pppMEHost;
        router.pppg++ <--> Eth10G <--> duDonor.pppMEHost;

        // Cables internos MT <-> DU (en cada UAV y en la estacion aislada)
        for i=0..numRelays-1 {
            relayMt[i].ppp <--> Eth10G <--> relayDu[i].ppp;
        }
        mtIso.ppp <--> Eth10G <--> gnbIso.ppp;

        // Enlace C2 de cada UAV (solo telemetria, ver RelayRegistrar)
        for i=0..numRelays-1 {
            router.pppg++ <--> Eth10G <--> relayDu[i].pppMEHost;
        }
                // X2 para los handovers de los coches entre las dos celdas de acceso
        gnbDonor.x2++ <--> Eth10G <--> gnbIso.x2++;
}

