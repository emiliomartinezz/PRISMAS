//
// DronesIabCovNetwork.ned - Modo IAB con cobertura
//
// Los UAVs dan cobertura a los coches como en la red principal, pero no
// tienen cable al nucleo: son nodos IAB (MT + DU) que se conectan por radio a
// la torre, que es la unica estacion con cable (donante), directamente o a
// traves de otros UAVs.
//
//   server ═ router ═ upf ═ tower (donante) ))) coches         (acceso)
//                                           ))) uavMt[i]       (backhaul)
//                  uavMt[i] ═ uavDu[i] ))) coches              (acceso)
//                                      ))) uavMt[k]            (backhaul)
//
// - tower: estacion fija con cable al UPF. Da cobertura a los coches y sirve
//   de padre a los MT de los UAVs.
// - UAV i: uavMt[i] (MT, se engancha a su padre: la torre u otro UAV) +
//   uavDu[i] (DU, da cobertura a los coches y sirve a los MT de los UAVs que
//   cuelgan de el), unidos por un cable interno. Los dos siguen al UAV
//   "uav<i>" de SUMO (UavFollowerMobility).
// - Todas las estaciones (torre y DUs) tienen dos portadoras: la 0 para los
//   coches y la 1 para el backhaul de los MT (ver [Config IABCobertura]).
// - El padre de cada MT lo decide el gemelo digital; parentController lo
//   aplica (handover forzado de NRPhyUeIab).
// - X2 en malla completa entre todas las estaciones: los cambios de padre de
//   los MT y los handovers de los coches los necesitan.
// - Cada DU tiene ademas un cable al router (pppMEHost): enlace de mando y
//   control (C2) del UAV, solo para su telemetria (RelayRegistrar).
//
// Orden de las estaciones base: fija los ids del Binder que usa el .ini
// (tower = 1, uavDu[i] = 2 + i). No cambiarlo.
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
import dronestfg.nodes.MobileUE;
import dronestfg.nodes.RelayMt;
import dronestfg.nodes.RelayUpf;
import dronestfg.apps.RelayRegistrar;
import dronestfg.apps.IabParentController;


network DronesIabCovNetwork
{
    parameters:
        double playgroundSizeX @unit(m);
        double playgroundSizeY @unit(m);
        double playgroundSizeZ @unit(m);

        // Numero total de UAVs del plugin (con "Relay Mode", el doble de
        // "Number of UAVs"). Cada uno lleva un MT y un DU.
        int numUavs = default(4);

        // UE fijo de prueba (solo en [Config IABCoberturaLejos]): un movil
        // quieto en un sitio lejano de la torre para forzar cadenas de relays
        bool hasTestUe = default(false);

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
        parentController: IabParentController {
            @display("p=-300,400;is=s");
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
        tower: MobileGnb {                     // id 1: donante, con cable
            @display("p=700,600");
        }
        uavDu[numUavs]: MobileGnb {            // ids 2, 3...: DU de cada UAV
            @display("p=300,200");
        }

        // ---------------- MTs ----------------
        uavMt[numUavs]: RelayMt {              // MT de cada UAV
            @display("p=300,250");
        }

        // ---------------- Vectores dinamicos (los rellena Veins) ----------------
        uav[0]: UAV {
            @display("p=200,200");
        }
        car[0]: CarUE {
            parameters:
                @display("p=-1000,-1000;is=vs");
        }

        // ---------------- UE fijo de prueba ----------------
        testUe: MobileUE if hasTestUe {
            @display("p=1350,1150;i=device/cellphone,red");
        }

    connections allowunconnected:
        server.pppg++ <--> Eth10G <--> router.pppg++;
        router.pppg++ <--> Eth10G <--> upf.filterGate;

        // Donante: cable al UPF (trafico) y al router (su telemetria)
        upf.pppg++ <--> Eth10G <--> tower.ppp;
        router.pppg++ <--> Eth10G <--> tower.pppMEHost;

        // Cable interno MT <-> DU de cada UAV
        for i=0..numUavs-1 {
            uavMt[i].ppp <--> Eth10G <--> uavDu[i].ppp;
        }

        // Enlace C2 de cada UAV (solo telemetria, ver RelayRegistrar)
        for i=0..numUavs-1 {
            router.pppg++ <--> Eth10G <--> uavDu[i].pppMEHost;
        }

        // X2 en malla completa. Primero la torre con cada DU y despues los DUs
        // entre si; el .ini calcula las interfaces con este orden:
        //   tower:    x2ppp<i>         -> uavDu[i]
        //   uavDu[i]: x2ppp0           -> tower
        //             x2ppp<1..N-1>    -> los demas DUs, por indice creciente
        // (Simplificacion: en IAB el X2 iria por el backhaul radio.)
        for i=0..numUavs-1 {
            tower.x2++ <--> Eth10G <--> uavDu[i].x2++;
        }
        for i=0..numUavs-1, for j=i+1..numUavs-1 {
            uavDu[i].x2++ <--> Eth10G <--> uavDu[j].x2++;
        }
}
