//
// RelayUpf.ned - UPF que entiende tuneles anidados (relays IAB)
//
// Es el Upf de Simu5G 1.2.3 (simu5g/src/nodes/Upf.ned) con un unico cambio:
// el modulo GTP es GtpUserRelay en lugar de GtpUser. No se puede hacer con
// "extends Upf" porque en el original el tipo de gtp_user esta fijo.
//
// Se usa igual que un Upf: mismo nombre de puertas (pppg[] hacia los gNB,
// filterGate hacia la red externa) y los gNB lo encuentran por su nombre en
// el parametro "gateway" (por defecto "upf").
//

package dronestfg.nodes;

import inet.common.MessageDispatcher;
import inet.linklayer.ppp.PppInterface;
import inet.node.base.NetworkLayerNodeBase;
import inet.transportlayer.udp.Udp;
import simu5g.corenetwork.trafficFlowFilter.TrafficFlowFilter;
import dronestfg.apps.GtpUserRelay;

module RelayUpf extends NetworkLayerNodeBase
{
    parameters:
        @display("i=abstract/switch;bgb=1348,1103");
        string nodeType = default("UPF");   // NO cambiar
        forwarding = default(true);
        multicastForwarding = default(false);

    gates:
        inout filterGate @loose @labels(PppFrame-conn);

    submodules:
        pppIf: PppInterface {
            parameters:
                @display("p=1150,525");
        }
        udp: Udp {
            parameters:
                @display("p=374,201");
        }
        trafficFlowFilter: TrafficFlowFilter {
            parameters:
                @display("p=881,79");
                ownerType = parent.nodeType;
        }
        gtp_user: GtpUserRelay {
            parameters:
                @display("p=525,80");
        }
        tn: MessageDispatcher {
            parameters:
                @display("p=750,296;b=1000,5,,,,1");
        }
        at: MessageDispatcher {
            parameters:
                @display("p=750,146;b=1000,5,,,,1");
        }

    connections:
        gtp_user.socketOut --> at.in++;
        gtp_user.socketIn <-- at.out++;

        pppIf.upperLayerOut --> trafficFlowFilter.internetFilterGateIn;
        pppIf.upperLayerIn <-- gtp_user.pppGate;

        trafficFlowFilter.gtpUserGateOut --> gtp_user.trafficFlowFilterGate;

        at.out++ --> udp.appIn;
        at.in++ <-- udp.appOut;

        udp.ipOut --> tn.in++;
        udp.ipIn <-- tn.out++;

        tn.out++ --> ipv4.transportIn if hasIpv4;
        tn.in++ <-- ipv4.transportOut if hasIpv4;

        tn.out++ --> ipv6.transportIn if hasIpv6;
        tn.in++ <-- ipv6.transportOut if hasIpv6;

        tn.out++ --> generic.transportIn if hasGn;
        tn.in++ <-- generic.transportOut if hasGn;

        tn.out++ --> nl.in++;
        tn.in++ <-- nl.out++;

        pppIf.phys <--> filterGate;
}
