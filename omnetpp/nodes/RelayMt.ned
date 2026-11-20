//
// RelayMt.ned - MT (Mobile Termination) de un nodo IAB
//
// Es el "modem" de backhaul de una estacion: un terminal 5G NR (NRUe) que se
// engancha por radio a su nodo padre y que ademas tiene una interfaz cableada
// (ppp) hacia el equipo que lleva detras (el gNB/DU del nodo IAB, o en la
// prueba del paso 1 un host normal).
//
// Diferencias con un NRUe normal:
//   - interfaz ppp extra, conectada a la capa de red;
//   - reenvio IP activado: lo que llega por radio para el equipo de detras
//     sale por el cable, y lo que llega por el cable sale por la radio.
//
// En el .ini hay que fijarlo a su nodo padre (nrMasterId / nrMacCellId) y
// desactivar la asociacion dinamica y el handover.
//

package dronestfg.nodes;

import inet.linklayer.ppp.PppInterface;
import simu5g.nodes.NR.NRUe;

module RelayMt extends NRUe
{
    parameters:
        @display("i=device/receiverdish");
        *.forwarding = true;     // el MT encamina (routingTable.forwarding)

    gates:
        inout ppp @labels(PppFrame-conn);   // cable hacia el equipo de detras

    submodules:
        pppIf: PppInterface {
            @display("p=674,589");
        }

    connections:
        pppIf.phys <--> ppp;
        pppIf.upperLayerOut --> nl.in++;
        pppIf.upperLayerIn <-- nl.out++;
}
