//
// NRPhyUeIab.ned - capa fisica NR del MT de un nodo IAB
//
// Igual que la NRPhyUe de Simu5G, pero permite cambiar de padre (la
// estacion a la que esta enganchado el MT) durante la simulacion, con
// forceParent(). Ver NRPhyUeIab.h.
//
// Se activa en el .ini con:
//     *.<mt>.cellularNic.NRPhyType = "NRPhyUeIab"
// NRPhyType es el tipo NED del submodulo nrPhy del NIC NR de Simu5G.
//
package dronestfg.apps;

import simu5g.stack.phy.NRPhyUe;

simple NRPhyUeIab extends NRPhyUe
{
    parameters:
        @class("NRPhyUeIab");
}
