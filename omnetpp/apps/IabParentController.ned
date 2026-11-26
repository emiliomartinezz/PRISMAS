//
// IabParentController.ned - aplica en la red el padre de cada UAV que decide
// el gemelo digital (modo IAB con cobertura)
//
// Cada UAV lleva un MT (uavMt[i]) que se engancha por radio a su "padre": la
// torre (donante, con cable al nucleo) u otro UAV. El gemelo decide el padre
// de cada UAV y el plugin lo publica en SUMO como parametro del vehiculo:
//
//     uav<i>  --parametro "iab_parent"-->  "tower" | "uav<k>"
//
// Este modulo lo lee por TraCI cada updateInterval y, si no coincide con la
// estacion a la que esta enganchado el MT, ordena el cambio de padre
// (NRPhyUeIab::forceParent, un handover de Simu5G por X2):
//     "tower"  -> modulo donorModule
//     "uav<k>" -> el DU (duVector[*]) que sigue al UAV uav<k>
//
// Etiquetas (showParentLabels): encima de cada UAV en mision se escribe su
// padre actual, "padre: tower" o "padre: uav1 (2 saltos)", y su icono se
// colorea segun los saltos hasta la torre: verde 1, naranja 2, rojo 3 o mas.
// Es el padre que tiene de verdad el MT en la red, no el pedido por el gemelo
// (durante un cambio de padre puede ir un segundo por detras).
//
// Si el parametro no existe (el gemelo aun no ha decidido o no se usa el modo)
// no hace nada: los MT siguen en el padre del .ini (nrMasterId).
//
// Como UavFollowerMobility, solo habla con SUMO desde sus propios eventos,
// nunca en mitad de un paso de Veins.
//
package dronestfg.apps;

simple IabParentController
{
    parameters:
        string managerModule = default("manager");
        string mtVector = default("uavMt");        // MT de cada UAV (NRPhyUeIab)
        string duVector = default("uavDu");        // DU de cada UAV
        string donorModule = default("tower");     // estacion con cable al nucleo
        string donorName = default("tower");       // valor del parametro para el donante
        string parentParameter = default("iab_parent");
        double startTime @unit(s) = default(1s);
        double updateInterval @unit(s) = default(1s);
        // Etiqueta sobre cada UAV con su padre real (el del Binder) y color del
        // icono segun los saltos hasta la torre: verde 1, naranja 2, rojo 3+
        bool showParentLabels = default(true);
        @display("i=block/switch;is=s");
}
