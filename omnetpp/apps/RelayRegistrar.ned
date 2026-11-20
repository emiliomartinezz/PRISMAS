//
// RelayRegistrar.ned - registra en el Binder los equipos que hay detras de
// cada MT (relays IAB) y, opcionalmente, les pone sus rutas.
//
// mappings: "equipo>mt" separados por espacios. Las direcciones IP del equipo
// quedan asociadas en el Binder al MT, para que la estacion que sirve a ese
// MT le entregue lo que vaya a esas direcciones. Con vectores se puede
// emparejar por indice: "relayDu[*]>relayMt[*]" equivale a
// "relayDu[0]>relayMt[0] relayDu[1]>relayMt[1] ...".
//
// addRoutes: pone las rutas de cada pareja (DU detras de un MT):
//   - DU: ruta por defecto por su cable al MT (todo lo que no sea de su red
//     radio sale por el MT, incluido el tunel GTP hacia el UPF).
//   - MT: ruta a cada direccion del DU por el cable, y ruta por defecto por
//     la radio.
//   Hace falta cuando el configurador no calcula las rutas de estos nodos
//   (en la red IAB se excluyen con <autoroute sourceHosts=...>): para el
//   configurador todas las interfaces radio son una sola red y mandaria el
//   trafico del DU por su propia radio.
//
// managementHost: si no esta vacio y el DU tiene conectado su cable
//   pppMEHost, se anade en el DU una ruta a ese host por ese cable. Es el
//   enlace de mando y control (C2) de un UAV: su telemetria llega al gemelo
//   aunque la cadena de relays no exista todavia. Solo para el host indicado;
//   el trafico de usuario sigue yendo por el MT.
//
package dronestfg.apps;

simple RelayRegistrar
{
    parameters:
        string mappings = default("");
        bool addRoutes = default(false);
        string managementHost = default("");
        @display("i=block/table;is=s");
}
