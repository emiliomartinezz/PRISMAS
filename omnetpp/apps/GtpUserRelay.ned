//
// GtpUserRelay.ned - GTP-U para redes con relays (IAB) multisalto
//
// Es el GtpUser de Simu5G con dos anadidos, uno por sentido:
//
// SUBIDA - desencapsulado anidado. Cada estacion base del camino mete el
// trafico en su propio tunel hacia el UPF, asi que con N relays llegan
// N+1 tuneles, uno dentro de otro:
//
//   [IP gnbA->upf | UDP | GTP | [IP duU->upf | ... | [IP gnbB->upf | ... | [coche->servidor]]]]
//
// Si al quitar un tunel lo de dentro es OTRO tunel dirigido a este mismo
// nodo, se quita tambien, y asi hasta llegar al paquete original.
//
// BAJADA - encapsulado anidado. Para llegar a un UE servido por un gNB
// que esta detras de un relay, el UPF recorre la cadena hacia arriba
// (gNB -> MT que tiene delante -> gNB que sirve a ese MT -> ...) hasta el
// donante, y mete el paquete en un tunel por cada estacion:
//
//   [->gnbA [->duU [->gnbB [servidor->coche]]]]
//
// Cada estacion quita una capa y entrega lo de dentro por radio a su MT.
// Hace falta porque el Binder solo puede asociar cada direccion a un MT:
// cada estacion de la cadena tiene que ver como destino la direccion del
// siguiente salto, no la del final. Sin relays la cadena tiene una sola
// estacion y el comportamiento es el del GtpUser original.
//
// Las relaciones "gNB detras de MT" las registra el RelayRegistrar.
//
// Se usa dentro de RelayUpf (dronestfg.nodes). Mismos parametros y puertas
// que GtpUser, asi que es un sustituto directo.
//

package dronestfg.apps;

import simu5g.corenetwork.gtp.GtpUser;

simple GtpUserRelay extends GtpUser
{
    parameters:
        @class(GtpUserRelay);
        @display("i=block/tunnel");
}
