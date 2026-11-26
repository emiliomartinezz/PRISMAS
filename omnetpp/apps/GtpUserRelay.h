// GtpUserRelay.h
// Ver GtpUserRelay.ned
//
// Copia de GtpUser (Simu5G 1.2.3) con el desencapsulado anidado (subida) y
// el encapsulado anidado (bajada) anadidos. No hereda de GtpUser en C++
// porque sus atributos son privados y sus metodos no son virtuales; asi no
// hay que tocar Simu5G.

#ifndef __DRONESTFG_GTPUSERRELAY_H_
#define __DRONESTFG_GTPUSERRELAY_H_

#include <map>
#include <vector>
#include <omnetpp.h>

#include "common/binder/Binder.h"
#include "corenetwork/gtp/GtpUserMsg_m.h"
#include "inet/common/ModuleAccess.h"
#include "inet/common/packet/Packet.h"
#include "inet/networklayer/common/L3AddressResolver.h"
#include "inet/networklayer/common/NetworkInterface.h"
#include "inet/networklayer/contract/IInterfaceTable.h"
#include "inet/transportlayer/contract/udp/UdpSocket.h"

class GtpUserRelay : public omnetpp::cSimpleModule
{
  protected:
    inet::UdpSocket socket_;
    int localPort_ = 0;
    Binder *binder_ = nullptr;
    unsigned int tunnelPeerPort_ = 0;
    inet::L3Address gwAddress_;          // gateway (solo si estamos en un BS)
    CoreNodeType ownerType_;
    MacNodeId myMacNodeID = 0;
    inet::NetworkInterface *ie_ = nullptr;
    inet::IInterfaceTable *ift_ = nullptr;
    inet::Ipv4Address myAddress_;        // origen de los tuneles interiores

    // Direcciones de cada estacion base (se resuelven una vez y se guardan):
    // la "normal" (la que usa Simu5G, para el tunel exterior y para buscar
    // su MT en el Binder) y la de su interfaz radio (para los tuneles
    // interiores, ver getBsCellularAddress)
    std::map<MacNodeId, inet::L3Address> bsAddress_;
    std::map<MacNodeId, inet::L3Address> bsCellularAddress_;

    // Estadisticas de subida (desencapsulado anidado)
    long numNested_ = 0;     // tuneles interiores quitados (en total)
    int maxDepth_ = 0;       // maximo de tuneles interiores en un mismo paquete
    bool announced_ = false;

    // Estadisticas de bajada (encapsulado anidado)
    long numDlNested_ = 0;   // tuneles interiores puestos (en total)
    int maxDlDepth_ = 0;     // maximo de tuneles interiores en un mismo paquete
    long numDlDropped_ = 0;  // paquetes sin camino (algun MT desconectado)
    long numPathChanges_ = 0; // cambios de camino de bajada (cambios de padre)
    std::map<MacNodeId, std::string> lastPath_;  // estacion destino -> ultimo camino

    static const int MAX_RELAY_HOPS = 16;

    virtual int numInitStages() const override { return inet::NUM_INIT_STAGES; }
    virtual void initialize(int stage) override;
    virtual void handleMessage(omnetpp::cMessage *msg) override;
    virtual void finish() override;

    void handleFromTrafficFlowFilter(inet::Packet *datagram);
    void handleFromUdp(inet::Packet *gtpMsg);

    // Subida: true si el datagrama IP es un tunel GTP dirigido a este nodo
    bool isTunnelForMe(inet::Packet *datagram);

    // Bajada: envia el datagrama hacia el UE servido por la estacion bsId,
    // con un tunel por cada estacion de la cadena de relays
    void tunnelTowardsBs(inet::Packet *datagram, MacNodeId bsId);
    inet::L3Address getBsAddress(MacNodeId bsId);
    inet::L3Address getBsCellularAddress(MacNodeId bsId);
    MacNodeId getMtInFrontOf(MacNodeId bsId);   // 0 si la estacion tiene cable

    CoreNodeType selectOwnerType(const char *type);
    inet::NetworkInterface *detectInterface();
};

#endif
