// GtpUserRelay.cc
// Ver GtpUserRelay.ned
//
// Basado en simu5g/src/corenetwork/gtp/GtpUser.cc (Simu5G 1.2.3, Universidad
// de Pisa). La logica original se mantiene; lo nuevo es:
//   - subida: isTunnelForMe() y el bucle del principio de handleFromUdp()
//   - bajada: tunnelTowardsBs(), getBsAddress() y getMtInFrontOf()

#include "GtpUserRelay.h"

#include <cstring>
#include <iostream>

#include "corenetwork/trafficFlowFilter/TftControlInfo_m.h"
#include "inet/common/ProtocolTag_m.h"
#include "inet/common/socket/SocketTag_m.h"
#include "inet/linklayer/common/InterfaceTag_m.h"
#include "inet/networklayer/ipv4/Ipv4Header_m.h"
#include "inet/transportlayer/udp/UdpHeader_m.h"

Define_Module(GtpUserRelay);

using namespace omnetpp;
using namespace inet;

void GtpUserRelay::initialize(int stage)
{
    cSimpleModule::initialize(stage);

    // esperar a que esten configuradas todas las direcciones IP
    if (stage != inet::INITSTAGE_APPLICATION_LAYER)
        return;

    localPort_ = par("localPort");
    binder_ = getBinder();

    socket_.setOutputGate(gate("socketOut"));
    socket_.bind(localPort_);

    tunnelPeerPort_ = par("tunnelPeerPort");

    ownerType_ = selectOwnerType(getAncestorPar("nodeType"));

    // direccion del gateway del nucleo (solo para estaciones base)
    if (ownerType_ != PGW && ownerType_ != UPF) {
        bool connectedBS = isBaseStation(ownerType_) && getParentModule()->gate("ppp$o")->isConnected();
        if (connectedBS || ownerType_ == UPF_MEC) {
            std::string gateway = binder_->getNetworkName() + "." + getAncestorPar("gateway").stdstringValue();
            gwAddress_ = L3AddressResolver().resolve(gateway.c_str());
        }
    }

    if (isBaseStation(ownerType_))
        myMacNodeID = getParentModule()->par("macNodeId");
    else
        myMacNodeID = 0;

    ift_ = getModuleFromPar<IInterfaceTable>(par("interfaceTableModule"), this);
    ie_ = detectInterface();

    myAddress_ = L3AddressResolver().addressOf(getParentModule(), L3AddressResolver::ADDR_IPv4).toIpv4();
}

NetworkInterface *GtpUserRelay::detectInterface()
{
    const char *interfaceName = par("ipOutInterface");
    NetworkInterface *ie = nullptr;

    if (strlen(interfaceName) > 0) {
        ie = ift_->findInterfaceByName(interfaceName);
        if (ie == nullptr)
            throw cRuntimeError("Interface \"%s\" does not exist", interfaceName);
    }
    return ie;
}

CoreNodeType GtpUserRelay::selectOwnerType(const char *type)
{
    if (strcmp(type, "ENODEB") == 0)
        return ENB;
    else if (strcmp(type, "GNODEB") == 0)
        return GNB;
    else if (strcmp(type, "PGW") == 0)
        return PGW;
    else if (strcmp(type, "UPF") == 0)
        return UPF;
    else if (strcmp(type, "UPF_MEC") == 0)
        return UPF_MEC;

    throw cRuntimeError("GtpUserRelay::selectOwnerType - tipo de nodo desconocido [%s]", type);
}

void GtpUserRelay::handleMessage(cMessage *msg)
{
    if (strcmp(msg->getArrivalGate()->getFullName(), "trafficFlowFilterGate") == 0)
        handleFromTrafficFlowFilter(check_and_cast<Packet *>(msg));
    else if (strcmp(msg->getArrivalGate()->getFullName(), "socketIn") == 0)
        handleFromUdp(check_and_cast<Packet *>(msg));
    else
        delete msg;
}

//------------------------------------------------------------------------------
//  Entrada desde el TrafficFlowFilter
//------------------------------------------------------------------------------
void GtpUserRelay::handleFromTrafficFlowFilter(Packet *datagram)
{
    auto tftInfo = datagram->removeTag<TftControlInfo>();
    TrafficFlowTemplateId flowId = tftInfo->getTft();

    if (flowId == -2) {
        // el destino ya no existe en la simulacion
        delete datagram;
        return;
    }

    if (flowId == 0) {
        // entrega local
        send(datagram, "pppGate");
        return;
    }

    if (flowId > 0) {
        // hacia la estacion base que sirve al UE (NUEVO: a traves de los relays)
        tunnelTowardsBs(datagram, flowId);
        return;
    }

    // flowId == -1 (al gateway) o -3 (a un MEC host): igual que GtpUser
    const auto& hdr = datagram->peekAtFront<Ipv4Header>();
    const Ipv4Address& destAddr = hdr->getDestAddress();

    auto header = makeShared<GtpUserMsg>();
    header->setTeid(0);
    header->setChunkLength(B(8));
    auto gtpPacket = new Packet(datagram->getName());
    gtpPacket->insertAtFront(header);
    gtpPacket->insertAtBack(datagram->peekData());
    delete datagram;

    L3Address tunnelPeerAddress;
    if (flowId == -1)
        tunnelPeerAddress = gwAddress_;
    else
        tunnelPeerAddress = binder_->getUpfFromMecHost(inet::L3Address(destAddr));

    socket_.sendTo(gtpPacket, tunnelPeerAddress, tunnelPeerPort_);
}

//------------------------------------------------------------------------------
//  NUEVO (bajada): direccion de una estacion base, guardada tras la primera vez
//------------------------------------------------------------------------------
L3Address GtpUserRelay::getBsAddress(MacNodeId bsId)
{
    auto it = bsAddress_.find(bsId);
    if (it != bsAddress_.end())
        return it->second;

    const char *symbolicName = binder_->getModuleNameByMacNodeId(bsId);
    L3Address addr = L3AddressResolver().resolve(symbolicName);
    bsAddress_[bsId] = addr;
    return addr;
}

//------------------------------------------------------------------------------
//  NUEVO (bajada): direccion de la interfaz radio ("cellular") de una estacion.
//  Es el destino de los tuneles interiores: la estacion padre, al quitar su
//  tunel, entrega el siguiente por su radio, y cualquier gNB encamina las
//  direcciones de su red radio por la interfaz cellular. Con la direccion de
//  otra interfaz (el cable al MT, por ejemplo) el padre podria no saber
//  encaminarla.
//------------------------------------------------------------------------------
L3Address GtpUserRelay::getBsCellularAddress(MacNodeId bsId)
{
    auto it = bsCellularAddress_.find(bsId);
    if (it != bsCellularAddress_.end())
        return it->second;

    std::string name = std::string(binder_->getModuleNameByMacNodeId(bsId)) + "%cellular";
    L3Address addr = L3AddressResolver().resolve(name.c_str());
    bsCellularAddress_[bsId] = addr;
    return addr;
}

//------------------------------------------------------------------------------
//  NUEVO (bajada): MT que tiene delante una estacion base sin cable.
//  El RelayRegistrar asocia en el Binder las direcciones del gNB de un nodo
//  IAB a su MT. Para un gNB con cable no hay asociacion y devuelve 0.
//------------------------------------------------------------------------------
MacNodeId GtpUserRelay::getMtInFrontOf(MacNodeId bsId)
{
    L3Address addr = getBsAddress(bsId);
    return binder_->getNrMacNodeId(addr.toIpv4());
}

//------------------------------------------------------------------------------
//  NUEVO (bajada): enviar un datagrama hacia la estacion base bsId.
//
//  1) Se construye la cadena de estaciones desde bsId hasta el donante:
//       [gnbB, duU, gnbA]
//  2) Se mete el datagrama en un tunel por estacion, del interior al
//     exterior. Los tuneles interiores llevan su cabecera IP+UDP hecha
//     aqui; el exterior (hacia el donante) la pone el socket UDP.
//
//  Sin relays la cadena es [bsId] y el resultado es el del GtpUser original.
//------------------------------------------------------------------------------
void GtpUserRelay::tunnelTowardsBs(Packet *datagram, MacNodeId bsId)
{
    // 1) cadena de estaciones
    std::vector<MacNodeId> chain;
    chain.push_back(bsId);
    while (true) {
        MacNodeId mt = getMtInFrontOf(chain.back());
        if (mt == 0)
            break;   // estacion con cable: es el donante

        MacNodeId parent = binder_->getNextHop(mt);
        if (parent == 0) {
            // el MT no esta conectado a ninguna estacion: no hay camino
            EV_WARN << "GtpUserRelay: el MT " << mt << " no tiene estacion padre, se descarta el paquete" << endl;
            numDlDropped_++;
            delete datagram;
            return;
        }
        chain.push_back(parent);

        if ((int)chain.size() > MAX_RELAY_HOPS)
            throw cRuntimeError("GtpUserRelay: cadena de relays de mas de %d saltos (bucle?)", MAX_RELAY_HOPS);
    }

    // 2) tuneles, del interior (chain[0]) al exterior (chain.back())
    Ptr<const Chunk> data = datagram->peekData();
    std::string name = datagram->getName();
    delete datagram;

    for (size_t i = 0; i < chain.size(); i++) {
        // Exterior (donante, con cable): la direccion de siempre de Simu5G.
        // Interiores (estaciones detras de un MT): la de su interfaz radio.
        bool outer = (i == chain.size() - 1);
        L3Address peer = outer ? getBsAddress(chain[i]) : getBsCellularAddress(chain[i]);

        auto gtpPacket = new Packet(name.c_str());
        gtpPacket->insertAtBack(data);
        auto gtpHeader = makeShared<GtpUserMsg>();
        gtpHeader->setTeid(0);
        gtpHeader->setChunkLength(B(8));
        gtpPacket->insertAtFront(gtpHeader);

        if (outer) {
            // tunel exterior: lo envia el socket (pone UDP e IP)
            socket_.sendTo(gtpPacket, peer, tunnelPeerPort_);
            break;
        }

        // tunel interior: cabeceras UDP e IP hechas aqui
        auto udpHeader = makeShared<UdpHeader>();
        udpHeader->setSourcePort(localPort_);
        udpHeader->setDestinationPort(tunnelPeerPort_);
        udpHeader->setTotalLengthField(UDP_HEADER_LENGTH + gtpPacket->getDataLength());
        udpHeader->setCrcMode(CRC_DECLARED_CORRECT);
        udpHeader->setCrc(0xC00D);
        gtpPacket->insertAtFront(udpHeader);

        auto ipHeader = makeShared<Ipv4Header>();
        ipHeader->setSrcAddress(myAddress_);
        ipHeader->setDestAddress(peer.toIpv4());
        ipHeader->setProtocolId(IP_PROT_UDP);
        ipHeader->setTimeToLive(32);
        ipHeader->setHeaderLength(IPv4_MIN_HEADER_LENGTH);
        ipHeader->setChunkLength(IPv4_MIN_HEADER_LENGTH);
        ipHeader->setTotalLengthField(IPv4_MIN_HEADER_LENGTH + gtpPacket->getDataLength());
        ipHeader->setCrcMode(CRC_DECLARED_CORRECT);
        ipHeader->setCrc(0xC00D);
        gtpPacket->insertAtFront(ipHeader);

        data = gtpPacket->peekData();
        delete gtpPacket;
    }

    int inner = (int)chain.size() - 1;
    if (inner > 0) {
        numDlNested_ += inner;
        if (inner > maxDlDepth_)
            maxDlDepth_ = inner;
    }

    // Aviso cuando cambia el camino hacia una estacion (primer paquete o
    // cambio de padre de algun MT de la cadena)
    std::string path;
    for (int j = (int)chain.size() - 1; j >= 0; j--) {
        const char *full = binder_->getModuleNameByMacNodeId(chain[j]);
        const char *dot = strchr(full, '.');
        path += std::string(path.empty() ? "" : " -> ") + (dot ? dot + 1 : full);
    }
    auto it = lastPath_.find(bsId);
    if (it == lastPath_.end() || it->second != path) {
        if (inner > 0 || it != lastPath_.end()) {
            std::cout << "[GtpUserRelay] t=" << simTime() << " camino de bajada: " << path
                      << " (" << chain.size() << " salto(s) de radio hasta la estacion)" << std::endl;
            if (it != lastPath_.end())
                numPathChanges_++;
        }
        lastPath_[bsId] = path;
    }
}

//------------------------------------------------------------------------------
//  NUEVO (subida): un datagrama es "un tunel para mi" si es UDP, va a una
//  direccion de este nodo y al puerto GTP en el que escuchamos.
//------------------------------------------------------------------------------
bool GtpUserRelay::isTunnelForMe(Packet *datagram)
{
    const auto& ip = datagram->peekAtFront<Ipv4Header>();

    if (ip->getProtocolId() != IP_PROT_UDP)
        return false;
    if (ip->getMoreFragments() || ip->getFragmentOffset() != 0)
        return false;   // fragmentos: no se tratan (con estos tamanos no ocurre)
    if (!ift_->isLocalAddress(L3Address(ip->getDestAddress())))
        return false;

    const auto& udp = datagram->peekDataAt<UdpHeader>(ip->getChunkLength());
    return udp->getDestPort() == localPort_;
}

//------------------------------------------------------------------------------
//  Entrada desde UDP (fin de un tunel)
//------------------------------------------------------------------------------
void GtpUserRelay::handleFromUdp(Packet *pkt)
{
    // quitar el tunel exterior (igual que GtpUser)
    auto originalPacket = new Packet(pkt->getName());
    pkt->popAtFront<GtpUserMsg>();
    originalPacket->insertAtBack(pkt->peekData());
    originalPacket->addTagIfAbsent<PacketProtocolTag>()->setProtocol(&Protocol::ipv4);
    pkt->removeTagIfPresent<SocketInd>();
    delete pkt;

    // NUEVO: quitar los tuneles interiores dirigidos a este mismo nodo
    int depth = 0;
    while (isTunnelForMe(originalPacket)) {
        originalPacket->popAtFront<Ipv4Header>();
        originalPacket->popAtFront<UdpHeader>();
        originalPacket->popAtFront<GtpUserMsg>();

        auto inner = new Packet(originalPacket->getName());
        inner->insertAtBack(originalPacket->peekData());
        inner->addTagIfAbsent<PacketProtocolTag>()->setProtocol(&Protocol::ipv4);
        delete originalPacket;
        originalPacket = inner;
        depth++;
    }
    if (depth > 0) {
        numNested_ += depth;
        if (depth > maxDepth_)
            maxDepth_ = depth;
        if (!announced_) {
            std::cout << "[GtpUserRelay] " << getParentModule()->getFullName()
                      << ": primer tunel anidado desencapsulado en t=" << simTime()
                      << " (" << depth << " tunel(es) interior(es))" << std::endl;
            announced_ = true;
        }
    }

    // a partir de aqui, la logica original de GtpUser
    const auto& hdr = originalPacket->peekAtFront<Ipv4Header>();
    const Ipv4Address& destAddr = hdr->getDestAddress();

    if (isBaseStation(ownerType_)) {
        if (ie_ != nullptr)
            originalPacket->addTagIfAbsent<InterfaceReq>()->setInterfaceId(ie_->getInterfaceId());
        send(originalPacket, "pppGate");
    }
    else if (ownerType_ == UPF_MEC) {
        send(originalPacket, "pppGate");
    }
    else if (ownerType_ == PGW || ownerType_ == UPF) {
        MacNodeId destId = binder_->getMacNodeId(destAddr);
        if (destId != 0) {   // el destino final es un UE
            MacNodeId destMaster = binder_->getNextHop(destId);
            std::string gwFullPath = binder_->getNetworkName() + "." + binder_->getModuleByMacNodeId(destMaster)->par("gateway").stdstringValue();
            if (getParentModule()->getFullPath().compare(gwFullPath) == 0) {
                // reencapsular hacia el BS del UE (NUEVO: a traves de los relays)
                tunnelTowardsBs(originalPacket, destMaster);
                return;
            }
        }
        // el destino esta fuera de la red radio
        send(originalPacket, "pppGate");
    }
    else {
        delete originalPacket;
    }
}

void GtpUserRelay::finish()
{
    recordScalar("tunelesAnidadosDesencapsulados", numNested_);
    recordScalar("profundidadMaximaAnidamiento", maxDepth_);
    recordScalar("tunelesAnidadosBajada", numDlNested_);
    recordScalar("profundidadMaximaBajada", maxDlDepth_);
    recordScalar("paquetesBajadaSinCamino", numDlDropped_);
    recordScalar("cambiosDeCaminoBajada", numPathChanges_);
}
