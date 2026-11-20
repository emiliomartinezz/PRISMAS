// RelayRegistrar.cc
// Ver RelayRegistrar.ned

#include "RelayRegistrar.h"

#include <iostream>

#include "common/LteCommon.h"
#include "common/binder/Binder.h"
#include "inet/networklayer/common/L3AddressResolver.h"
#include "inet/networklayer/common/NetworkInterface.h"
#include "inet/networklayer/contract/IInterfaceTable.h"
#include "inet/networklayer/ipv4/IIpv4RoutingTable.h"
#include "inet/networklayer/ipv4/Ipv4InterfaceData.h"
#include "inet/networklayer/ipv4/Ipv4Route.h"

using namespace omnetpp;

Define_Module(RelayRegistrar);

void RelayRegistrar::initialize(int stage)
{
    // En la ultima etapa ya estan: los MacNodeId (los asigna el Binder al
    // registrar los nodos) y las direcciones IP y rutas del configurador
    if (stage != inet::INITSTAGE_LAST)
        return;

    network = getParentModule();

    cStringTokenizer tokenizer(par("mappings").stringValue());
    while (tokenizer.hasMoreTokens()) {
        for (auto& p : expand(tokenizer.nextToken()))
            registerPair(p.first, p.second);
    }
}

//------------------------------------------------------------------------------
//  "a>b" -> [(a, b)];  "a[*]>b[*]" -> [(a[0], b[0]), (a[1], b[1]), ...]
//------------------------------------------------------------------------------
std::vector<std::pair<std::string, std::string>> RelayRegistrar::expand(const std::string& entry)
{
    size_t sep = entry.find('>');
    if (sep == std::string::npos || sep == 0 || sep == entry.size() - 1)
        throw cRuntimeError("RelayRegistrar: entrada '%s' mal formada, se espera 'equipo>mt'",
                            entry.c_str());

    std::string a = entry.substr(0, sep);
    std::string b = entry.substr(sep + 1);
    const std::string star = "[*]";
    bool va = a.size() > star.size() && a.compare(a.size() - star.size(), star.size(), star) == 0;
    bool vb = b.size() > star.size() && b.compare(b.size() - star.size(), star.size(), star) == 0;

    std::vector<std::pair<std::string, std::string>> out;
    if (!va && !vb) {
        out.emplace_back(a, b);
        return out;
    }
    if (va != vb)
        throw cRuntimeError("RelayRegistrar: en '%s' los dos lados deben ser vectores [*] o ninguno",
                            entry.c_str());

    std::string baseA = a.substr(0, a.size() - star.size());
    std::string baseB = b.substr(0, b.size() - star.size());
    int n = network->getSubmoduleVectorSize(baseA.c_str());
    int m = network->getSubmoduleVectorSize(baseB.c_str());
    if (n != m)
        throw cRuntimeError("RelayRegistrar: '%s' tiene %d elementos y '%s' %d",
                            baseA.c_str(), n, baseB.c_str(), m);
    for (int i = 0; i < n; i++)
        out.emplace_back(baseA + "[" + std::to_string(i) + "]", baseB + "[" + std::to_string(i) + "]");
    return out;
}

//------------------------------------------------------------------------------
//  Una pareja: asociar en el Binder las direcciones del equipo al MT y, si se
//  pide, poner las rutas
//------------------------------------------------------------------------------
void RelayRegistrar::registerPair(const std::string& behindName, const std::string& mtName)
{
    Binder *binder = getBinder();

    cModule *behind = network->findModuleByPath(("." + behindName).c_str());
    cModule *mt = network->findModuleByPath(("." + mtName).c_str());
    if (behind == nullptr)
        throw cRuntimeError("RelayRegistrar: no existe el modulo '%s'", behindName.c_str());
    if (mt == nullptr)
        throw cRuntimeError("RelayRegistrar: no existe el modulo '%s'", mtName.c_str());
    if (!mt->hasPar("nrMacNodeId"))
        throw cRuntimeError("RelayRegistrar: '%s' no es un UE NR (no tiene nrMacNodeId)",
                            mtName.c_str());

    MacNodeId mtId = (MacNodeId) mt->par("nrMacNodeId").intValue();
    if (mtId == 0)
        throw cRuntimeError("RelayRegistrar: '%s' no esta registrado como UE NR "
                            "(revisa su nrMasterId en el .ini)", mtName.c_str());

    inet::IInterfaceTable *ift = inet::L3AddressResolver().findInterfaceTableOf(behind);
    if (ift == nullptr)
        throw cRuntimeError("RelayRegistrar: '%s' no tiene tabla de interfaces",
                            behindName.c_str());

    std::vector<inet::Ipv4Address> addrs = addressesOf(ift);
    if (addrs.empty())
        throw cRuntimeError("RelayRegistrar: '%s' no tiene ninguna direccion IPv4 asignada",
                            behindName.c_str());

    for (auto& addr : addrs) {
        binder->setMacNodeId(addr, mtId);
        std::cout << "[RelayRegistrar] " << behindName << " " << addr
                  << " -> detras de " << mtName << " (nrMacNodeId=" << mtId << ")"
                  << std::endl;
    }

    if (par("addRoutes").boolValue())
        addPairRoutes(behind, mt, behindName, mtName);
}

//------------------------------------------------------------------------------
//  Rutas de una pareja DU (detras) + MT
//------------------------------------------------------------------------------
void RelayRegistrar::addPairRoutes(cModule *du, cModule *mt,
                                   const std::string& duName, const std::string& mtName)
{
    inet::L3AddressResolver resolver;
    inet::IInterfaceTable *duIft = resolver.findInterfaceTableOf(du);
    inet::IInterfaceTable *mtIft = resolver.findInterfaceTableOf(mt);

    inet::NetworkInterface *duToMt = findInterfaceByModule(duIft, "pppIf");
    inet::NetworkInterface *mtToDu = findInterfaceByModule(mtIft, "pppIf");
    inet::NetworkInterface *mtRadio = findInterfaceByModule(mtIft, "cellularNic");
    if (!duToMt || !mtToDu || !mtRadio)
        throw cRuntimeError("RelayRegistrar: no encuentro las interfaces pppIf/cellularNic "
                            "de la pareja %s / %s", duName.c_str(), mtName.c_str());

    const inet::Ipv4Address any = inet::Ipv4Address::UNSPECIFIED_ADDRESS;
    const inet::Ipv4Address host = inet::Ipv4Address::ALLONES_ADDRESS;

    // DU: todo por el MT
    addRoute(du, any, any, duToMt);

    // DU: enlace C2 hacia el host de gestion (telemetria del UAV)
    std::string mgmt = par("managementHost").stdstringValue();
    if (!mgmt.empty()) {
        // Solo si el cable C2 esta conectado de verdad (la estacion aislada
        // no lo tiene, aunque el configurador de direccion a su interfaz)
        inet::NetworkInterface *c2 = findInterfaceByModule(duIft, "pppMEHostIf");
        bool c2Up = c2 && du->hasGate("pppMEHost$o") && du->gate("pppMEHost$o")->isConnectedOutside()
                    && c2->findProtocolData<inet::Ipv4InterfaceData>() != nullptr
                    && !c2->getProtocolData<inet::Ipv4InterfaceData>()->getIPAddress().isUnspecified();
        if (c2Up) {
            cModule *mgmtHost = network->findModuleByPath(("." + mgmt).c_str());
            if (mgmtHost == nullptr)
                throw cRuntimeError("RelayRegistrar: no existe managementHost '%s'", mgmt.c_str());
            for (auto& a : addressesOf(resolver.findInterfaceTableOf(mgmtHost)))
                addRoute(du, a, host, c2);
            std::cout << "[RelayRegistrar] " << duName << ": telemetria hacia " << mgmt
                      << " por su enlace C2 (pppMEHost)" << std::endl;
        }
    }

    // MT: el DU por el cable, todo lo demas por la radio
    for (auto& a : addressesOf(duIft))
        addRoute(mt, a, host, mtToDu);
    addRoute(mt, any, any, mtRadio);

    std::cout << "[RelayRegistrar] Rutas: " << duName << " -> todo por " << mtName
              << "; " << mtName << " -> " << duName << " por cable, resto por radio" << std::endl;
}

//------------------------------------------------------------------------------
//  Utilidades
//------------------------------------------------------------------------------
inet::NetworkInterface *RelayRegistrar::findInterfaceByModule(inet::IInterfaceTable *ift, const char *moduleName)
{
    for (int i = 0; i < ift->getNumInterfaces(); i++) {
        inet::NetworkInterface *ie = ift->getInterface(i);
        if (strcmp(ie->getFullName(), moduleName) == 0)
            return ie;
    }
    return nullptr;
}

std::vector<inet::Ipv4Address> RelayRegistrar::addressesOf(inet::IInterfaceTable *ift)
{
    std::vector<inet::Ipv4Address> out;
    if (ift == nullptr)
        return out;
    for (int i = 0; i < ift->getNumInterfaces(); i++) {
        inet::NetworkInterface *ie = ift->getInterface(i);
        if (ie->isLoopback())
            continue;
        auto ipData = ie->findProtocolData<inet::Ipv4InterfaceData>();
        if (ipData == nullptr || ipData->getIPAddress().isUnspecified())
            continue;
        out.push_back(ipData->getIPAddress());
    }
    return out;
}

void RelayRegistrar::addRoute(cModule *host, inet::Ipv4Address dest, inet::Ipv4Address mask,
                              inet::NetworkInterface *ie)
{
    inet::IIpv4RoutingTable *rt = inet::L3AddressResolver().findIpv4RoutingTableOf(host);
    if (rt == nullptr)
        throw cRuntimeError("RelayRegistrar: '%s' no tiene tabla de rutas IPv4", host->getFullPath().c_str());
    auto route = new inet::Ipv4Route();
    route->setDestination(dest);
    route->setNetmask(mask);
    route->setGateway(inet::Ipv4Address::UNSPECIFIED_ADDRESS);
    route->setInterface(ie);
    route->setSourceType(inet::IRoute::MANUAL);
    rt->addRoute(route);
}

void RelayRegistrar::handleMessage(cMessage *msg)
{
    throw cRuntimeError("RelayRegistrar no recibe mensajes");
}
