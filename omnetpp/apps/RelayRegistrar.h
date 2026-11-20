// RelayRegistrar.h
// Ver RelayRegistrar.ned

#ifndef __DRONESTFG_RELAYREGISTRAR_H
#define __DRONESTFG_RELAYREGISTRAR_H

#include <string>
#include <utility>
#include <vector>
#include <omnetpp.h>
#include "inet/common/InitStages.h"
#include "inet/networklayer/contract/ipv4/Ipv4Address.h"

namespace inet { class NetworkInterface; class IInterfaceTable; }

class RelayRegistrar : public omnetpp::cSimpleModule
{
  protected:
    virtual int numInitStages() const override { return inet::NUM_INIT_STAGES; }
    virtual void initialize(int stage) override;
    virtual void handleMessage(omnetpp::cMessage *msg) override;

    // "a>b", "a[*]>b[*]" -> lista de parejas (equipo, mt)
    std::vector<std::pair<std::string, std::string>> expand(const std::string& entry);

    void registerPair(const std::string& behindName, const std::string& mtName);
    void addPairRoutes(omnetpp::cModule *du, omnetpp::cModule *mt,
                       const std::string& duName, const std::string& mtName);

    // Interfaz cuyo modulo se llama asi (pppIf, cellularNic, pppMEHostIf)
    static inet::NetworkInterface *findInterfaceByModule(inet::IInterfaceTable *ift, const char *moduleName);
    static std::vector<inet::Ipv4Address> addressesOf(inet::IInterfaceTable *ift);
    static void addRoute(omnetpp::cModule *host, inet::Ipv4Address dest, inet::Ipv4Address mask,
                         inet::NetworkInterface *ie);

    omnetpp::cModule *network = nullptr;
};

#endif // __DRONESTFG_RELAYREGISTRAR_H
