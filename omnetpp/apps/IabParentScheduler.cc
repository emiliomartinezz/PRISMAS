// IabParentScheduler.cc - ver IabParentScheduler.ned

#include "IabParentScheduler.h"

#include <iostream>

#include "NRPhyUeIab.h"
#include "common/binder/Binder.h"

using namespace omnetpp;

Define_Module(IabParentScheduler);

void IabParentScheduler::initialize(int stage)
{
    if (stage != inet::INITSTAGE_LAST)
        return;

    cStringTokenizer tok(par("schedule").stringValue());
    std::vector<std::string> t = tok.asVector();
    if (t.size() % 2 != 0)
        throw cRuntimeError("IabParentScheduler: 'schedule' debe ser pares 'tiempo mt>estacion'");

    for (size_t i = 0; i < t.size(); i += 2) {
        simtime_t when = SimTime::parse(t[i].c_str());
        if (t[i + 1].find('>') == std::string::npos)
            throw cRuntimeError("IabParentScheduler: '%s' debe ser 'mt>estacion'", t[i + 1].c_str());
        auto msg = new cMessage(t[i + 1].c_str());
        scheduleAt(when, msg);
    }
}

void IabParentScheduler::handleMessage(cMessage *msg)
{
    std::string entry = msg->getName();
    delete msg;

    size_t sep = entry.find('>');
    std::string mtName = entry.substr(0, sep);
    std::string bsName = entry.substr(sep + 1);

    cModule *network = getParentModule();
    cModule *mt = network->findModuleByPath(("." + mtName).c_str());
    cModule *bs = network->findModuleByPath(("." + bsName).c_str());
    if (!mt || !bs)
        throw cRuntimeError("IabParentScheduler: no existe '%s' o '%s'", mtName.c_str(), bsName.c_str());

    auto phy = dynamic_cast<NRPhyUeIab*>(mt->getSubmodule("cellularNic")->getSubmodule("nrPhy"));
    if (phy == nullptr)
        throw cRuntimeError("IabParentScheduler: la capa fisica de '%s' no es NRPhyUeIab "
                            "(falta *.%s.cellularNic.NRPhyType = \"NRPhyUeIab\")",
                            mtName.c_str(), mtName.c_str());

    MacNodeId target = (MacNodeId) bs->par("macNodeId").intValue();
    std::cout << "[IabParentScheduler] t=" << simTime() << " " << mtName
              << " -> " << bsName << " (macNodeId " << target << ")" << std::endl;
    phy->forceParent(target);
}
