// IabParentController.h - ver IabParentController.ned

#ifndef __DRONESTFG_IABPARENTCONTROLLER_H_
#define __DRONESTFG_IABPARENTCONTROLLER_H_

#include <map>
#include <set>
#include <string>
#include <omnetpp.h>
#include "inet/common/InitStages.h"
#include "common/LteCommon.h"

namespace veins { class TraCIScenarioManager; }

class IabParentController : public omnetpp::cSimpleModule
{
  protected:
    veins::TraCIScenarioManager *manager = nullptr;
    std::string mtVector, duVector, donorModule, donorName, parentParameter;
    omnetpp::simtime_t updateInterval;
    omnetpp::cMessage *timer = nullptr;

    std::map<int, std::string> lastRequest;   // MT -> ultimo valor leido
    std::set<std::string> warned;             // avisos ya mostrados
    long numChanges = 0;
    bool showLabels = true;
    std::map<int, std::string> lastLabel;     // DU -> ultima etiqueta puesta

  protected:
    virtual int numInitStages() const override { return inet::NUM_INIT_STAGES; }
    virtual void initialize(int stage) override;
    virtual void handleMessage(omnetpp::cMessage *msg) override;
    virtual void finish() override;

    void poll();
    omnetpp::cModule *findParentStation(const std::string& value);
    omnetpp::cModule *stationById(MacNodeId id);
    bool wouldCreateLoop(int mtIndex, omnetpp::cModule *station);
    void updateLabels();
    void warnOnce(const std::string& key, const std::string& text);

  public:
    virtual ~IabParentController();
};

#endif
