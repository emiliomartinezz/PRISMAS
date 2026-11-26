// IabParentScheduler.h - ver IabParentScheduler.ned

#ifndef __DRONESTFG_IABPARENTSCHEDULER_H_
#define __DRONESTFG_IABPARENTSCHEDULER_H_

#include <string>
#include <omnetpp.h>
#include "inet/common/InitStages.h"

class IabParentScheduler : public omnetpp::cSimpleModule
{
  protected:
    virtual int numInitStages() const override { return inet::NUM_INIT_STAGES; }
    virtual void initialize(int stage) override;
    virtual void handleMessage(omnetpp::cMessage *msg) override;
};

#endif
