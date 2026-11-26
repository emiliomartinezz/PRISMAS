// NRPhyUeIab.cc - ver NRPhyUeIab.h

#include "NRPhyUeIab.h"

#include <iostream>

#include "common/binder/Binder.h"
#include "stack/phy/ChannelModel/LteChannelModel.h"

Define_Module(NRPhyUeIab);

bool NRPhyUeIab::forceParent(MacNodeId target)
{
    Enter_Method("forceParent");

    // Ya es su padre, o ya hay un cambio en curso hacia ella (candidateMasterId_
    // es el destino del handover pendiente; al terminar coincide con masterId_)
    if (target == masterId_ || target == candidateMasterId_)
        return false;

    std::cout << "[NRPhyUeIab] t=" << omnetpp::simTime() << " "
              << getParentModule()->getParentModule()->getFullName()
              << ": cambio de padre " << masterId_ << " -> " << target << std::endl;

    forceHandover(target, 0.0);
    return true;
}

void NRPhyUeIab::handleAirFrame(omnetpp::cMessage *msg)
{
    // Los broadcasts de las estaciones se miden antes de que NRPhyUe los
    // descarte (llegan por la portadora de acceso, que el MT no usa)
    auto *lteInfo = dynamic_cast<UserControlInfo *>(msg->getControlInfo());
    if (lteInfo != nullptr && lteInfo->getFrameType() == HANDOVERPKT
            && primaryChannelModel_ != nullptr) {
        MacNodeId src = lteInfo->getSourceId();
        if (binder_->getOmnetId(src) != 0 && getNodeTypeById(src) == ENODEB)
            measureCandidate(omnetpp::check_and_cast<LteAirFrame *>(msg), lteInfo);
    }
    NRPhyUe::handleAirFrame(msg);
}

void NRPhyUeIab::measureCandidate(LteAirFrame *frame, UserControlInfo *lteInfo)
{
    // Mismo calculo que hace Simu5G con los broadcasts de las estaciones
    // vecinas (LtePhyUe::handoverHandler), pero con el canal de backhaul del MT
    MacNodeId oldDest = lteInfo->getDestId();
    lteInfo->setDestId(nodeId_);
    std::vector<double> sinr = primaryChannelModel_->getSINR(frame, lteInfo);
    lteInfo->setDestId(oldDest);
    if (sinr.empty())
        return;

    double mean = 0.0;
    for (double s : sinr)
        mean += s;
    mean /= sinr.size();

    CandidateMeasure& m = candidates_[lteInfo->getSourceId()];
    m.sinrDl = (m.samples == 0) ? mean : (1.0 - measureAlpha_) * m.sinrDl + measureAlpha_ * mean;
    m.time = omnetpp::simTime();
    m.samples++;
}
