// NRPhyUeIab.h - capa fisica NR del MT de un nodo IAB
//
// Es la NRPhyUe de Simu5G con dos anadidos:
//
// 1. forceParent(): permite ordenar desde fuera al MT que se enganche a una
//    estacion concreta (su "padre" en la topologia IAB). Por dentro usa el
//    mecanismo de handover de Simu5G (NRPhyUe::forceHandover, que es
//    protegido), asi que el cambio de padre es un handover normal: con su
//    latencia, el reenvio por X2 de lo que estuviera en vuelo y la
//    actualizacion del Binder.
//
// 2. Medidas de los padres candidatos, como hace un IAB-MT real con las
//    senales de sincronismo (SSB) de las estaciones que oye. Cada estacion
//    (torre y DUs) emite un broadcast periodico (cellInfo.broadcastMessageInterval);
//    con cada uno, el MT calcula la SINR de bajada que tendria con esa
//    estacion EN SU PORTADORA DE BACKHAUL, con su propio modelo de canal
//    (perdidas, LoS/NLoS sorteado, shadowing y fading incluidos), y guarda
//    una media movil por estacion. El broadcast de Simu5G solo va por la
//    portadora principal de cada estacion (la de acceso), asi que se usa
//    como "instante y origen de la medida" y la SINR se calcula con el canal
//    de backhaul del MT. UESender las envia al gemelo en el MT_Report.
//
// Se activa solo para los MT con, en el .ini:
//     *.<mt>.cellularNic.NRPhyType = "NRPhyUeIab"
// (NRPhyType es el tipo NED del submodulo nrPhy; el tipo esta declarado en
// NRPhyUeIab.ned y no hace falta tocar Simu5G).

#ifndef __DRONESTFG_NRPHYUEIAB_H_
#define __DRONESTFG_NRPHYUEIAB_H_

#include <map>

#include "stack/phy/layer/NRPhyUe.h"
#include "stack/phy/packet/LteAirFrame.h"
#include "common/LteControlInfo.h"

class NRPhyUeIab : public NRPhyUe
{
  public:
    // Medida de un padre candidato
    struct CandidateMeasure {
        double sinrDl = 0.0;             // dB, media movil de la SINR de bajada
        omnetpp::simtime_t time;         // instante de la ultima medida
        long samples = 0;
    };

    // Engancharse a la estacion con este MacNodeId. Si ya es el padre actual
    // o ya hay un cambio en curso hacia ella, no hace nada. Devuelve true si
    // se ha iniciado el cambio.
    bool forceParent(MacNodeId target);

    // Padre actual (0 = sin estacion)
    MacNodeId getParent() const { return masterId_; }

    // Medidas de todas las estaciones oidas (MacNodeId -> medida)
    const std::map<MacNodeId, CandidateMeasure>& getCandidates() const { return candidates_; }

  protected:
    std::map<MacNodeId, CandidateMeasure> candidates_;
    double measureAlpha_ = 0.5;          // peso de cada medida nueva

    virtual void handleAirFrame(omnetpp::cMessage *msg) override;
    void measureCandidate(LteAirFrame *frame, UserControlInfo *lteInfo);
};

#endif
