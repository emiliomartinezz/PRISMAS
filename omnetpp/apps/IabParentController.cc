// IabParentController.cc - ver IabParentController.ned

#include "IabParentController.h"

#include <iostream>

#include "NRPhyUeIab.h"
#include "UavFollowerMobility.h"
#include "common/binder/Binder.h"
#include "veins/modules/mobility/traci/TraCIScenarioManager.h"
#include "veins/modules/mobility/traci/TraCICommandInterface.h"

using namespace omnetpp;

Define_Module(IabParentController);

IabParentController::~IabParentController()
{
    cancelAndDelete(timer);
}

void IabParentController::initialize(int stage)
{
    if (stage == inet::INITSTAGE_LOCAL) {
        mtVector = par("mtVector").stdstringValue();
        duVector = par("duVector").stdstringValue();
        donorModule = par("donorModule").stdstringValue();
        donorName = par("donorName").stdstringValue();
        parentParameter = par("parentParameter").stdstringValue();
        updateInterval = par("updateInterval").doubleValue();
        showLabels = par("showParentLabels").boolValue();

        const char *mgrName = par("managerModule");
        manager = dynamic_cast<veins::TraCIScenarioManager *>(
            getSimulation()->getSystemModule()->getSubmodule(mgrName));
        if (manager == nullptr)
            throw cRuntimeError("IabParentController: no hay un TraCIScenarioManager llamado '%s'",
                                mgrName);

        timer = new cMessage("iabParentPoll");
        scheduleAt(simTime() + par("startTime").doubleValue(), timer);
        WATCH(numChanges);
    }
    else if (stage == inet::INITSTAGE_LAST) {
        cModule *network = getSimulation()->getSystemModule();
        if (!network->hasSubmoduleVector(mtVector.c_str()) || !network->hasSubmoduleVector(duVector.c_str()))
            throw cRuntimeError("IabParentController: la red no tiene los vectores '%s' y '%s'",
                                mtVector.c_str(), duVector.c_str());
        if (network->getSubmodule(donorModule.c_str()) == nullptr)
            throw cRuntimeError("IabParentController: no existe el donante '%s'", donorModule.c_str());
        std::cout << "[IabParentController] Padres de " << mtVector << "[*] segun el parametro SUMO '"
                  << parentParameter << "' (\"" << donorName << "\" = " << donorModule
                  << ", \"uav<k>\" = el " << duVector << " que sigue a uav<k>)" << std::endl;
    }
}

void IabParentController::handleMessage(cMessage *msg)
{
    // Evento propio: aqui si se puede hablar con SUMO (ver UavFollowerMobility.h)
    poll();
    if (showLabels)
        updateLabels();
    scheduleAt(simTime() + updateInterval, msg);
}

void IabParentController::warnOnce(const std::string& key, const std::string& text)
{
    if (warned.insert(key).second)
        std::cout << "[IabParentController] AVISO: " << text << std::endl;
}

// Estacion que corresponde a un valor del parametro: el donante o el DU que
// sigue al UAV indicado. nullptr si no existe.
cModule *IabParentController::findParentStation(const std::string& value)
{
    cModule *network = getSimulation()->getSystemModule();
    if (value == donorName)
        return network->getSubmodule(donorModule.c_str());

    int n = network->getSubmoduleVectorSize(duVector.c_str());
    for (int k = 0; k < n; k++) {
        cModule *du = network->getSubmodule(duVector.c_str(), k);
        if (du == nullptr)
            continue;
        auto *follower = dynamic_cast<UavFollowerMobility *>(du->getSubmodule("mobility"));
        if (follower != nullptr && follower->getSumoId() == value)
            return du;
    }
    return nullptr;
}

// Estacion (donante o DU) con ese macNodeId, o nullptr
cModule *IabParentController::stationById(MacNodeId id)
{
    cModule *network = getSimulation()->getSystemModule();
    cModule *donor = network->getSubmodule(donorModule.c_str());
    if (donor != nullptr && (MacNodeId) donor->par("macNodeId").intValue() == id)
        return donor;
    int n = network->getSubmoduleVectorSize(duVector.c_str());
    for (int k = 0; k < n; k++) {
        cModule *du = network->getSubmodule(duVector.c_str(), k);
        if (du != nullptr && (MacNodeId) du->par("macNodeId").intValue() == id)
            return du;
    }
    return nullptr;
}

// true si enganchar el MT mtIndex a 'station' cerraria un bucle con los padres
// que tienen AHORA los MT en el Binder: la cadena de 'station' hasta el
// donante pasa por el DU de ese mismo UAV. Pasa un instante cuando el gemelo
// invierte una relacion (A colgaba de B y ahora B cuelga de A): se espera a
// que el otro MT cambie primero.
bool IabParentController::wouldCreateLoop(int mtIndex, cModule *station)
{
    cModule *network = getSimulation()->getSystemModule();
    cModule *donor = network->getSubmodule(donorModule.c_str());
    cModule *ownDu = network->getSubmodule(duVector.c_str(), mtIndex);
    Binder *binder = getBinder();
    cModule *cur = station;
    for (int hops = 0; hops < 64 && cur != nullptr; hops++) {
        if (cur == ownDu)
            return true;
        if (cur == donor || !cur->isVector())
            return false;
        cModule *mt = network->getSubmodule(mtVector.c_str(), cur->getIndex());
        if (mt == nullptr)
            return false;
        MacNodeId mtId = (MacNodeId) mt->par("nrMacNodeId").intValue();
        cur = stationById(binder->getNextHop(mtId));
    }
    return cur != nullptr;   // demasiados saltos: bucle entre otros UAVs
}

void IabParentController::poll()
{
    veins::TraCICommandInterface *traci = manager->getCommandInterface();
    if (traci == nullptr)
        return;     // aun no hay conexion con SUMO
    const auto& hosts = manager->getManagedHosts();

    cModule *network = getSimulation()->getSystemModule();
    int n = network->getSubmoduleVectorSize(mtVector.c_str());

    for (int i = 0; i < n; i++) {
        cModule *mt = network->getSubmodule(mtVector.c_str(), i);
        if (mt == nullptr)
            continue;
        auto *follower = dynamic_cast<UavFollowerMobility *>(mt->getSubmodule("mobility"));
        if (follower == nullptr)
            continue;
        const std::string& uavId = follower->getSumoId();
        if (hosts.find(uavId) == hosts.end())
            continue;   // el UAV no esta (ahora) en SUMO

        std::string value;
        traci->vehicle(uavId).getParameter(parentParameter, value);
        if (value.empty())
            continue;   // el gemelo no ha decidido el padre de este UAV

        cModule *station = findParentStation(value);
        if (station == nullptr) {
            warnOnce("unknown:" + value, "padre desconocido '" + value + "' para '" + uavId + "'");
            continue;
        }
        if (station == network->getSubmodule(duVector.c_str(), i)) {
            warnOnce("self:" + uavId, "'" + uavId + "' no puede ser su propio padre");
            continue;
        }
        auto *stFollower = dynamic_cast<UavFollowerMobility *>(station->getSubmodule("mobility"));
        if (stFollower != nullptr && stFollower->isParked()) {
            // El UAV padre no esta en mision: su DU esta aparcado fuera del mapa
            if (lastRequest[i] != value + "#parked")
                std::cout << "[IabParentController] t=" << simTime() << " " << mt->getFullName()
                          << " ('" << uavId << "'): el padre pedido '" << value
                          << "' esta aparcado; se espera" << std::endl;
            lastRequest[i] = value + "#parked";
            continue;
        }

        if (wouldCreateLoop(i, station)) {
            if (lastRequest[i] != value + "#loop")
                std::cout << "[IabParentController] t=" << simTime() << " " << mt->getFullName()
                          << " ('" << uavId << "'): el cambio a '" << value << "' cerraria un bucle"
                          " con los padres actuales; se espera a que cambien los otros UAVs" << std::endl;
            lastRequest[i] = value + "#loop";
            continue;
        }

        auto *phy = dynamic_cast<NRPhyUeIab *>(mt->getSubmodule("cellularNic")->getSubmodule("nrPhy"));
        if (phy == nullptr)
            throw cRuntimeError("IabParentController: la capa fisica de '%s' no es NRPhyUeIab "
                                "(falta *.%s[*].cellularNic.NRPhyType = \"NRPhyUeIab\")",
                                mt->getFullName(), mtVector.c_str());

        MacNodeId target = (MacNodeId) station->par("macNodeId").intValue();
        if (phy->forceParent(target)) {
            numChanges++;
            std::cout << "[IabParentController] t=" << simTime() << " " << mt->getFullName()
                      << " ('" << uavId << "'): nuevo padre " << station->getFullName()
                      << " (macNodeId " << target << ")" << std::endl;
        }
        lastRequest[i] = value;
    }
}

// Etiqueta y color de cada UAV segun su padre real (Binder) y sus saltos
void IabParentController::updateLabels()
{
    cModule *network = getSimulation()->getSystemModule();
    cModule *donor = network->getSubmodule(donorModule.c_str());
    Binder *binder = getBinder();
    int n = network->getSubmoduleVectorSize(duVector.c_str());

    for (int i = 0; i < n; i++) {
        cModule *du = network->getSubmodule(duVector.c_str(), i);
        cModule *mt = network->getSubmodule(mtVector.c_str(), i);
        if (du == nullptr || mt == nullptr)
            continue;
        auto *follower = dynamic_cast<UavFollowerMobility *>(du->getSubmodule("mobility"));

        std::string label, color;
        if (follower == nullptr || !follower->isParked()) {
            // Padre directo y saltos hasta la torre
            MacNodeId mtId = (MacNodeId) mt->par("nrMacNodeId").intValue();
            cModule *parent = stationById(binder->getNextHop(mtId));
            if (parent == nullptr) {
                label = "sin padre";
                color = "gray";
            }
            else {
                std::string parentName = parent->getFullName();
                auto *pf = dynamic_cast<UavFollowerMobility *>(parent->getSubmodule("mobility"));
                if (pf != nullptr)
                    parentName = pf->getSumoId();
                int hops = 1;
                cModule *cur = parent;
                while (cur != donor && cur != nullptr && cur->isVector() && hops < 64) {
                    cModule *m = network->getSubmodule(mtVector.c_str(), cur->getIndex());
                    if (m == nullptr)
                        break;
                    cur = stationById(binder->getNextHop((MacNodeId) m->par("nrMacNodeId").intValue()));
                    hops++;
                }
                label = "padre: " + parentName;
                if (hops > 1)
                    label += " (" + std::to_string(hops) + " saltos)";
                color = hops == 1 ? "#2E7D32" : (hops == 2 ? "#EF6C00" : "#C62828");
            }
        }

        std::string key = label + "|" + color;
        if (lastLabel[i] == key)
            continue;
        lastLabel[i] = key;

        cDisplayString& ds = du->getDisplayString();
        if (label.empty()) {
            // UAV en la base: sin etiqueta ni color
            ds.setTagArg("t", 0, "");
            ds.setTagArg("i", 1, "");
            ds.setTagArg("i", 2, "");
        }
        else {
            ds.setTagArg("t", 0, label.c_str());
            ds.setTagArg("t", 1, "t");
            ds.setTagArg("t", 2, color.c_str());
            ds.setTagArg("i", 1, color.c_str());
            ds.setTagArg("i", 2, "40");
        }
    }
}

void IabParentController::finish()
{
    recordScalar("cambiosDePadre", numChanges);
}
