//
// UavFollowerMobility.cc
//

#include "UavFollowerMobility.h"

#include <iostream>
#include <sstream>
#include <cstring>
#include "veins/modules/mobility/traci/TraCIScenarioManager.h"
#include "veins/modules/mobility/traci/TraCICommandInterface.h"

using namespace omnetpp;

Define_Module(UavFollowerMobility);

void UavFollowerMobility::initialize(int stage)
{
    MovingMobilityBase::initialize(stage);

    if (stage == inet::INITSTAGE_LOCAL) {
        readAltitudeFromSumo = par("readAltitudeFromSumo").boolValue();
        altitudeParameter = par("altitudeParameter").stdstringValue();
        currentAltitude = par("defaultAltitude").doubleValue();
        readStateFromSumo = par("readStateFromSumo").boolValue();
        stateParameter = par("stateParameter").stdstringValue();

        parkInactive = par("parkInactive").boolValue();
        std::istringstream states(par("parkStates").stdstringValue());
        for (std::string s; states >> s; )
            parkStates.insert(s);
        parkPosition = inet::Coord(par("parkX").doubleValue(),
                                   par("parkY").doubleValue(),
                                   par("parkZ").doubleValue());

        sumoId = par("sumoId").stdstringValue();
        if (sumoId.empty()) {
            cModule *host = getParentModule();   // gNodeB[i]
            if (!host->isVector())
                throw cRuntimeError("UavFollowerMobility: sumoId vacio y '%s' no es un vector",
                                    host->getFullPath().c_str());
            sumoId = "uav" + std::to_string(host->getIndex());
        }
        partnerId = par("partnerSumoId").stdstringValue();
        if (partnerId == sumoId)
            partnerId.clear();

        const char *mgrName = par("managerModule");
        cModule *mgr = getSimulation()->getSystemModule()->getSubmodule(mgrName);
        manager = dynamic_cast<veins::TraCIScenarioManager *>(mgr);
        if (manager == nullptr)
            throw cRuntimeError("UavFollowerMobility: no hay un TraCIScenarioManager llamado '%s' en la red",
                                mgrName);

        // Icono del gNodeB embarcado: pequeno, para que se vea encima del dron
        // (el dron lo dibuja el modulo uav[k] de Veins). Cuando el gNodeB esta
        // aparcado queda fuera del mapa y solo se ve el dron.
        if (strlen(par("hostIcon").stringValue()) > 0) {
            cDisplayString& ds = getParentModule()->getDisplayString();
            ds.setTagArg("i", 0, par("hostIcon").stringValue());
            ds.setTagArg("is", 0, par("hostIconSize").stringValue());
        }

        // Visibles en el inspector de Qtenv
        WATCH(uavState);
        WATCH(presentInSumo);
        WATCH(currentAltitude);
        WATCH(parked);

        std::cout << "[UavFollowerMobility] " << getParentModule()->getFullName()
                  << " seguira al vehiculo SUMO '" << sumoId << "'"
                  << (readAltitudeFromSumo ? " (altura: parametro TraCI '" + altitudeParameter + "')"
                                           : " (altura fija)")
                  << (parkInactive ? "; se aparca si el UAV no esta en mision" : "")
                  << (partnerId.empty() ? "" : "; pareja de relevo '" + partnerId + "'")
                  << std::endl;
    }
}

void UavFollowerMobility::handleSelfMessage(cMessage *message)
{
    // Unico punto seguro para hablar con SUMO: es un evento propio, no una
    // llamada perezosa desde dentro del paso de Veins (ver cabecera).
    if (readAltitudeFromSumo && presentInSumo)
        readAltitude();
    if (readStateFromSumo && presentInSumo)
        readState();
    if (readStateFromSumo && !partnerId.empty())
        checkRelief();

    MovingMobilityBase::handleSelfMessage(message);
}

void UavFollowerMobility::readAltitude()
{
    veins::TraCICommandInterface *traci = manager->getCommandInterface();
    if (traci == nullptr)
        return;

    // SUMO devuelve "" si el vehiculo no tiene ese parametro
    std::string value;
    traci->vehicle(sumoId).getParameter(altitudeParameter, value);

    if (value.empty()) {
        if (!altitudeWarningShown) {
            std::cout << "[UavFollowerMobility] AVISO: '" << sumoId << "' devuelve vacio en el parametro '"
                      << altitudeParameter << "'. Se usa z=" << currentAltitude
                      << " m. Comprueba que main_.py llama a publish_altitude() y que"
                         " 'OMNeT Mode' esta a true en config.json." << std::endl;
            altitudeWarningShown = true;
        }
        return;
    }

    try {
        currentAltitude = std::stod(value);
    }
    catch (const std::exception&) {
        if (!altitudeWarningShown) {
            std::cout << "[UavFollowerMobility] AVISO: valor de altura no numerico '" << value
                      << "' en '" << sumoId << "'" << std::endl;
            altitudeWarningShown = true;
        }
    }
}

void UavFollowerMobility::readState()
{
    std::string value = readStateOf(sumoId, uavState);
    if (value == uavState)
        return;

    std::cout << "[UavFollowerMobility] '" << sumoId << "' estado " << uavState
              << " -> " << value << " en t=" << simTime() << "s" << std::endl;
    uavState = value;
}

// Estado publicado por el plugin para el vehiculo 'id'. Si no se puede leer
// (no hay conexion o el plugin no lo publica) devuelve 'current'.
std::string UavFollowerMobility::readStateOf(const std::string& id, const std::string& current)
{
    veins::TraCICommandInterface *traci = manager->getCommandInterface();
    if (traci == nullptr)
        return current;

    // SUMO devuelve "" si el plugin no publica el estado
    std::string value;
    traci->vehicle(id).getParameter(stateParameter, value);
    return value.empty() ? current : value;
}

bool UavFollowerMobility::isInSumo(const std::string& id)
{
    const auto& hosts = manager->getManagedHosts();
    return hosts.find(id) != hosts.end();
}

// Relevo: si el UAV activo ha dejado la mision, pasar a la pareja cuando
// esta en MISSION (el relevo ya esta alli) o en STANDBY (para que el gemelo
// la despliegue). En cualquier otro caso se sigue con el activo.
void UavFollowerMobility::checkRelief()
{
    if (!isInSumo(partnerId)) {
        partnerState = "ABSENT";
        return;
    }
    partnerState = readStateOf(partnerId, partnerState);

    std::string active = getUavState();
    if (active == "MISSION")
        return;

    bool partnerServes = (partnerState == "MISSION");
    bool partnerReady = (partnerState == "STANDBY" && active != "STANDBY");
    if (!partnerServes && !partnerReady)
        return;

    std::cout << "[UavFollowerMobility] " << getParentModule()->getFullName()
              << ": relevo '" << sumoId << "' (" << active << ") -> '" << partnerId
              << "' (" << partnerState << ") en t=" << simTime() << "s" << std::endl;

    std::swap(sumoId, partnerId);
    std::swap(uavState, partnerState);
    presentInSumo = true;          // la pareja esta en SUMO (comprobado arriba)
    altitudeWarningShown = false;
    if (readAltitudeFromSumo)
        readAltitude();
}

void UavFollowerMobility::setParked(bool park)
{
    if (park) {
        lastPosition = parkPosition;
        lastVelocity = inet::Coord::ZERO;
    }
    if (park == parked)
        return;
    parked = park;
    std::cout << "[UavFollowerMobility] " << getParentModule()->getFullName()
              << (park ? " aparcado" : " desaparcado")
              << " ('" << sumoId << "' en " << getUavState() << ") en t=" << simTime() << "s"
              << std::endl;
}

void UavFollowerMobility::move()
{
    // Mapa id SUMO -> modulo gestionado por Veins
    const auto& hosts = manager->getManagedHosts();
    auto it = hosts.find(sumoId);
    cModule *uavModule = (it != hosts.end()) ? it->second : nullptr;

    if (uavModule == nullptr) {
        if (presentInSumo) {
            std::cout << "[UavFollowerMobility] '" << sumoId << "' ha desaparecido de SUMO en t="
                      << simTime() << "s; " << getParentModule()->getFullName()
                      << (parkInactive ? " se aparca" : " se queda en la ultima posicion")
                      << std::endl;
        }
        presentInSumo = false;
        lastVelocity = inet::Coord::ZERO;
        // Si el UAV ya existio y se ha ido, se aparca. Si aun no ha aparecido
        // nunca, el gNodeB se queda en su posicion inicial.
        if (parkInactive && hasUavPosition)
            setParked(true);
        return;
    }

    auto *src = dynamic_cast<inet::IMobility *>(uavModule->getSubmodule("mobility"));
    if (src == nullptr)
        throw cRuntimeError("UavFollowerMobility: '%s' no tiene submodulo 'mobility' (IMobility)",
                            uavModule->getFullPath().c_str());

    if (!presentInSumo) {
        presentInSumo = true;
        std::cout << "[UavFollowerMobility] " << getParentModule()->getFullName()
                  << " enganchado a '" << sumoId << "' (" << uavModule->getFullName()
                  << ") en t=" << simTime() << "s" << std::endl;
    }

    // Posicion real del UAV: se guarda siempre, este o no aparcado el gNodeB
    const inet::Coord& p = src->getCurrentPosition();
    uavPosition = inet::Coord(p.x, p.y, currentAltitude);
    hasUavPosition = true;

    if (parkInactive && parkStates.count(uavState) > 0) {
        setParked(true);
        return;
    }

    setParked(false);
    lastPosition = uavPosition;
    lastVelocity = src->getCurrentVelocity();
    lastVelocity.z = 0;
}
