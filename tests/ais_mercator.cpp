#include <iostream>
#include <vector>
#include <string>
#include <iomanip>

#include "core/DataModels.h"
#include "io/AisParser.h"
#include "math/Mercator.h"

int main() {
    std::cout << "=== Navigation Avoidance System (Data Link Test) ===" << std::endl;

    // 1. Raw AIS Data
    std::string rawOwnShip = "1,0,10.2,113.5508,21.66241,122.1,117,0,0,0,166";
    std::string rawTargetShip = "565686914,0,2.8,114.225293,22.141643,306.2,325,0,0,0,660";

    // 2. Parse AIS Data
    std::cout << "\n[Step 1] Parsing AIS Data..." << std::endl;
    nav::AisData ownAis = nav::AisParser::parseLine(rawOwnShip);
    nav::AisData targetAis = nav::AisParser::parseLine(rawTargetShip);

    std::cout << "Own Ship MMSI: " << ownAis.mmsi << " | SOG: " << ownAis.sog << " | Lon: " << ownAis.lon << std::endl;
    std::cout << "Target Ship MMSI: " << targetAis.mmsi << " | SOG: " << targetAis.sog << " | Lon: " << targetAis.lon << std::endl;

    // 3. Init Mercator
    std::cout << "\n[Step 2] Initializing Mercator Projection..." << std::endl;
    nav::Mercator mercator;
    mercator.setOrigin(ownAis.lon, ownAis.lat); 

    // 4. Calculate Physics State
    std::cout << "\n[Step 3] Calculating Physics State..." << std::endl;
    nav::ShipState ownState = mercator.convertToState(ownAis);
    nav::ShipState targetState = mercator.convertToState(targetAis);

    std::cout << std::fixed << std::setprecision(2);
    
    std::cout << "--- Own Ship State (Origin) ---" << std::endl;
    std::cout << "X: " << ownState.x << " m, Y: " << ownState.y << " m" << std::endl;
    std::cout << "Vx: " << ownState.vx << " m/s, Vy: " << ownState.vy << " m/s" << std::endl;

    std::cout << "--- Target Ship State (Relative) ---" << std::endl;
    std::cout << "X: " << targetState.x << " m, Y: " << targetState.y << " m" << std::endl;
    std::cout << "Vx: " << targetState.vx << " m/s, Vy: " << targetState.vy << " m/s" << std::endl;

    return 0;
}