#include "BallisticsEngine.hpp"
#include "FireControlSystem.hpp"
#include "TacticalTelemetryServer.hpp"
#include <iostream>

int main() {
    std::cout << "====================================================\n";
    std::cout << "     TACTICAL INTEGRATED DAEMON CORE WORKSTATION     \n";
    std::cout << "====================================================\n";

    // Build default projectile footprint template
    Projectile standard_155mm;
    standard_155mm.mass_kg = 43.2;
    standard_155mm.diameter_meters = 0.155;
    standard_155mm.ballistic_coefficient = 0.55;

    double muzzle_v = 827.0;
    Vector3 active_wind = { 0.0, 0.0, 15.0 }; // Persistent 15 m/s side wind

    BallisticsEngine physics_engine(45.0, active_wind);
    FireControlSystem fcs(physics_engine, muzzle_v);

    // Setup network endpoints: 
    // Listen on 9001 (CoT streams) | Broadcast solutions out on 9002
    int inbound_port = 9001;
    int outbound_port = 9002;

    TacticalTelemetryServer server(inbound_port, outbound_port, fcs, standard_155mm);
    
    // Launch infinite tracking process
    server.start_daemon();

    return 0;
}