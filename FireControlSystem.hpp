#pragma once
#include "BallisticsEngine.hpp"
#include "Projectile.hpp"

struct FiringSolution {
    bool solution_found = false;
    double launch_elevation_deg = 0.0; // Up/down angle
    double launch_azimuth_deg = 0.0;   // Left/right angle
    double flight_time_sec = 0.0;
    double miss_distance_meters = 0.0;
};

class FireControlSystem {
private:
    BallisticsEngine& engine;
    double muzzle_velocity;

public:
    FireControlSystem(BallisticsEngine& target_engine, double v_muzzle);

    // Iteratively solves for the correct angles to hit target_pos from (0,0,0)
    FiringSolution solve_target(const Projectile& reference_projectile, const Vector3& target_pos);
};