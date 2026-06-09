#include "FireControlSystem.hpp"
#include <cmath>
#include <iostream>

FireControlSystem::FireControlSystem(BallisticsEngine& target_engine, double v_muzzle) 
    : engine(target_engine), muzzle_velocity(v_muzzle) {}

Vector3 run_simulation(BallisticsEngine& engine, const Projectile& reference, double muzzle_v, double elev_rad, double az_rad, double& out_time) {
    Projectile shell = reference;
    shell.position = { 0.0, 0.0, 0.0 };
    
    double v_horizontal = muzzle_v * std::cos(elev_rad);
    shell.velocity.x = v_horizontal * std::cos(az_rad);
    shell.velocity.y = muzzle_v * std::sin(elev_rad);
    shell.velocity.z = v_horizontal * std::sin(az_rad);

    out_time = 0.0;
    double dt = 0.01;
    
    // High-fidelity continuous ground-tracking loop
    while (shell.position.y >= 0.0) {
        engine.step_rk4(shell, dt);
        out_time += dt;
    }
    
    // Linear interpolation to find exact impact spot at Y = 0.0
    // This removes the numeric noise that breaks derivatives!
    if (shell.velocity.y < 0.0) {
        double t_offset = -shell.position.y / shell.velocity.y;
        shell.position = shell.position + (shell.velocity * t_offset);
        out_time += t_offset;
    }
    
    return shell.position;
}

FiringSolution FireControlSystem::solve_target(const Projectile& reference_projectile, const Vector3& target_pos) {
    const double PI = 3.14159265358979323846;
    FiringSolution sol;

    // Target range targets on the flat horizontal map plane
    double target_range = std::sqrt(target_pos.x * target_pos.x + target_pos.z * target_pos.z);

    // Hard boundary constraints for low-angle profiles
    double min_elev = 0.0 * (PI / 180.0);
    double max_elev = 45.0 * (PI / 180.0);

    // Initial Guess Setup
    double elev_rad = 25.0 * (PI / 180.0);
    double az_rad = std::atan2(target_pos.z, target_pos.x);

    // History variables for Secant Method tracking
    double prev_elev = 20.0 * (PI / 180.0);
    double dummy_time;
    Vector3 prev_pos = run_simulation(engine, reference_projectile, muzzle_velocity, prev_elev, az_rad, dummy_time);
    double prev_range_err = std::sqrt(prev_pos.x*prev_pos.x + prev_pos.z*prev_pos.z) - target_range;

    int max_iterations = 30;
    double tolerance_meters = 0.1; // 10 centimeters precision target

    for (int i = 0; i < max_iterations; ++i) {
        double current_time = 0.0;
        Vector3 pos = run_simulation(engine, reference_projectile, muzzle_velocity, elev_rad, az_rad, current_time);

        // Calculate explicit contextual errors
        double current_range = std::sqrt(pos.x * pos.x + pos.z * pos.z);
        double range_error = current_range - target_range;
        
        // Lateral cross-axis drift error (Distance away from the line connecting weapon to target)
        double target_az = std::atan2(target_pos.z, target_pos.x);
        double current_az = std::atan2(pos.z, pos.x);
        double az_error = current_az - target_az;

        double total_spatial_error = std::sqrt((pos.x - target_pos.x)*(pos.x - target_pos.x) + (pos.z - target_pos.z)*(pos.z - target_pos.z));

        std::cout << " Step " << i 
                  << " -> Spatial Miss: " << total_spatial_error 
                  << "m | Elev: " << elev_rad * (180.0/PI) 
                  << "deg | Az: " << az_rad * (180.0/PI) << "deg\n";

        if (total_spatial_error <= tolerance_meters) {
            sol.solution_found = true;
            sol.launch_elevation_deg = elev_rad * (180.0 / PI);
            sol.launch_azimuth_deg = az_rad * (180.0 / PI);
            sol.flight_time_sec = current_time;
            sol.miss_distance_meters = total_spatial_error;
            return sol;
        }

        // 1. ELEVATION UPDATE: Secant Step based entirely on Range Error tracking
        double denom = range_error - prev_range_err;
        double next_elev = elev_rad;
        if (std::abs(denom) > 1e-8) {
            next_elev = elev_rad - (range_error * (elev_rad - prev_elev)) / denom;
        } else {
            // Fallback to safe binary subdivision steps if derivatives flatten out
            next_elev = (range_error > 0.0) ? elev_rad - 0.01 : elev_rad + 0.01;
        }

        // Store history states
        prev_elev = elev_rad;
        prev_range_err = range_error;

        // Clamp elevation strictly inside physical 0-45 space
        elev_rad = std::max(min_elev, std::min(max_elev, next_elev));

        // 2. AZIMUTH UPDATE: Steer directly back into the offset angle error vector
        // Damped adjustment to prevent horizontal overshoot snaps
        az_rad -= (az_error * 0.7); 
    }

    return sol;
}