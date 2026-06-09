#pragma once
#include "Projectile.hpp"

class BallisticsEngine {
private:
    // Earth's angular velocity vector at a given latitude (rad/s)
    Vector3 omega_earth;
    Vector3 wind_vector; // Added: Wind speed and direction in m/s (X, Y, Z)
    
    // Calculates total acceleration vector acting on the projectile
    Vector3 calculate_acceleration(const Projectile& p, double altitude);

public:
    BallisticsEngine(double latitude_degrees, const Vector3& wind);

    // Integrates the projectile state forward by time step dt using RK4
    void step_rk4(Projectile& p, double dt);
};