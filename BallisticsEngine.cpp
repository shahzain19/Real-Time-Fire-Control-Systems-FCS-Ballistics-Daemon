#include "BallisticsEngine.hpp"
#include "Atmosphere.hpp"
#include <cmath>

// Update the constructor to store wind
BallisticsEngine::BallisticsEngine(double latitude_degrees, const Vector3& wind) : wind_vector(wind) {
    const double PI = 3.14159265358979323846;
    double rad = latitude_degrees * (PI / 180.0);
    const double earth_omega_mag = 7.292115e-5;
    omega_earth = { 0.0, earth_omega_mag * std::sin(rad), earth_omega_mag * std::cos(rad) };
}

Vector3 BallisticsEngine::calculate_acceleration(const Projectile& p, double altitude) {
    AtmosphericState atmos = Atmosphere::get_state_at_altitude(altitude);
    
    // 1. Calculate Apparent Velocity (Velocity relative to the moving air)
    Vector3 v_relative = p.velocity - wind_vector;
    double v_mag = v_relative.magnitude();
    
    if (v_mag < 0.001) return {0.0, -9.80665, 0.0};

    // Gravity
    Vector3 gravity = { 0.0, -9.80665, 0.0 };

    // 2. Drag Curve based on apparent Mach number
    double mach = v_mag / atmos.speed_of_sound;
    double cd = 0.5; 
    if (mach > 1.0) cd = 0.4 / mach;
    else if (mach > 0.8) cd = 0.2 + (mach - 0.8) * 1.5;
    else cd = 0.2;

    // Drag force acts directly opposite to the APPARENT velocity vector
    double drag_force_mag = 0.5 * atmos.density * v_mag * v_mag * cd * p.get_cross_sectional_area();
    double drag_accel_mag = drag_force_mag / p.mass_kg;
    Vector3 drag_accel = v_relative.normalize() * (-drag_accel_mag / p.ballistic_coefficient);

    // 3. Coriolis
    Vector3 coriolis_accel = (omega_earth.cross(p.velocity)) * -2.0;

    return gravity + drag_accel + coriolis_accel;
}

void BallisticsEngine::step_rk4(Projectile& p, double dt) {
    // RK4 Integration passes
    // State = (Position, Velocity)
    // Derivative = (Velocity, Acceleration)

    // Pass 1
    Vector3 x1 = p.position;
    Vector3 v1 = p.velocity;
    Vector3 a1 = calculate_acceleration(p, x1.y);

    // Pass 2
    Vector3 x2 = p.position + v1 * (dt * 0.5);
    Vector3 v2 = p.velocity + a1 * (dt * 0.5);
    Projectile p2 = { p.mass_kg, p.diameter_meters, p.ballistic_coefficient, x2, v2 };
    Vector3 a2 = calculate_acceleration(p2, x2.y);

    // Pass 3
    Vector3 x3 = p.position + v2 * (dt * 0.5);
    Vector3 v3 = p.velocity + a2 * (dt * 0.5);
    Projectile p3 = { p.mass_kg, p.diameter_meters, p.ballistic_coefficient, x3, v3 };
    Vector3 a3 = calculate_acceleration(p3, x3.y);

    // Pass 4
    Vector3 x4 = p.position + v3 * dt;
    Vector3 v4 = p.velocity + a3 * dt;
    Projectile p4 = { p.mass_kg, p.diameter_meters, p.ballistic_coefficient, x4, v4 };
    Vector3 a4 = calculate_acceleration(p4, x4.y);

    // Update terminal state using weighted averages of the 4 passes
    p.position = p.position + (v1 + v2 * 2.0 + v3 * 2.0 + v4) * (dt / 6.0);
    p.velocity = p.velocity + (a1 + a2 * 2.0 + a3 * 2.0 + a4) * (dt / 6.0);
}