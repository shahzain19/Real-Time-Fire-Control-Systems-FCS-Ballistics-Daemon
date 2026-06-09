#include "Atmosphere.hpp"
#include <cmath>

AtmosphericState Atmosphere::get_state_at_altitude(double altitude) {
    // Sea level constants (International Standard Atmosphere)
    const double P0 = 101325.0; // Pa
    const double T0 = 288.15;   // K (15 C)
    const double L = 0.0065;    // Temperature lapse rate (K/m)
    const double R = 8.31447;   // Ideal gas constant
    const double M = 0.0289644; // Molar mass of dry air (kg/mol)
    const double g = 9.80665;   // m/s^2

    if (altitude < 11000.0) { // Troposphere
        double T = T0 - L * altitude;
        double pressure = P0 * std::pow(1.0 - (L * altitude) / T0, (g * M) / (R * L));
        double density = (pressure * M) / (R * T);
        double speed_of_sound = std::sqrt(1.4 * 287.05 * T); // gamma * R_specific * T
        return { density, speed_of_sound };
    }
    
    // Stratosphere fallback simplification
    return { 0.3639, 295.0 }; 
}