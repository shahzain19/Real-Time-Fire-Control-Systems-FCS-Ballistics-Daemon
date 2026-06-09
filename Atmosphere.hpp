#pragma once

struct AtmosphericState {
    double density;      // kg/m^3
    double speed_of_sound; // m/s
};

class Atmosphere {
public:
    // Calculates air density and speed of sound at a given altitude (meters)
    static AtmosphericState get_state_at_altitude(double altitude_meters);
};