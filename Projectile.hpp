#pragma once
#include "Vector3.hpp"

struct Projectile {
    double mass_kg;
    double diameter_meters;
    double ballistic_coefficient; // G1 or G7 representation
    
    Vector3 position;
    Vector3 velocity;

    double get_cross_sectional_area() const {
        const double PI = 3.14159265358979323846;
        double radius = diameter_meters / 2.0;
        return PI * radius * radius;
    }
};