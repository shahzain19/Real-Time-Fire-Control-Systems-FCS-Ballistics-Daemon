#pragma once
#include <cmath>

struct Vector3 {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    inline Vector3 operator+(const Vector3& v) const { return {x + v.x, y + v.y, z + v.z}; }
    inline Vector3 operator-(const Vector3& v) const { return {x - v.x, y - v.y, z - v.z}; }
    inline Vector3 operator*(double scalar) const { return {x * scalar, y * scalar, z * scalar}; }
    inline Vector3 operator/(double scalar) const { return {x / scalar, y / scalar, z / scalar}; }

    inline double magnitude() const { return std::sqrt(x*x + y*y + z*z); }
    
    inline Vector3 normalize() const {
        double mag = magnitude();
        return (mag > 0.0) ? *this / mag : Vector3{0,0,0};
    }

    inline double dot(const Vector3& v) const { return x*v.x + y*v.y + z*v.z; }
    
    inline Vector3 cross(const Vector3& v) const {
        return {
            y * v.z - z * v.y,
            z * v.x - x * v.z,
            x * v.y - y * v.x
        };
    }
};