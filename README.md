# Tactical Fire Control System (TFCS) Completely open source btw.
just joking but you can contribute to the project

A high-performance C++ ballistic trajectory simulation engine designed for accurate kinetic projectile modeling and automated fire control solution generation.


## Overview

The TFCS leverages high-precision numerical integration to calculate projectile flight paths in varying atmospheric conditions. It uses the Runge-Kutta 4 (RK4) method to simulate trajectories, accounting for drag, gravity, coriolis effects, and wind drift.

## Build Requirements

- **Compiler:** C++17 compliant compiler (e.g., `g++`, `clang++`)
- **Build System:** Manual build or simple Makefile recommended.

### Building from Source

```bash
++ -O3 -std=c++17 main.cpp Atmosphere.cpp BallisticsEngine.cpp FireControlSystem.cpp TacticalTelemetryServer.cpp -o tactical_daemon
./tactical_daemon
                                                                                                                                                     
```

## Architecture

- **`BallisticsEngine`**: Core physics engine. Implements the RK4 numerical integrator and handles force calculations (gravity, drag, Coriolis).
- **`FireControlSystem`**: Iterative solver module. Uses Jacobian-based numerical inversion to solve for required barrel elevation and azimuth to hit a specific target coordinate.
- **`Atmosphere`**: Provides International Standard Atmosphere (ISA) models for air density and speed of sound at altitude.
- **`Projectile`**: Data structure defining physical properties of the ammunition (mass, diameter, ballistic coefficient).
- **`Vector3`**: High-performance 3D math utility library.
- **`main.cpp`**: Entry point. Sets up the simulation environment, defines projectile/target parameters, and invokes the FCS.

## Usage

The system is designed to be integrated into larger fire control loops.

1. Instantiate a `BallisticsEngine` with the current environment (latitude, wind vector).
2. Instantiate a `FireControlSystem` with the `BallisticsEngine` and target muzzle velocity.
3. Call `solve_target()` with projectile specs and target coordinates.

```cpp
// Example
Projectile p = { 43.2, 0.155, 0.55 }; // Mass, Diameter, BC
BallisticsEngine engine(45.0, {0, 0, 15});
FireControlSystem fcs(engine, 827.0);

Vector3 target = { 14500.0, 0.0, 0.0 };
FiringSolution sol = fcs.solve_target(p, target);
```
