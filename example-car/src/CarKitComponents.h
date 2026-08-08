#pragma once

#include "ofMain.h"
#include "pbd/components.h"
#include "VehicleFactories.h"
#include <array>
#include <string>

enum class CarDriveMode { FWD = 0, RWD = 1, AWD = 2 };

// Grip / drift tuning (live: friction sync + post-step slip).
struct car_tire_settings {
    float gripFriction   = 1.2f;
    float driftEase      = 0.42f;   // 0 = sticky, 1 = easy slide
    float slipAngleStart = 0.22f;   // radians before drift grip cuts in
    float awdRearBias    = 0.58f;  // AWD: more torque to rear (0.5 = even)
};

// Throttle / steer response (was hard-coded in applyDrive).
struct car_drive_settings {
    float driveAccel  = 70.f;   // hub thrust per unit throttle
    float steerAccel  = 16.f;   // yaw rate scale while steering
    float brakeFactor = 12.f;   // velocity damping when braking
    float engineBoost = 0.55f;  // extra engine-block thrust fraction
};

// Visual mesh tuning (live in draw; no respawn required).
struct car_geometry_settings {
    int   wheelRingSegments    = 24;    // wireframe tire circle resolution
    int   wheelBarrelRings     = 4;     // wireframe hoops along axle
    int   wheelSpokeCount      = 8;
    float wheelLengthScale     = 0.55f; // tire width along axle = wheelRadius * scale
    float wheelWidthScale      = 1.f;   // wireframe visual width multiplier
    int   cylinderRadialSegs   = 20;   // solid tire mesh
    int   cylinderBarrelSegs   = 8;    // solid tire hoops (fixes “two disks” look)
    int   colliderSphereSlices = 10;    // debug collider spheres
    int   colliderSphereStacks = 8;
    float frameLineWidth       = 2.f;
    float centerMarkerRadius   = 0.08f;
    glm::vec3 engineHalfSize     { 0.28f, 0.16f, 0.35f };
    glm::vec3 engineTopHalfSize  { 0.22f, 0.11f, 0.25f };
    glm::vec3 engineTopOffset     { 0.f, 0.06f, 0.05f }; // local: up, forward
};

// ECS tag for the logical car (scene tree + inspector). Physics lives on
// vehicle_body + particles; this component holds tuning and drive input.
struct car_profile_component {
    std::string name = "Car";
    ofColor     color { 180, 200, 255 };
    glm::vec3   spawnOrigin { 0.f };

    pbd::VehicleConfig      physicsCfg;
    car_geometry_settings   geometry;
    entt::entity            vehicleBody = entt::null;

    float throttle = 0.f;
    float steer    = 0.f;
    float brake    = 0.f;

    CarDriveMode      driveMode = CarDriveMode::AWD;
    car_drive_settings drive;
    car_tire_settings tires;

    float odometerFront = 0.f;
    float odometerRear  = 0.f;
    std::array<float, 4> wheelRoll { 0.f, 0.f, 0.f, 0.f };
    float frontSteerYaw = 0.f;
};
