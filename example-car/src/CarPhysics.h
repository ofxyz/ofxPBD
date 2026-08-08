#pragma once

#include "CarKitComponents.h"
#include "CarTerrain.h"
#include "ofxPBD.h"
#include "ofxEnTTKit_all.h"
#include <glm/gtc/constants.hpp>
#include <glm/gtc/matrix_transform.hpp>

namespace car_physics {

// Heading in the XZ plane after steering (yaw about +Y).
inline glm::vec3 steeredHeading(const glm::vec3& forward,
                                const glm::vec3& right,
                                float steerYaw)
{
    glm::vec3 h = forward * std::cos(steerYaw) + right * std::sin(steerYaw);
    return glm::length(h) > 1e-6f ? glm::normalize(h) : forward;
}

// Wheel spindle: horizontal, perpendicular to rolling direction.
inline glm::vec3 wheelAxle(const glm::vec3& up, const glm::vec3& heading)
{
    glm::vec3 ax = glm::cross(up, heading);
    return glm::length(ax) > 1e-6f ? glm::normalize(ax) : glm::vec3(1.f, 0.f, 0.f);
}

inline void getFrameBasis(entt::registry& reg,
                          entt::entity vehicleBody,
                          glm::vec3& center,
                          glm::vec3& forward,
                          glm::vec3& right,
                          glm::vec3& up)
{
    up = { 0.f, 1.f, 0.f };
    if (!reg.valid(vehicleBody) || !reg.all_of<pbd::vehicle_body>(vehicleBody)) {
        center  = { 0.f, 0.f, 0.f };
        forward = { 0.f, 0.f, 1.f };
        right   = { 1.f, 0.f, 0.f };
        return;
    }

    const auto& vb = reg.get<pbd::vehicle_body>(vehicleBody);
    auto pos = [&](entt::entity e) { return reg.get<pbd::particle>(e).position; };

    glm::vec3 fl = pos(vb.fl_hub);
    glm::vec3 fr = pos(vb.fr_hub);
    glm::vec3 rl = pos(vb.rl_hub);
    glm::vec3 rr = pos(vb.rr_hub);

    center  = 0.25f * (fl + fr + rl + rr);
    glm::vec3 front = 0.5f * (fl + fr);
    glm::vec3 rear  = 0.5f * (rl + rr);
    forward = front - rear;
    if (glm::length(forward) < 1e-6f)
        forward = { 0.f, 0.f, 1.f };
    else
        forward = glm::normalize(forward);

    right = glm::cross(up, forward);
    if (glm::length(right) < 1e-6f)
        right = { 1.f, 0.f, 0.f };
    else
        right = glm::normalize(right);

    up = glm::normalize(glm::cross(forward, right));
}

// Strut follows chassis up (not world Y) so wheels stay under hubs when the frame rolls.
inline void syncSuspensionWelds(entt::registry& reg, car_profile_component& car) {
    if (!reg.valid(car.vehicleBody) || !reg.all_of<pbd::vehicle_body>(car.vehicleBody))
        return;

    glm::vec3 center, forward, right, up;
    getFrameBasis(reg, car.vehicleBody, center, forward, right, up);

    const glm::vec3 strut = -up * car.physicsCfg.suspensionRest;
    const float   comp    = car.physicsCfg.suspensionCompliance;

    auto& vb = reg.get<pbd::vehicle_body>(car.vehicleBody);
    auto set = [&](entt::entity susp) {
        if (!reg.valid(susp) || !reg.all_of<pbd::fixed_constraint>(susp)) return;
        auto& fc = reg.get<pbd::fixed_constraint>(susp);
        fc.rest_offset = strut;
        fc.compliance  = comp;
    };
    set(vb.fl_susp);
    set(vb.fr_susp);
    set(vb.rl_susp);
    set(vb.rr_susp);
}

// Keep wheels on the strut axis (hub → −up); kills lateral skew / camber drift.
inline void stabilizeWheelStruts(entt::registry& reg, entt::entity vehicleBody, float suspensionRest)
{
    if (!reg.valid(vehicleBody) || !reg.all_of<pbd::vehicle_body>(vehicleBody))
        return;

    glm::vec3 center, forward, right, up;
    getFrameBasis(reg, vehicleBody, center, forward, right, up);

    const auto& vb = reg.get<pbd::vehicle_body>(vehicleBody);
    const entt::entity pairs[][2] = {
        { vb.fl_hub, vb.fl_wheel }, { vb.fr_hub, vb.fr_wheel },
        { vb.rl_hub, vb.rl_wheel }, { vb.rr_hub, vb.rr_wheel },
    };

    for (auto& pr : pairs) {
        if (!reg.valid(pr[0]) || !reg.valid(pr[1])) continue;
        auto& hub = reg.get<pbd::particle>(pr[0]);
        auto& wp  = reg.get<pbd::particle>(pr[1]);
        float along = glm::dot(wp.position - hub.position, -up);
        along = glm::clamp(along, suspensionRest * 0.35f, suspensionRest);
        const glm::vec3 target = hub.position - up * along;
        const glm::vec3 delta  = target - wp.position;
        wp.position += delta;
        wp.prev_position += delta;
        // Kill lateral / longitudinal slip velocity relative to the strut.
        const float vAlong = glm::dot(wp.velocity - hub.velocity, -up);
        wp.velocity = hub.velocity + (-up) * vAlong;
    }
}

inline void syncEngineWeld(entt::registry& reg, car_profile_component& car) {
    if (!reg.valid(car.vehicleBody) || !reg.all_of<pbd::vehicle_body>(car.vehicleBody))
        return;

    auto& vb = reg.get<pbd::vehicle_body>(car.vehicleBody);
    if (!reg.valid(vb.engine_weld) || !reg.valid(vb.center) || !reg.valid(vb.engine))
        return;

    glm::vec3 center, forward, right, up;
    getFrameBasis(reg, car.vehicleBody, center, forward, right, up);

    glm::vec3 worldOffset =
        forward * car.physicsCfg.engineLocalOffset.z
        + right   * car.physicsCfg.engineLocalOffset.x
        + up      * car.physicsCfg.engineLocalOffset.y;

    reg.get<pbd::fixed_constraint>(vb.engine_weld).rest_offset = worldOffset;
}

// Live update: weld offset follows engineLocalOffset each frame; mass/collider here on edit.
inline void syncEngineFromConfig(entt::registry& reg, car_profile_component& car)
{
    syncSuspensionWelds(reg, car);
    syncEngineWeld(reg, car);

    if (!reg.valid(car.vehicleBody) || !reg.all_of<pbd::vehicle_body>(car.vehicleBody))
        return;

    const auto& vb  = reg.get<pbd::vehicle_body>(car.vehicleBody);
    const auto& cfg = car.physicsCfg;

    if (reg.valid(vb.engine)) {
        auto& ep = reg.get<pbd::particle>(vb.engine);
        ep.inv_mass = cfg.engineMass > 1e-3f ? 1.f / cfg.engineMass : 0.01f;
        if (auto* sc = reg.try_get<pbd::sphere_collider>(vb.engine))
            sc->radius = cfg.engineColliderRadius;
    }
}

inline void syncVehicleColliderRadii(entt::registry& reg, const car_profile_component& car)
{
    if (!reg.valid(car.vehicleBody) || !reg.all_of<pbd::vehicle_body>(car.vehicleBody))
        return;

    const auto& cfg = car.physicsCfg;
    const auto& vb  = reg.get<pbd::vehicle_body>(car.vehicleBody);
    const float fric = car.tires.gripFriction;

    auto set = [&](entt::entity e, float r) {
        if (!reg.valid(e)) return;
        if (auto* sc = reg.try_get<pbd::sphere_collider>(e)) {
            sc->radius = r;
            sc->friction = fric;
        }
    };

    set(vb.fl_wheel, cfg.wheelRadius);
    set(vb.fr_wheel, cfg.wheelRadius);
    set(vb.rl_wheel, cfg.wheelRadius);
    set(vb.rr_wheel, cfg.wheelRadius);
    set(vb.fl_hub, cfg.hubColliderRadius);
    set(vb.fr_hub, cfg.hubColliderRadius);
    set(vb.rl_hub, cfg.hubColliderRadius);
    set(vb.rr_hub, cfg.hubColliderRadius);
    set(vb.center, cfg.chassisColliderRadius);
    set(vb.engine, cfg.engineColliderRadius);
}

inline glm::vec3 chassisVelocity(entt::registry& reg, entt::entity vehicleBody)
{
    if (!reg.valid(vehicleBody) || !reg.all_of<pbd::vehicle_body>(vehicleBody))
        return { 0.f, 0.f, 0.f };

    const auto& vb = reg.get<pbd::vehicle_body>(vehicleBody);
    glm::vec3 v { 0.f };
    int n = 0;
    auto acc = [&](entt::entity e) {
        if (!reg.valid(e)) return;
        v += reg.get<pbd::particle>(e).velocity;
        ++n;
    };
    acc(vb.center);
    acc(vb.fl_hub);
    acc(vb.fr_hub);
    acc(vb.rl_hub);
    acc(vb.rr_hub);
    return n > 0 ? v / float(n) : glm::vec3(0.f);
}

inline void updateWheelVisuals(entt::registry& reg, car_profile_component& car, float dt) {
    if (!reg.valid(car.vehicleBody)) return;

    glm::vec3 center, forward, right, up;
    getFrameBasis(reg, car.vehicleBody, center, forward, right, up);

    const float steerInput  = -car.steer;
    const float targetSteer = steerInput * glm::half_pi<float>() * 0.4f;
    car.frontSteerYaw += (targetSteer - car.frontSteerYaw) * std::min(1.f, dt * 12.f);

    glm::vec3 frontHeading = steeredHeading(forward, right, car.frontSteerYaw);
    const float r = std::max(car.physicsCfg.wheelRadius, 0.05f);

    glm::vec3 vChassis = chassisVelocity(reg, car.vehicleBody);
    car.odometerFront += glm::dot(vChassis, frontHeading) * dt;
    car.odometerRear  += glm::dot(vChassis, forward) * dt;

    car.wheelRoll[0] = car.odometerFront / r;
    car.wheelRoll[1] = car.odometerFront / r;
    car.wheelRoll[2] = car.odometerRear / r;
    car.wheelRoll[3] = car.odometerRear / r;
}

inline bool drivesFront(CarDriveMode mode) {
    return mode == CarDriveMode::FWD || mode == CarDriveMode::AWD;
}

inline bool drivesRear(CarDriveMode mode) {
    return mode == CarDriveMode::RWD || mode == CarDriveMode::AWD;
}

inline void applyDrive(entt::registry& reg, car_profile_component& car, float dt) {
    if (!reg.valid(car.vehicleBody)) return;

    syncEngineFromConfig(reg, car);
    car.physicsCfg.wheelFriction = car.tires.gripFriction;
    syncVehicleColliderRadii(reg, car);

    glm::vec3 center, forward, right, up;
    getFrameBasis(reg, car.vehicleBody, center, forward, right, up);

    const float driveAccel  = car.drive.driveAccel;
    const float steerAccel  = car.drive.steerAccel;
    const float brakeFactor = car.drive.brakeFactor;
    const float engineBoost = car.drive.engineBoost;

    const float steerInput = -car.steer;
    glm::vec3 frontDrive = steeredHeading(forward, right, car.frontSteerYaw);

    const bool  frontOn = drivesFront(car.driveMode);
    const bool  rearOn  = drivesRear(car.driveMode);
    const float rb      = glm::clamp(car.tires.awdRearBias, 0.f, 1.f);
    const float frontGain = (car.driveMode == CarDriveMode::AWD) ? (1.15f * (1.f - 0.35f * rb)) : 1.f;
    const float rearGain  = (car.driveMode == CarDriveMode::AWD) ? (1.15f * (0.65f + 0.35f * rb)) : 1.15f;

    auto& vb = reg.get<pbd::vehicle_body>(car.vehicleBody);

    // Thrust on hubs/frame only — direct wheel impulses fight the strut constraints.

    auto drive_hub = [&](entt::entity hub, const glm::vec3& dir, float gain, bool on) {
        if (!on || !reg.valid(hub)) return;
        auto& p = reg.get<pbd::particle>(hub);
        if (p.inv_mass < 1e-9f) return;
        p.velocity += dir * (car.throttle * driveAccel * gain * dt);
        if (car.brake > 1e-3f)
            p.velocity *= 1.f / (1.f + car.brake * brakeFactor * dt);
    };
    drive_hub(vb.fl_hub, frontDrive, 0.85f * frontGain, frontOn);
    drive_hub(vb.fr_hub, frontDrive, 0.85f * frontGain, frontOn);
    drive_hub(vb.rl_hub, forward, 1.f * rearGain, rearOn);
    drive_hub(vb.rr_hub, forward, 1.f * rearGain, rearOn);
    if (frontOn || rearOn)
        drive_hub(vb.center, forward, 0.7f, true);

    // Light thrust on the contact wheels themselves so grip converts to motion.
    auto drive_wheel = [&](entt::entity wheel, const glm::vec3& dir, float gain, bool on) {
        if (!on || !reg.valid(wheel)) return;
        auto& p = reg.get<pbd::particle>(wheel);
        if (p.inv_mass < 1e-9f) return;
        p.velocity += dir * (car.throttle * driveAccel * 0.35f * gain * dt);
        if (car.brake > 1e-3f)
            p.velocity *= 1.f / (1.f + car.brake * brakeFactor * dt);
    };
    drive_wheel(vb.fl_wheel, frontDrive, frontGain, frontOn);
    drive_wheel(vb.fr_wheel, frontDrive, frontGain, frontOn);
    drive_wheel(vb.rl_wheel, forward, rearGain, rearOn);
    drive_wheel(vb.rr_wheel, forward, rearGain, rearOn);

    if (reg.valid(vb.engine) && (frontOn || rearOn)) {
        auto& ep = reg.get<pbd::particle>(vb.engine);
        ep.velocity += forward * (car.throttle * driveAccel * engineBoost * dt);
        if (car.brake > 1e-3f)
            ep.velocity *= 1.f / (1.f + car.brake * brakeFactor * dt);
    }

    if (std::abs(steerInput) > 1e-4f) {
        const glm::vec3 omega(0.f, steerInput * steerAccel, 0.f);
        auto yaw_steer = [&](entt::entity hub, float gain) {
            if (!reg.valid(hub)) return;
            glm::vec3 r = reg.get<pbd::particle>(hub).position - center;
            r.y = 0.f;
            if (glm::length(r) < 1e-6f) return;
            reg.get<pbd::particle>(hub).velocity += glm::cross(omega, r) * (dt * gain);
        };
        yaw_steer(vb.fl_hub, 1.f);
        yaw_steer(vb.fr_hub, 1.f);
        yaw_steer(vb.rl_hub, 0.45f);
        yaw_steer(vb.rr_hub, 0.45f);
        yaw_steer(vb.center, 0.3f);
    }
}

inline void applyDriftGrip(entt::registry& reg, car_profile_component& car, float dt)
{
    if (!reg.valid(car.vehicleBody) || car.tires.driftEase < 1e-4f) return;

    glm::vec3 center, forward, right, up;
    getFrameBasis(reg, car.vehicleBody, center, forward, right, up);
    glm::vec3 frontHeading = steeredHeading(forward, right, car.frontSteerYaw);

    const auto& vb = reg.get<pbd::vehicle_body>(car.vehicleBody);
    struct W { entt::entity e; glm::vec3 heading; };
    const W wheels[4] = {
        { vb.fl_wheel, frontHeading },
        { vb.fr_wheel, frontHeading },
        { vb.rl_wheel, forward },
        { vb.rr_wheel, forward },
    };

    for (const auto& w : wheels) {
        if (!reg.valid(w.e)) continue;
        auto& p = reg.get<pbd::particle>(w.e);
        glm::vec3 v = p.velocity;
        float vFwd = glm::dot(v, w.heading);
        glm::vec3 vLat = v - w.heading * vFwd;
        float latLen = glm::length(vLat);
        if (latLen < 1e-5f) continue;

        float speed = glm::length(v);
        float slipAng = (speed > 0.05f)
            ? std::atan2(latLen, std::abs(vFwd) + 0.05f)
            : 0.f;
        float slipT = glm::clamp(
            (slipAng - car.tires.slipAngleStart) / std::max(car.tires.slipAngleStart, 0.05f),
            0.f, 1.f);
        float latKeep = 1.f - car.tires.driftEase * slipT;
        p.velocity = w.heading * vFwd + vLat * latKeep;
    }
}

struct CarDrawOptions {
    float alphaScale     = 1.f;
    bool  wireframe      = false;
    bool  showColliders  = false;
};

namespace detail {

// Cylinder axis = axle; tread roll rotates all ring vertices in the (u,v) plane.
inline void wheelCylinderBasis(const glm::vec3& axleDir,
                              glm::vec3& ax,
                              glm::vec3& u,
                              glm::vec3& v)
{
    ax = glm::length(axleDir) > 1e-6f ? glm::normalize(axleDir)
                                      : glm::vec3(0.f, 1.f, 0.f);
    glm::vec3 ref = (std::abs(ax.y) < 0.9f) ? glm::vec3(0.f, 1.f, 0.f) : glm::vec3(1.f, 0.f, 0.f);
    u = glm::normalize(glm::cross(ref, ax));
    v = glm::normalize(glm::cross(ax, u));
}

inline glm::vec3 wheelCylinderPoint(const glm::vec3& center,
                                    const glm::vec3& ax,
                                    const glm::vec3& u,
                                    const glm::vec3& v,
                                    float alongAx,
                                    float radius,
                                    float rollRad,
                                    int segIndex,
                                    int segCount)
{
    float a = rollRad + glm::two_pi<float>() * float(segIndex) / float(segCount);
    return center + ax * alongAx + (u * std::cos(a) + v * std::sin(a)) * radius;
}

inline void drawWheelWireframe(const glm::vec3& center,
                               const glm::vec3& axleDir,
                               float radius,
                               float tireWidth,
                               float rollRad,
                               int ringSegments,
                               int barrelRings,
                               int /*spokes*/)
{
    ringSegments = glm::clamp(ringSegments, 6, 64);
    barrelRings  = glm::clamp(barrelRings, 1, 12);

    glm::vec3 ax, u, v;
    wheelCylinderBasis(axleDir, ax, u, v);
    const float halfW = tireWidth * 0.5f;

    const int rings = barrelRings + 1;
    for (int b = 0; b < rings; ++b) {
        float along = -halfW + (2.f * halfW) * float(b) / float(barrelRings);
        for (int i = 0; i < ringSegments; ++i) {
            glm::vec3 p0 = wheelCylinderPoint(center, ax, u, v, along, radius, rollRad, i, ringSegments);
            glm::vec3 p1 = wheelCylinderPoint(center, ax, u, v, along, radius, rollRad, i + 1, ringSegments);
            ofDrawLine(p0, p1);
        }
    }

    for (int i = 0; i < ringSegments; ++i) {
        glm::vec3 p0 = wheelCylinderPoint(center, ax, u, v, -halfW, radius, rollRad, i, ringSegments);
        glm::vec3 p1 = wheelCylinderPoint(center, ax, u, v, halfW, radius, rollRad, i, ringSegments);
        ofDrawLine(p0, p1);
    }
}

inline void drawTireSolid(const glm::vec3& center,
                         const glm::vec3& axisDir,
                         float radius,
                         float tireWidth,
                         float rollRad,
                         int radialSegs,
                         int barrelSegs)
{
    radialSegs = glm::clamp(radialSegs, 8, 48);
    barrelSegs = glm::clamp(barrelSegs, 2, 24);

    glm::vec3 ax, u, v;
    wheelCylinderBasis(axisDir, ax, u, v);
    const float halfW = tireWidth * 0.5f;

    ofMesh mesh;
    mesh.setMode(OF_PRIMITIVE_TRIANGLES);

    const int nR = radialSegs;
    const int nB = barrelSegs;

    for (int b = 0; b <= nB; ++b) {
        float along = -halfW + (2.f * halfW) * float(b) / float(nB);
        for (int i = 0; i < nR; ++i)
            mesh.addVertex(wheelCylinderPoint(center, ax, u, v, along, radius, rollRad, i, nR));
    }

    auto vid = [&](int ring, int seg) { return ring * nR + (seg % nR); };

    for (int b = 0; b < nB; ++b) {
        for (int i = 0; i < nR; ++i) {
            int i1 = (i + 1) % nR;
            int a = vid(b, i);
            int b0 = vid(b, i1);
            int c = vid(b + 1, i1);
            int d = vid(b + 1, i);
            mesh.addIndex(a);
            mesh.addIndex(b0);
            mesh.addIndex(c);
            mesh.addIndex(a);
            mesh.addIndex(c);
            mesh.addIndex(d);
        }
    }

    auto cap = [&](float along, bool outward) {
        int centerIdx = int(mesh.getNumVertices());
        mesh.addVertex(center + ax * along);
        int ringBase = (along < 0.f) ? 0 : nB * nR;
        for (int i = 0; i < nR; ++i) {
            int i1 = (i + 1) % nR;
            int a = ringBase + i;
            int b = ringBase + i1;
            if (outward) {
                mesh.addIndex(centerIdx);
                mesh.addIndex(a);
                mesh.addIndex(b);
            } else {
                mesh.addIndex(centerIdx);
                mesh.addIndex(b);
                mesh.addIndex(a);
            }
        }
    };
    cap(-halfW, false);
    cap(halfW, true);

    mesh.draw();
}

inline void drawOrientedBox(const glm::vec3& center,
                            const glm::vec3& forward,
                            const glm::vec3& right,
                            const glm::vec3& up,
                            const glm::vec3& halfSize)
{
    glm::mat4 m(1.f);
    m[0] = glm::vec4(right, 0.f);
    m[1] = glm::vec4(up, 0.f);
    m[2] = glm::vec4(forward, 0.f);
    m[3] = glm::vec4(center, 1.f);
    ofPushMatrix();
    ofMultMatrix(glm::value_ptr(m));
    ofDrawBox(0.f, 0.f, 0.f, halfSize.x * 2.f, halfSize.y * 2.f, halfSize.z * 2.f);
    ofPopMatrix();
}

} // namespace detail

inline void drawVehicleColliders(entt::registry& reg,
                                  entt::entity vehicleBody,
                                  const car_geometry_settings& geom,
                                  float alphaScale)
{
    if (!reg.valid(vehicleBody) || !reg.all_of<pbd::vehicle_body>(vehicleBody))
        return;

    const auto& vb = reg.get<pbd::vehicle_body>(vehicleBody);
    ofSetColor(255, 200, 80, int(100 * alphaScale));
    ofNoFill();
    ofSetLineWidth(1.f);
    ofSetSphereResolution(glm::clamp(geom.colliderSphereSlices, 4, 64));

    auto sphere = [&](entt::entity e) {
        if (!reg.valid(e)) return;
        auto* sc = reg.try_get<pbd::sphere_collider>(e);
        auto* p  = reg.try_get<pbd::particle>(e);
        if (!sc || !p || sc->is_static) return;
        ofDrawSphere(p->position, sc->radius);
    };

    sphere(vb.fl_hub);
    sphere(vb.fr_hub);
    sphere(vb.rl_hub);
    sphere(vb.rr_hub);
    sphere(vb.center);
    sphere(vb.engine);
    sphere(vb.fl_wheel);
    sphere(vb.fr_wheel);
    sphere(vb.rl_wheel);
    sphere(vb.rr_wheel);
    ofSetLineWidth(2.f);
}

inline void drawCar(entt::registry& reg,
                    const car_profile_component& car,
                    CarDrawOptions opts = {})
{
    const float alphaScale = opts.alphaScale;
    if (!reg.valid(car.vehicleBody) || !reg.all_of<pbd::vehicle_body>(car.vehicleBody))
        return;

    glm::vec3 center, forward, right, up;
    getFrameBasis(reg, car.vehicleBody, center, forward, right, up);

    const auto& vb  = reg.get<pbd::vehicle_body>(car.vehicleBody);
    const auto& geom = car.geometry;
    auto pos = [&](entt::entity e) {
        return reg.valid(e) ? reg.get<pbd::particle>(e).position : glm::vec3(0.f);
    };

    ofColor c = car.color;
    c.a = uint8_t(glm::clamp(c.a * alphaScale, 0.f, 255.f));

    ofSetColor(c);
    ofSetLineWidth(geom.frameLineWidth);
    ofNoFill();

    auto line = [&](entt::entity a, entt::entity b) {
        ofDrawLine(pos(a), pos(b));
    };

    line(vb.fl_hub, vb.fr_hub);
    line(vb.fr_hub, vb.rr_hub);
    line(vb.rr_hub, vb.rl_hub);
    line(vb.rl_hub, vb.fl_hub);
    line(vb.fl_hub, vb.rr_hub);
    line(vb.fr_hub, vb.rl_hub);
    for (auto h : { vb.fl_hub, vb.fr_hub, vb.rl_hub, vb.rr_hub })
        line(vb.center, h);

    ofColor cDim = c;
    cDim.a = uint8_t(cDim.a * 0.55f);
    ofSetColor(cDim);

    struct WheelPair { entt::entity hub, wheel; int idx; bool front; };
    const WheelPair pairs[4] = {
        { vb.fl_hub, vb.fl_wheel, 0, true  },
        { vb.fr_hub, vb.fr_wheel, 1, true  },
        { vb.rl_hub, vb.rl_wheel, 2, false },
        { vb.rr_hub, vb.rr_wheel, 3, false },
    };

    const float r      = car.physicsCfg.wheelRadius;
    const float tireW  = r * geom.wheelLengthScale * geom.wheelWidthScale;
    glm::vec3 frontHeading = steeredHeading(forward, right, car.frontSteerYaw);
    // Rear axle ⊥ forward (along track); front axle ⊥ steered heading.
    glm::vec3 frontAxle = wheelAxle(up, frontHeading);
    glm::vec3 rearAxle  = right;
    if (glm::length(rearAxle) < 1e-6f)
        rearAxle = wheelAxle(up, forward);

    const bool wf = opts.wireframe;
    if (wf) ofNoFill();
    else    ofFill();

    ofSetColor(c.getBrightness() * 0.9f);
    c.a = uint8_t(glm::clamp(float(c.a) * alphaScale, 0.f, 255.f));
    ofSetColor(c);

    for (const auto& wp : pairs) {
        glm::vec3 hubP   = pos(wp.hub);
        glm::vec3 wheelP = pos(wp.wheel);
        ofDrawLine(hubP, wheelP);

        glm::vec3 axle = wp.front ? frontAxle : rearAxle;
        if (wf) {
            detail::drawWheelWireframe(wheelP, axle, r, tireW, car.wheelRoll[wp.idx],
                geom.wheelRingSegments, geom.wheelBarrelRings, geom.wheelSpokeCount);
        } else {
            detail::drawTireSolid(wheelP, axle, r, tireW, car.wheelRoll[wp.idx],
                geom.cylinderRadialSegs, geom.cylinderBarrelSegs);
        }
    }

    if (reg.valid(vb.engine)) {
        glm::vec3 e = pos(vb.engine);
        glm::vec3 topOff = up * geom.engineTopOffset.y
                         + forward * geom.engineTopOffset.z
                         + right * geom.engineTopOffset.x;
        if (wf) {
            ofSetColor(40, 40, 48, int(200 * alphaScale));
            detail::drawOrientedBox(e, forward, right, up, geom.engineHalfSize);
        } else {
            ofSetColor(40, 40, 48, int(255 * alphaScale));
            detail::drawOrientedBox(e, forward, right, up, geom.engineHalfSize);
            ofSetColor(220, 140, 40, int(255 * alphaScale));
            detail::drawOrientedBox(e + topOff, forward, right, up, geom.engineTopHalfSize);
        }
    }

    ofNoFill();
    ofSetColor(255, 255, 255, int(120 * alphaScale));
    ofSetSphereResolution(glm::clamp(geom.colliderSphereSlices, 4, 64));
    ofDrawSphere(pos(vb.center), geom.centerMarkerRadius);

    if (opts.showColliders)
        drawVehicleColliders(reg, car.vehicleBody, geom, alphaScale);
}

inline void drawCar(entt::registry& reg,
                    const car_profile_component& car,
                    float alphaScale)
{
    drawCar(reg, car, CarDrawOptions { alphaScale });
}

inline pbd::VehicleConfig vehicleConfigOnTerrain(const glm::vec3& spawnOrigin,
                                                 pbd::VehicleConfig cfg,
                                                 const car_terrain_settings& terrain)
{
    cfg.origin = spawnOrigin;
    if (terrain.enabled)
        cfg.chassisLift = vehicleHubHeightAt(spawnOrigin, cfg, terrain) - spawnOrigin.y;
    return cfg;
}

inline entt::entity spawnCarRoot(entt::registry& reg,
                                 const std::string& name,
                                 const glm::vec3& spawnOrigin,
                                 ofColor color,
                                 pbd::VehicleConfig cfg,
                                 const car_terrain_settings& terrain)
{
    cfg = vehicleConfigOnTerrain(spawnOrigin, cfg, terrain);

    auto root = reg.create();
    reg.emplace<ecs::named_entity>(root, name);
    reg.emplace<ecs::Relationship>(root);
    reg.emplace<ecs::LocalTransform>(root, ecs::LocalTransform{
        .position = spawnOrigin + glm::vec3(0.f, cfg.chassisLift, 0.f),
    });
    reg.emplace<ecs::GlobalTransform>(root);

    reg.emplace<ecs::tag_component>(root, std::string("car"));
    reg.emplace<ecs::selectable_component>(root, true);

    auto& prof = reg.emplace<car_profile_component>(root);
    prof.name        = name;
    prof.color       = color;
    prof.spawnOrigin = spawnOrigin;
    prof.physicsCfg  = cfg;

    prof.tires.gripFriction = prof.physicsCfg.wheelFriction;
    prof.vehicleBody = pbd::makeVehicle(reg, prof.physicsCfg);
    return root;
}

inline void respawnCar(entt::registry& reg,
                       entt::entity root,
                       const car_terrain_settings& terrain)
{
    if (!reg.valid(root) || !reg.all_of<car_profile_component>(root)) return;
    auto& prof = reg.get<car_profile_component>(root);
    if (reg.valid(prof.vehicleBody))
        pbd::destroyBody(reg, prof.vehicleBody);
    prof.physicsCfg = vehicleConfigOnTerrain(prof.spawnOrigin, prof.physicsCfg, terrain);
    prof.vehicleBody = pbd::makeVehicle(reg, prof.physicsCfg);
    prof.wheelRoll = { 0.f, 0.f, 0.f, 0.f };
    prof.odometerFront = 0.f;
    prof.odometerRear  = 0.f;
    prof.frontSteerYaw = 0.f;
}

} // namespace car_physics
