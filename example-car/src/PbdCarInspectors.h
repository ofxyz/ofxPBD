#pragma once



#include "ComponentInspector.h"

#include "entity_inspector.h"

#include "CarKitComponents.h"

#include "CarPhysics.h"

#include "pbd/components.h"

#include "imgui.h"

#include <entt/entity/registry.hpp>
#include <entt/core/utility.hpp>



namespace car_inspector {

inline const car_terrain_settings* s_terrainCtx = nullptr;

inline void setTerrainContext(const car_terrain_settings* terrain) { s_terrainCtx = terrain; }

inline const car_terrain_settings& terrainForRespawn()
{
    static const car_terrain_settings flat;
    return s_terrainCtx ? *s_terrainCtx : flat;
}

inline const char* driveModeLabel(CarDriveMode m) {

    switch (m) {

        case CarDriveMode::FWD: return "2WD Front (FWD)";

        case CarDriveMode::RWD: return "2WD Rear (RWD)";

        default:              return "4WD (AWD)";

    }

}



inline bool drawCarGeometryOnly(car_geometry_settings& geom)

{

    inspector::ComponentInspector ci("Draw / mesh###car.geom.draw");

    ci.addProperty("Wheel ring segments", &geom.wheelRingSegments, 6, 64, 1);

    ci.addProperty("Wheel barrel rings", &geom.wheelBarrelRings, 1, 12, 1);

    ci.addProperty("Wheel spokes", &geom.wheelSpokeCount, 3, 16, 1);

    ci.addProperty("Tire width scale", &geom.wheelLengthScale, 0.2f, 1.2f, 0.02f);

    ci.addProperty("Wire width mult", &geom.wheelWidthScale, 0.2f, 2.f, 0.05f);

    ci.addProperty("Tire radial segs", &geom.cylinderRadialSegs, 6, 48, 1);

    ci.addProperty("Tire barrel segs", &geom.cylinderBarrelSegs, 2, 24, 1);

    ci.addProperty("Collider slices", &geom.colliderSphereSlices, 4, 64, 1);

    ci.addProperty("Frame line width", &geom.frameLineWidth, 0.5f, 6.f, 0.1f);

    ci.addProperty("Center marker R", &geom.centerMarkerRadius, 0.02f, 0.4f, 0.01f);

    ci.addProperty("Engine half size", &geom.engineHalfSize, 0.05f, 1.5f, 0.01f);

    ci.addProperty("Engine top half", &geom.engineTopHalfSize, 0.05f, 1.f, 0.01f);

    ci.addProperty("Engine top offset", &geom.engineTopOffset, -1.f, 1.f, 0.01f);

    return ci.draw();

}



inline bool drawMotorPlacement(pbd::VehicleConfig& cfg,
                               entt::registry& reg,
                               car_profile_component& car)
{
    bool changed = false;
    ImGui::PushID("car.motor");

    if (ImGui::CollapsingHeader("Motor placement###car.motor.hdr", ImGuiTreeNodeFlags_DefaultOpen)) {
        inspector::ComponentInspector ci("Engine block###car.motor.block");
        ci.addProperty("Mass (kg)", &cfg.engineMass, 20.f, 400.f, 1.f);
        ci.addProperty("Forward (+ front)", &cfg.engineLocalOffset.z, -1.4f, 1.4f, 0.02f);
        ci.addProperty("Lateral (+ right)", &cfg.engineLocalOffset.x, -1.f, 1.f, 0.02f);
        ci.addProperty("Height (+ up)", &cfg.engineLocalOffset.y, -0.6f, 0.4f, 0.01f);
        ci.addProperty("Collider radius", &cfg.engineColliderRadius, 0.1f, 0.8f, 0.01f);
        changed |= ci.draw();
        ImGui::TextDisabled("+Z forward / -Z rear from chassis center (live)");
    }

    ImGui::PopID();

    if (changed)
        car_physics::syncEngineFromConfig(reg, car);

    return changed;
}

inline bool drawDriveAndTires(car_profile_component& car,

                             entt::registry& reg,

                             bool syncColliders)

{

    bool changed = false;

    ImGui::PushID("car.drive.tires");



    if (ImGui::CollapsingHeader("Drive & tires###car.drive.hdr", ImGuiTreeNodeFlags_DefaultOpen)) {

        int mode = static_cast<int>(car.driveMode);

        if (ImGui::Combo("Drive layout###car.drive.mode", &mode, "2WD Front (FWD)\0 2WD Rear (RWD)\0 4WD (AWD)\0\0"))

            changed = true;

        car.driveMode = static_cast<CarDriveMode>(glm::clamp(mode, 0, 2));

        inspector::ComponentInspector driveCi("Acceleration###car.drive.accel");
        driveCi.addProperty("Drive accel", &car.drive.driveAccel, 5.f, 120.f, 0.5f);
        driveCi.addProperty("Steer accel", &car.drive.steerAccel, 2.f, 40.f, 0.5f);
        driveCi.addProperty("Brake factor", &car.drive.brakeFactor, 0.f, 30.f, 0.5f);
        driveCi.addProperty("Engine boost", &car.drive.engineBoost, 0.f, 2.f, 0.02f);
        changed |= driveCi.draw();
        ImGui::TextDisabled("W/S = throttle, A/D = steer, Space = brake");
        ImGui::TextDisabled("Drive accel is the main speed response knob");

        inspector::ComponentInspector ci("Tires###car.tires");

        ci.addProperty("Grip friction", &car.tires.gripFriction, 0.f, 2.5f, 0.02f);

        ci.addProperty("Drift ease", &car.tires.driftEase, 0.f, 1.f, 0.02f);

        ci.addProperty("Slip angle start", &car.tires.slipAngleStart, 0.05f, 1.2f, 0.01f);

        ci.addProperty("AWD rear bias", &car.tires.awdRearBias, 0.f, 1.f, 0.02f);

        changed |= ci.draw();

        ImGui::TextDisabled("Drift ease: lateral slip when cornering hard");

    }



    ImGui::PopID();



    if (syncColliders && changed)

        car_physics::syncVehicleColliderRadii(reg, car);



    return changed;

}



inline bool drawVehiclePhysics(pbd::VehicleConfig& cfg,

                              entt::registry& reg,

                              car_profile_component& car)

{

    bool changed = false;

    ImGui::PushID("car.physics.layout");



    if (ImGui::CollapsingHeader("Chassis layout###car.phys.hdr", ImGuiTreeNodeFlags_DefaultOpen)) {

        inspector::ComponentInspector ci("Layout###car.phys.layout");

        ci.addProperty("Track", &cfg.track, 0.8f, 3.5f, 0.01f);

        ci.addProperty("Wheelbase", &cfg.wheelbase, 1.2f, 4.f, 0.01f);

        ci.addProperty("Chassis lift", &cfg.chassisLift, 0.2f, 1.2f, 0.01f);

        ci.addProperty("Suspension rest", &cfg.suspensionRest, 0.1f, 0.6f, 0.005f);

        ci.addProperty("Susp. compliance", &cfg.suspensionCompliance, 1e-6f, 0.01f, 0.0001f);

        ci.addProperty("Frame compliance", &cfg.frameCompliance, 1e-12f, 1e-4f, 1e-10f);

        ci.addProperty("Wheel radius", &cfg.wheelRadius, 0.15f, 0.6f, 0.01f);

        ci.addProperty("Corner inv mass", &cfg.chassisInvMass, 0.02f, 0.5f, 0.005f);

        ci.addProperty("Center inv mass", &cfg.centerInvMass, 0.02f, 0.5f, 0.005f);

        ci.addProperty("Wheel restitution", &cfg.wheelRestitution, 0.f, 1.f, 0.02f);

        ci.addProperty("Hub collider R", &cfg.hubColliderRadius, 0.05f, 0.5f, 0.01f);

        ci.addProperty("Body collider R", &cfg.chassisColliderRadius, 0.2f, 1.2f, 0.01f);

        changed |= ci.draw();

        ImGui::TextDisabled("Track / wheelbase / suspension: Respawn");

    }



    ImGui::PopID();



    if (changed)

        car_physics::syncVehicleColliderRadii(reg, car);



    return changed;

}



inline bool drawCarProfile(entt::registry& reg, entt::entity root, car_profile_component& car) {

    ImGui::PushID(static_cast<int>(entt::to_integral(root)));



    inspector::ComponentInspector ci("Car profile###car.profile");

    ci.addProperty("Name", &car.name);

    ci.addProperty("Color", &car.color);

    ci.addProperty("Spawn", &car.spawnOrigin, -40.f, 40.f, 0.5f);

    ci.addProperty("Throttle", &car.throttle, -1.f, 1.f, 0.02f);

    ci.addProperty("Steer", &car.steer, -1.f, 1.f, 0.02f);

    ci.addProperty("Brake", &car.brake, 0.f, 1.f, 0.02f);

    bool changed = ci.draw();



    changed |= drawMotorPlacement(car.physicsCfg, reg, car);
    changed |= drawDriveAndTires(car, reg, true);
    changed |= drawCarGeometryOnly(car.geometry);
    changed |= drawVehiclePhysics(car.physicsCfg, reg, car);



    if (ImGui::Button("Respawn vehicle physics###car.respawn"))
        car_physics::respawnCar(reg, root, terrainForRespawn());



    ImGui::PopID();

    return changed;

}



inline bool drawCarGeometryPanel(entt::registry& reg, entt::entity carRoot) {

    if (!reg.valid(carRoot) || !reg.all_of<car_profile_component>(carRoot)) {

        ImGui::TextDisabled("Select a car in Scene (CTRL+E)");

        ImGui::TextDisabled("or set a drive target (1–3).");

        return false;

    }



    auto& car = reg.get<car_profile_component>(carRoot);

    ImGui::PushID(static_cast<int>(entt::to_integral(carRoot)));



    ImGui::Text("Car: %s", car.name.c_str());

    ImGui::Text("Drive: %s", driveModeLabel(car.driveMode));

    ImGui::Separator();



    bool changed = drawCarGeometryOnly(car.geometry);
    changed |= drawMotorPlacement(car.physicsCfg, reg, car);
    changed |= drawDriveAndTires(car, reg, true);



    if (ImGui::Button("Respawn vehicle physics###car.geom.respawn"))
        car_physics::respawnCar(reg, carRoot, terrainForRespawn());



    ImGui::PopID();

    return changed;

}



inline bool drawParticle(pbd::particle& p) {

    inspector::ComponentInspector ci("pbd::particle###pbd.particle");

    ci.addProperty("Position", &p.position, -50.f, 50.f, 0.05f);

    ci.addProperty("Velocity", &p.velocity, -40.f, 40.f, 0.1f);

    ci.addProperty("Inv mass", &p.inv_mass, 0.f, 2.f, 0.01f);

    ci.addProperty("Body id", &p.body_id, -1, 9999, 1);

    return ci.draw();

}



inline bool inspectExtra(entt::registry& reg, entt::entity entity) {

    bool changed = false;



    if (reg.all_of<car_profile_component>(entity))

        changed |= drawCarProfile(reg, entity, reg.get<car_profile_component>(entity));



    if (reg.all_of<pbd::particle>(entity))

        changed |= drawParticle(reg.get<pbd::particle>(entity));



    if (reg.all_of<pbd::sphere_collider>(entity)) {

        auto& sc = reg.get<pbd::sphere_collider>(entity);

        inspector::ComponentInspector ci("pbd::sphere_collider###pbd.sphere");

        ci.addProperty("Radius", &sc.radius, 0.01f, 2.f, 0.01f);

        ci.addProperty("Friction", &sc.friction, 0.f, 2.f, 0.02f);

        ci.addProperty("Restitution", &sc.restitution, 0.f, 2.f, 0.02f);

        ci.addProperty("Static", &sc.is_static);

        changed |= ci.draw();

    }



    if (reg.all_of<pbd::fixed_constraint>(entity)) {

        auto& fc = reg.get<pbd::fixed_constraint>(entity);

        inspector::ComponentInspector ci("pbd::fixed_constraint###pbd.fixed");

        ci.addProperty("Rest offset", &fc.rest_offset, -3.f, 3.f, 0.02f);

        ci.addProperty("Compliance", &fc.compliance, 0.f, 0.01f, 0.0001f);

        changed |= ci.draw();

    }



    return changed;

}



inline void registerPbdInspectorHook() {

    inspector::setExtraEntityInspector([](entt::registry& reg, entt::entity e) {

        return inspectExtra(reg, e);

    });

}



} // namespace car_inspector


