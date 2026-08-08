#pragma once

// Vehicle assembly factory for example-car / example-flyingcarpet.
// Not part of the core ofxPBD API — include explicitly when building vehicle scenes.

#include "ofxPBD.h"

namespace pbd {

struct VehicleConfig {
    glm::vec3 origin               { 0.f, 0.f, 0.f };
    float     track                = 1.5f;
    float     wheelbase            = 2.4f;
    float     chassisLift          = 0.66f;
    float     suspensionRest       = 0.32f;
    float     suspensionCompliance = 2e-5f;
    float     frameCompliance      = 0.f;
    float     wheelRadius          = 0.34f;
    float     chassisInvMass       = 0.12f;
    float     centerInvMass        = 0.18f;
    float     engineMass           = 140.f;
    glm::vec3 engineLocalOffset    { 0.f, -0.1f, -0.55f };
    float     wheelFriction        = 1.2f;
    float     wheelRestitution     = 0.05f;
    float     hubColliderRadius    = 0.22f;
    float     chassisColliderRadius= 0.58f;
    float     engineColliderRadius = 0.38f;
};

inline entt::entity makeVehicle(entt::registry& reg, const VehicleConfig& cfg = {})
{
    int bid = detail::next_body_id();
    auto body = reg.create();
    auto& vb  = reg.emplace<vehicle_body>(body);

    const float hx = cfg.track * 0.5f;
    const float hz = cfg.wheelbase * 0.5f;
    const float hy = cfg.origin.y + cfg.chassisLift;

    auto hub_pos = [&](float sx, float sz) {
        return cfg.origin + glm::vec3(sx * hx, hy, sz * hz);
    };

    auto add_body_sphere = [&](entt::entity e, float radius) {
        auto& sc = reg.emplace<sphere_collider>(e);
        sc.radius      = radius;
        sc.is_static   = false;
        sc.friction    = cfg.wheelFriction;
        sc.restitution = cfg.wheelRestitution;
    };

    vb.fl_hub = make_particle(reg, hub_pos(-1.f,  1.f), cfg.chassisInvMass, bid);
    vb.fr_hub = make_particle(reg, hub_pos( 1.f,  1.f), cfg.chassisInvMass, bid);
    vb.rl_hub = make_particle(reg, hub_pos(-1.f, -1.f), cfg.chassisInvMass, bid);
    vb.rr_hub = make_particle(reg, hub_pos( 1.f, -1.f), cfg.chassisInvMass, bid);
    vb.center = make_particle(reg, cfg.origin + glm::vec3(0.f, hy, 0.f), cfg.centerInvMass, bid);
    add_body_sphere(vb.fl_hub, cfg.hubColliderRadius);
    add_body_sphere(vb.fr_hub, cfg.hubColliderRadius);
    add_body_sphere(vb.rl_hub, cfg.hubColliderRadius);
    add_body_sphere(vb.rr_hub, cfg.hubColliderRadius);
    add_body_sphere(vb.center, cfg.chassisColliderRadius);

    vb.frame_particles = { vb.fl_hub, vb.fr_hub, vb.rl_hub, vb.rr_hub, vb.center };

    glm::vec3 fwd0 { 0.f, 0.f, 1.f };
    glm::vec3 engWorld = reg.get<particle>(vb.center).position
        + fwd0 * cfg.engineLocalOffset.z
        + glm::vec3(1.f, 0.f, 0.f) * cfg.engineLocalOffset.x
        + glm::vec3(0.f, 1.f, 0.f) * cfg.engineLocalOffset.y;

    float engine_im = cfg.engineMass > 1e-3f ? 1.f / cfg.engineMass : 0.01f;
    vb.engine = make_particle(reg, engWorld, engine_im, bid);
    add_body_sphere(vb.engine, cfg.engineColliderRadius);

    auto add_dist = [&](entt::entity a, entt::entity b, float compliance) {
        const auto& pa = reg.get<particle>(a);
        const auto& pb = reg.get<particle>(b);
        auto ce = reg.create();
        auto& dc = reg.emplace<distance_constraint>(ce);
        dc.a = a; dc.b = b;
        dc.rest_len = glm::distance(pa.position, pb.position);
        dc.compliance = compliance;
        vb.constraints.push_back(ce);
    };

    const float stiff = cfg.frameCompliance;

    add_dist(vb.fl_hub, vb.fr_hub, stiff);
    add_dist(vb.rl_hub, vb.rr_hub, stiff);
    add_dist(vb.fl_hub, vb.rl_hub, stiff);
    add_dist(vb.fr_hub, vb.rr_hub, stiff);
    add_dist(vb.fl_hub, vb.rr_hub, stiff);
    add_dist(vb.fr_hub, vb.rl_hub, stiff);
    for (auto h : { vb.fl_hub, vb.fr_hub, vb.rl_hub, vb.rr_hub })
        add_dist(vb.center, h, stiff);

    vb.engine_weld = makeFixedConstraint(reg, vb.center, vb.engine,
        engWorld - reg.get<particle>(vb.center).position, 1e-9f);
    vb.constraints.push_back(vb.engine_weld);

    const glm::vec3 strutDown(0.f, -cfg.suspensionRest, 0.f);

    auto make_wheel = [&](entt::entity hub, entt::entity& out_susp) {
        glm::vec3 hubP = reg.get<particle>(hub).position;
        glm::vec3 wp   = hubP + strutDown;
        float w_im = cfg.chassisInvMass * 0.35f;
        auto w = make_particle(reg, wp, w_im, bid);
        auto& sc = reg.emplace<sphere_collider>(w);
        sc.radius      = cfg.wheelRadius;
        sc.is_static   = false;
        sc.friction    = cfg.wheelFriction;
        sc.restitution = cfg.wheelRestitution;
        // Soft strut only — a zero-compliance hub↔wheel distance fights the
        // suspension weld and shears wheels sideways when the chassis rolls.
        out_susp = makeFixedConstraint(reg, hub, w, strutDown, cfg.suspensionCompliance);
        vb.constraints.push_back(out_susp);
        return w;
    };

    vb.fl_wheel = make_wheel(vb.fl_hub, vb.fl_susp);
    vb.fr_wheel = make_wheel(vb.fr_hub, vb.fr_susp);
    vb.rl_wheel = make_wheel(vb.rl_hub, vb.rl_susp);
    vb.rr_wheel = make_wheel(vb.rr_hub, vb.rr_susp);

    // Soft track links (not rigid) — keep spacing without locking skew.
    add_dist(vb.fl_wheel, vb.fr_wheel, 2e-4f);
    add_dist(vb.rl_wheel, vb.rr_wheel, 2e-4f);

    return body;
}

} // namespace pbd
