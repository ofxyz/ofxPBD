#pragma once

// Hoop + backboard assembly for example-basketball.
// Not part of the core ofxPBD API — include explicitly when building this scene.

#include "ofxPBD.h"

namespace pbd {

struct HoopFrameConfig {
    glm::vec3 board_center_offset { 0.f };
    glm::vec3 board_half_extents  { 1.2f, 0.85f, 0.05f };
    float     board_friction      = 0.6f;
    float     board_restitution   = 0.3f;
    float     rim_major_radius    = 0.55f;
    float     rim_minor_radius    = 0.055f;
    float     rim_friction        = 0.3f;
    float     rim_restitution     = 0.7f;
    float     weld_compliance     = 0.f;
    float     mount_inv_mass      = 0.05f;
    float     rim_inv_mass        = 0.02f;
};

inline entt::entity makeHoopFrame(entt::registry& reg,
                                   entt::entity pole_tip,
                                   const glm::vec3& mount_pos,
                                   const glm::vec3& rim_pos,
                                   const HoopFrameConfig& cfg = {})
{
    int bid = detail::next_body_id();
    auto body = reg.create();
    auto& hb  = reg.emplace<hoop_body>(body);

    hb.mount_particle = make_particle(reg, mount_pos, cfg.mount_inv_mass, bid);
    hb.rim_particle   = make_particle(reg, rim_pos, cfg.rim_inv_mass, bid);

    glm::vec3 tip_mount = mount_pos;
    if (auto* tip = reg.try_get<particle>(pole_tip))
        tip_mount = tip->position;

    auto f1 = makeFixedConstraint(reg, pole_tip, hb.mount_particle,
        mount_pos - tip_mount, cfg.weld_compliance);
    auto f2 = makeFixedConstraint(reg, hb.mount_particle, hb.rim_particle,
        rim_pos - mount_pos, cfg.weld_compliance);
    hb.constraints = { f1, f2 };

    hb.backboard = makeStaticBox(reg,
        mount_pos + cfg.board_center_offset,
        cfg.board_half_extents,
        glm::quat(1.f, 0.f, 0.f, 0.f),
        cfg.board_friction, cfg.board_restitution);
    auto& fpb = reg.emplace<follows_particle>(hb.backboard);
    fpb.target       = hb.mount_particle;
    fpb.world_offset = cfg.board_center_offset;

    hb.rim_torus = makeTorusCollider(reg,
        rim_pos, cfg.rim_major_radius, cfg.rim_minor_radius,
        hb.rim_particle, { 0.f, 0.f, 0.f },
        cfg.rim_friction, cfg.rim_restitution);

    return body;
}

} // namespace pbd
