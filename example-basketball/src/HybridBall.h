#pragma once

// Hybrid basketball ball — Bullet rigid body + kinematic PBD mirror for net/rim CCD.
// Requires ofxBullet + ofxBulletKit in addons.make.

#include "ofxPBD.h"
#include "ofxBulletKit.h"

namespace hybrid_ball {

inline entt::entity makePbdMirror(entt::registry& reg,
                                   const glm::vec3& position,
                                   float radius,
                                   float restitution,
                                   float friction,
                                   uint16_t layer,
                                   uint16_t mask)
{
    auto e = pbd::makeDynamicSphere(reg, position, radius, 0.f);
    reg.emplace<pbd::kinematic_tag>(e);

    auto& sc         = reg.get<pbd::sphere_collider>(e);
    sc.restitution   = restitution;
    sc.friction      = friction;
    reg.emplace_or_replace<pbd::collision_filter>(e, pbd::collision_filter{ layer, mask });

    return e;
}

inline void syncMirrorFromBullet(entt::registry& reg,
                                  entt::entity pbdEntity,
                                  entt::entity bulletEntity)
{
    if (!reg.valid(pbdEntity) || !reg.valid(bulletEntity)) return;
    auto* p  = reg.try_get<pbd::particle>(pbdEntity);
    auto* bt = reg.try_get<bullet_ecs::sync_transform>(bulletEntity);
    if (!p || !bt) return;

    p->position      = bt->position;
    p->prev_position = bt->position;
    p->velocity      = bt->velocity;

    if (auto* sp = reg.try_get<pbd::spin>(pbdEntity)) {
        sp->angular_vel = bt->angular_velocity;
        sp->orientation = bt->rotation;
    }
}

} // namespace hybrid_ball
