#pragma once

// ============================================================================
// pbd/solver.h — main XPBD substep solver
// ============================================================================
// Follows Macklin et al. "XPBD: Position-Based Simulation of Compliant
// Constrained Dynamics" (2016).
//
// Each call to XPBDSolver::update(registry, dt):
//   for each substep:
//     1. predict     — x* = x + v*dt + f_ext*dt²   (gravity + wind)
//     2. collide     — broadphase generates + resolves contacts
//     3. constraints — solve distance, volume, bend constraint entities
//     4. velocities  — v = (x* - x_prev) / dt
// ============================================================================

#include "components.h"
#include "constraints.h"
#include "broadphase.h"
#include <entt/entity/registry.hpp>
#include <algorithm>
#include <cmath>     // std::isfinite
#include <functional>

namespace pbd {

struct SolverConfig {
    glm::vec3 gravity   { 0.f, -9.81f, 0.f };
    int       substeps  = 12;
    float     damping   = 0.9995f;   // velocity multiplier per substep
    bool      enable_ccd      = true;    // swept-sphere CCD before discrete contacts
    float     ccd_skin        = 1e-4f;   // separation after CCD placement
    float     ccd_point_radius= 0.04f;   // probe radius for particles without sphere_collider
    bool      enable_cloth_self_collision = true;
    float     cloth_self_collision_scale  = 0.4f;  // min separation = spacing × scale
    // Optional hooks each substep.
    std::function<void(entt::registry&, float)> afterCollision;
    std::function<void(entt::registry&, float)> afterConstraints;
};

class XPBDSolver {
public:
    SolverConfig config;

    void update(entt::registry& reg, float dt) {
        if (dt < 1e-6f) return;   // skip zero-duration frames (first-frame fluke)
        const int substeps = std::max(config.substeps, 1);
        float sdt = dt / float(substeps);

        // Collect global force components once per frame.
        glm::vec3 gravity = config.gravity;
        reg.view<gravity_override>().each([&](const gravity_override& go) {
            gravity = go.gravity;
        });
        glm::vec3 wind { 0.f };
        reg.view<wind_force>().each([&](const wind_force& wf) {
            wind += wf.direction * wf.strength;
        });

        for (int s = 0; s < substeps; ++s) {
            predict(reg, sdt, gravity, wind);
            resolve_collisions(reg, sdt, config.enable_ccd, config.ccd_skin, config.ccd_point_radius,
                config.enable_cloth_self_collision, config.cloth_self_collision_scale, true, true);
            resolve_collisions(reg, sdt, false, config.ccd_skin, config.ccd_point_radius,
                config.enable_cloth_self_collision, config.cloth_self_collision_scale, false, false);
            if (config.afterCollision)
                config.afterCollision(reg, sdt);
            // Two passes reduce jitter on stiff assemblies.
            solve_constraints(reg, dt);
            solve_constraints(reg, dt);
            if (config.afterConstraints)
                config.afterConstraints(reg, sdt);
            // Constraints can re-penetrate contacts — resolve again.
            // Static/discrete cleanup only — deformable contacts once per substep avoids
            // constraint ↔ ball coupling jitter and balls sticking to cloth.
            resolve_collisions(reg, sdt, false, config.ccd_skin, config.ccd_point_radius,
                config.enable_cloth_self_collision, config.cloth_self_collision_scale, false, false);
            update_velocities(reg, sdt);
        }
    }

private:
    // ------------------------------------------------------------------
    void predict(entt::registry& reg,
                 float dt,
                 const glm::vec3& gravity,
                 const glm::vec3& wind) {
        reg.view<particle>().each([&](auto e, particle& p) {
            if (p.inv_mass < 1e-9f) return;
            if (reg.all_of<kinematic_tag>(e)) return;

            p.prev_position  = p.position;
            p.velocity      += gravity * dt;
            p.velocity      += wind * (p.inv_mass * dt);

            // Magnus must affect velocity before position prediction. Applying it
            // afterwards is lost when update_velocities() reconstructs velocity.
            if (auto* sp = reg.try_get<spin>(e)) {
                const float angular_speed = glm::length(sp->angular_vel);
                if (angular_speed > 1e-4f && sp->magnus_scale > 1e-8f)
                    p.velocity += glm::cross(sp->angular_vel, p.velocity)
                                * sp->magnus_scale * dt;
            }

            p.velocity      *= config.damping;
            p.position      += p.velocity * dt;
        });

        // Optional spin orientation integration.
        reg.view<particle, spin>().each([&](auto e, particle& p, spin& sp) {
            if (p.inv_mass < 1e-9f) return;
            if (reg.all_of<kinematic_tag>(e)) return;

            float spd = glm::length(sp.angular_vel);
            // Integrate orientation: rotate by ω * dt each substep
            if (spd > 1e-6f) {
                glm::vec3 axis = sp.angular_vel / spd;
                sp.orientation = glm::normalize(
                    glm::angleAxis(spd * dt, axis) * sp.orientation);
            }

            sp.angular_vel *= sp.ang_damping;
        });
    }

    // ------------------------------------------------------------------
    void solve_constraints(entt::registry& reg, float frame_dt) {
        reg.view<distance_constraint>().each([&](const distance_constraint& c) {
            solve_distance(reg, c, frame_dt);
        });
        reg.view<volume_constraint>().each([&](const volume_constraint& c) {
            solve_volume(reg, c, frame_dt);
        });
        // Weld constraints.
        reg.view<fixed_constraint>().each([&](const fixed_constraint& c) {
            solve_fixed(reg, c, frame_dt);
        });
        reg.view<hinge_constraint>().each([&](const hinge_constraint& c) {
            solve_hinge(reg, c, frame_dt);
        });
        reg.view<bend_constraint>().each([&](const bend_constraint& c) {
            auto* pa = reg.try_get<particle>(c.a);
            auto* pb = reg.try_get<particle>(c.b);
            auto* pc = reg.try_get<particle>(c.c);
            auto* pd = reg.try_get<particle>(c.d);
            if (!pa || !pb || !pc || !pd) return;

            glm::vec3 n1 = glm::cross(pb->position - pa->position, pc->position - pa->position);
            glm::vec3 n2 = glm::cross(pb->position - pa->position, pd->position - pa->position);
            float l1 = glm::length(n1), l2 = glm::length(n2);
            if (l1 < 1e-9f || l2 < 1e-9f) return;
            n1 /= l1; n2 /= l2;

            float dot   = glm::clamp(glm::dot(n1, n2), -1.f, 1.f);
            float angle = std::acos(dot);
            float C     = angle - c.rest_angle;
            float w     = pa->inv_mass + pb->inv_mass + pc->inv_mass + pd->inv_mass;
            if (w < 1e-9f) return;

            float alpha  = c.compliance / (frame_dt * frame_dt);
            float lambda = -C / (w + alpha);
            glm::vec3 corr = lambda * (n1 + n2) * 0.25f;
            pa->position += corr * pa->inv_mass;
            pb->position += corr * pb->inv_mass;
            pc->position -= corr * pc->inv_mass;
            pd->position -= corr * pd->inv_mass;
        });
    }

    // ------------------------------------------------------------------
    void update_velocities(entt::registry& reg, float dt) {
        float inv_dt = 1.0f / dt;
        reg.view<particle>().each([&](auto e, particle& p) {
            if (p.inv_mass < 1e-9f) return;
            if (reg.all_of<kinematic_tag>(e)) return;

            p.velocity = (p.position - p.prev_position) * inv_dt;

            // Guard against NaN/Inf (numerical blow-up): snap particle back.
            if (!std::isfinite(p.velocity.x) || !std::isfinite(p.velocity.y) ||
                !std::isfinite(p.velocity.z)) {
                p.position = p.prev_position;
                p.velocity = {};
            }
        });
    }
};

} // namespace pbd
