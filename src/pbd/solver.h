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
#include <cmath>     // std::isfinite

namespace pbd {

struct SolverConfig {
    glm::vec3 gravity   { 0.f, -9.81f, 0.f };
    int       substeps  = 12;
    float     damping   = 0.9995f;   // velocity multiplier per substep
};

class XPBDSolver {
public:
    SolverConfig config;

    void update(entt::registry& reg, float dt) {
        if (dt < 1e-6f) return;   // skip zero-duration frames (first-frame fluke)
        float sdt = dt / float(config.substeps);

        // Collect any wind force entity once per frame
        glm::vec3 wind { 0.f };
        reg.view<wind_force>().each([&](const wind_force& wf) {
            wind += wf.direction * wf.strength;
        });

        for (int s = 0; s < config.substeps; ++s) {
            predict(reg, sdt, wind);
            resolve_collisions(reg);
            solve_constraints(reg, sdt);
            update_velocities(reg, sdt);
        }
    }

private:
    // ------------------------------------------------------------------
    void predict(entt::registry& reg, float dt, const glm::vec3& wind) {
        reg.view<particle>().each([&](auto e, particle& p) {
            if (p.inv_mass < 1e-9f) return;
            if (reg.all_of<kinematic_tag>(e)) return;

            p.prev_position  = p.position;
            p.velocity      += config.gravity * dt;
            p.velocity      += wind * (p.inv_mass * dt);
            p.velocity      *= config.damping;
            p.position      += p.velocity * dt;
        });
    }

    // ------------------------------------------------------------------
    void solve_constraints(entt::registry& reg, float sdt) {
        reg.view<distance_constraint>().each([&](const distance_constraint& c) {
            solve_distance(reg, c, sdt);
        });
        reg.view<volume_constraint>().each([&](const volume_constraint& c) {
            solve_volume(reg, c, sdt);
        });
        // bend_constraint entities (if any were added manually):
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

            float alpha  = c.compliance / (sdt * sdt);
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
