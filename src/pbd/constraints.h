#pragma once

// ============================================================================
// pbd/constraints.h — inline XPBD constraint + contact solvers
// ============================================================================
// Implements the constraint update rule from:
//   Macklin, Müller, Chentanez — "XPBD: Position-Based Simulation of
//   Compliant Constrained Dynamics", MIG 2016.
//   https://doi.org/10.1145/2994258.2994272
//
// All functions operate on pbd::particle::position (the predicted position x*)
// and apply delta corrections directly.  Velocities are updated by the solver
// at the end of each substep via  v = (x - x_prev) / dt.
//
// Compliance formula:  α̃ = compliance / dt²
// Correction:          Δx = -C / (w + α̃) * ∇C / |∇C|²
// ============================================================================

#include "components.h"
#include <entt/entity/registry.hpp>
#include <glm/gtx/norm.hpp>
#include <cmath>
#include <algorithm>

namespace pbd {

// ============================================================================
// Distance constraint
// ============================================================================

inline void solve_distance(entt::registry& reg,
                            const distance_constraint& c,
                            float substep_dt)
{
    auto* pa = reg.try_get<particle>(c.a);
    auto* pb = reg.try_get<particle>(c.b);
    if (!pa || !pb) return;

    glm::vec3 diff = pb->position - pa->position;
    float dist = glm::length(diff);
    if (dist < 1e-9f) return;

    float C = dist - c.rest_len;
    float w = pa->inv_mass + pb->inv_mass;
    if (w < 1e-9f) return;

    float alpha  = c.compliance / (substep_dt * substep_dt);
    float lambda = -C / (w + alpha);
    glm::vec3 n  = diff / dist;

    pa->position -= n * (lambda * pa->inv_mass);
    pb->position += n * (lambda * pb->inv_mass);
}

// ============================================================================
// Volume constraint (tetrahedral)
// ============================================================================

inline void solve_volume(entt::registry& reg,
                          const volume_constraint& c,
                          float substep_dt)
{
    auto* p0 = reg.try_get<particle>(c.verts[0]);
    auto* p1 = reg.try_get<particle>(c.verts[1]);
    auto* p2 = reg.try_get<particle>(c.verts[2]);
    auto* p3 = reg.try_get<particle>(c.verts[3]);
    if (!p0 || !p1 || !p2 || !p3) return;

    glm::vec3 d1 = p1->position - p0->position;
    glm::vec3 d2 = p2->position - p0->position;
    glm::vec3 d3 = p3->position - p0->position;

    float vol = glm::dot(d1, glm::cross(d2, d3)) / 6.0f;
    float C   = vol - c.rest_vol;

    glm::vec3 g1 = glm::cross(d2, d3) / 6.0f;
    glm::vec3 g2 = glm::cross(d3, d1) / 6.0f;
    glm::vec3 g3 = glm::cross(d1, d2) / 6.0f;
    glm::vec3 g0 = -(g1 + g2 + g3);

    float w = p0->inv_mass * glm::dot(g0, g0)
            + p1->inv_mass * glm::dot(g1, g1)
            + p2->inv_mass * glm::dot(g2, g2)
            + p3->inv_mass * glm::dot(g3, g3);
    if (w < 1e-9f) return;

    float alpha  = c.compliance / (substep_dt * substep_dt);
    float lambda = -C / (w + alpha);

    p0->position += g0 * (lambda * p0->inv_mass);
    p1->position += g1 * (lambda * p1->inv_mass);
    p2->position += g2 * (lambda * p2->inv_mass);
    p3->position += g3 * (lambda * p3->inv_mass);
}

// ============================================================================
// Static contact solvers  (one-sided: only the cloth/rope particle moves)
// ============================================================================

// radius > 0 keeps a sphere particle's surface on the plane, not its centre.
inline void solve_plane_contact(particle& p,
                                 const plane_collider& plane,
                                 float radius = 0.f)
{
    float dist = glm::dot(p.position, plane.normal) - plane.offset - radius;
    if (dist >= 0.f) return;

    p.position -= plane.normal * dist;

    float vn = glm::dot(p.velocity, plane.normal);
    if (vn < 0.f) {
        p.velocity -= (1.f + plane.restitution) * vn * plane.normal;
        glm::vec3 vt = p.velocity - glm::dot(p.velocity, plane.normal) * plane.normal;
        p.velocity  -= vt * std::min(plane.friction, 1.f);
    }
}

inline void solve_sphere_contact_static(particle& p,
                                         const glm::vec3& center,
                                         const sphere_collider& sph)
{
    glm::vec3 diff = p.position - center;
    float dist = glm::length(diff);
    if (dist >= sph.radius || dist < 1e-9f) return;

    glm::vec3 n = diff / dist;
    p.position  = center + n * sph.radius;

    float vn = glm::dot(p.velocity, n);
    if (vn < 0.f) {
        p.velocity -= (1.f + sph.restitution) * vn * n;
        glm::vec3 vt = p.velocity - glm::dot(p.velocity, n) * n;
        p.velocity  -= vt * std::min(sph.friction, 1.f);
    }
}

inline void solve_box_contact(particle& p,
                               const glm::vec3& center,
                               const glm::quat& orient,
                               const box_collider& box)
{
    glm::quat inv_q = glm::inverse(orient);
    glm::vec3 local = inv_q * (p.position - center);
    const glm::vec3& he = box.half_extents;

    if (std::abs(local.x) > he.x || std::abs(local.y) > he.y || std::abs(local.z) > he.z)
        return;

    float dx = he.x - std::abs(local.x);
    float dy = he.y - std::abs(local.y);
    float dz = he.z - std::abs(local.z);

    glm::vec3 n_local;
    float pen;
    if (dx < dy && dx < dz) {
        pen = dx; n_local = { local.x > 0.f ? 1.f : -1.f, 0.f, 0.f };
    } else if (dy < dz) {
        pen = dy; n_local = { 0.f, local.y > 0.f ? 1.f : -1.f, 0.f };
    } else {
        pen = dz; n_local = { 0.f, 0.f, local.z > 0.f ? 1.f : -1.f };
    }

    glm::vec3 n = orient * n_local;
    p.position += n * pen;

    float vn = glm::dot(p.velocity, n);
    if (vn < 0.f) {
        p.velocity -= (1.f + box.restitution) * vn * n;
        glm::vec3 vt = p.velocity - glm::dot(p.velocity, n) * n;
        p.velocity  -= vt * std::min(box.friction, 1.f);
    }
}

// ============================================================================
// Two-body contact solver  (dynamic sphere ↔ any particle)
// ============================================================================
// pa  = cloth/rope/soft particle being tested
// pb  = center particle of the dynamic sphere
// combined_radius = sphere radius (or ra + rb for sphere-sphere)

inline void solve_sphere_contact_two_body(particle& pa,
                                           particle& pb,
                                           float combined_radius,
                                           float restitution = 0.4f,
                                           float friction    = 0.2f)
{
    glm::vec3 diff  = pa.position - pb.position;
    float     dist2 = glm::dot(diff, diff);
    float     r2    = combined_radius * combined_radius;
    if (dist2 >= r2 || dist2 < 1e-18f) return;

    float     dist   = std::sqrt(dist2);
    glm::vec3 n      = diff / dist;
    float     pen    = combined_radius - dist;
    float     w      = pa.inv_mass + pb.inv_mass;
    if (w < 1e-9f) return;

    // Position correction
    float lambda = pen / w;
    pa.position += n * (lambda * pa.inv_mass);
    pb.position -= n * (lambda * pb.inv_mass);

    // Velocity impulse
    glm::vec3 v_rel = pa.velocity - pb.velocity;
    float     v_n   = glm::dot(v_rel, n);
    if (v_n < 0.f) {
        float j = -(1.f + restitution) * v_n / w;
        pa.velocity += n * (j * pa.inv_mass);
        pb.velocity -= n * (j * pb.inv_mass);

        // Friction on tangential component
        glm::vec3 v_t     = v_rel - v_n * n;
        float     v_t_len = glm::length(v_t);
        if (v_t_len > 1e-6f) {
            float j_t = std::min(friction * std::abs(j), v_t_len);
            glm::vec3 t  = v_t / v_t_len;
            pa.velocity -= t * (j_t * pa.inv_mass);
            pb.velocity += t * (j_t * pb.inv_mass);
        }
    }
}

} // namespace pbd
