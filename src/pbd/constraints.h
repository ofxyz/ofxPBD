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
// Compliance formula:  α̃ = compliance / frame_dt²  (frame_dt = full step, not substep)
// Using the frame dt keeps constraint stiffness stable when substeps change.
// Correction:          Δx = -C / (w + α̃) * ∇C / |∇C|²
// ============================================================================

#include "components.h"
#include <entt/entity/registry.hpp>
#include <glm/gtx/norm.hpp>
#include <cmath>
#include <algorithm>

namespace pbd {

// Velocity implied by the current substep integration (pos − prev) / dt.
// After CCD sync, this matches p.velocity; use for contact impulses.
inline glm::vec3 implied_velocity(const particle& p, float dt)
{
    if (dt < 1e-9f) return p.velocity;
    return (p.position - p.prev_position) / dt;
}

// CCD places the body on the surface + skin with no penetration; discrete
// contact must still apply bounce whenever the sphere is in this band.
inline float contact_band_slop(float radius)
{
    return std::max(2e-3f, radius * 0.01f);
}

// ============================================================================
// Distance constraint
// ============================================================================

inline void solve_distance(entt::registry& reg,
                            const distance_constraint& c,
                            float frame_dt)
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

    float alpha  = c.compliance / (frame_dt * frame_dt);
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
                          float frame_dt)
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

    float alpha  = c.compliance / (frame_dt * frame_dt);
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
// sdt  > 0 enables restitution/friction via prev_position encoding:
//   update_velocities() later computes v = (pos - prev) / dt, so we shift
//   prev_position instead of writing to velocity (which would be overwritten).
// extra_restitution/friction are max'd with the colliding sphere collider values.
inline void solve_plane_contact(particle& p,
                                 const plane_collider& plane,
                                 float radius            = 0.f,
                                 float sdt               = 0.f,
                                 float extra_restitution = 0.f,
                                 float extra_friction    = 0.f,
                                 spin* sp                = nullptr)
{
    const float slop = contact_band_slop(radius);
    float dist = glm::dot(p.position, plane.normal) - plane.offset - radius;
    if (dist > slop) return;

    if (dist < 0.f)
        p.position -= plane.normal * dist;

    if (sdt < 1e-9f) return;

    glm::vec3 v  = implied_velocity(p, sdt);
    float vn = glm::dot(v, plane.normal);
    float e = std::max(plane.restitution, extra_restitution);
    float f = std::min(std::max(plane.friction, extra_friction), 1.f);

    // Restitution only when moving into the surface.
    if (vn < 0.f)
        p.prev_position += (1.f + e) * vn * sdt * plane.normal;

    // Coulomb friction while in the contact band (resting or sliding).
    // Capped by μ·|v_n| on impact, or μ·g·dt when resting — avoids zeroing
    // tangential drive from a tiny gravity vn each substep when resting.
    float mu_n = (vn < -1e-7f) ? -vn : (9.81f * sdt);
    float max_reduce = f * mu_n;

    if (sp && radius > 0.f) {
        glm::vec3 r_c       = -radius * plane.normal;
        glm::vec3 v_contact = v + glm::cross(sp->angular_vel, r_c);
        glm::vec3 v_t       = v_contact - glm::dot(v_contact, plane.normal) * plane.normal;
        float vt_len = glm::length(v_t);
        if (vt_len > 1e-6f) {
            float reduce = std::min(max_reduce, vt_len);
            glm::vec3 t = v_t / vt_len;
            p.prev_position += reduce * sdt * t;
            sp->angular_vel -= reduce * sp->inv_inertia * glm::cross(r_c, t);
        }
    } else {
        glm::vec3 vt = v - vn * plane.normal;
        float vt_len = glm::length(vt);
        if (vt_len > 1e-6f) {
            float reduce = std::min(max_reduce, vt_len);
            glm::vec3 t = vt / vt_len;
            p.prev_position += reduce * sdt * t;
        }
    }
}

// radius > 0 offsets a sphere particle's surface from the static sphere,
// so a ball of radius `radius` rests on the static sphere surface, not its centre.
inline void solve_sphere_contact_static(particle& p,
                                         const glm::vec3& center,
                                         const sphere_collider& sph,
                                         float radius = 0.f,
                                         float sdt    = 0.f,
                                         float extra_restitution = 0.f,
                                         float extra_friction    = 0.f,
                                         spin* sp                = nullptr)
{
    float     total_r = sph.radius + radius;
    glm::vec3 diff    = p.position - center;
    float     dist    = glm::length(diff);
    if (dist < 1e-9f) return;

    const float slop = contact_band_slop(radius);
    const float gap  = dist - total_r;
    if (gap > slop) return;

    glm::vec3 n = diff / dist;
    if (gap < 0.f)
        p.position = center + n * total_r;

    if (sdt < 1e-9f) return;

    glm::vec3 v  = implied_velocity(p, sdt);
    float vn = glm::dot(v, n);
    const float e = std::max(sph.restitution, extra_restitution);
    const float f = std::min(std::max(sph.friction, extra_friction), 1.f);
    if (vn < 0.f)
        p.prev_position += (1.f + e) * vn * sdt * n;

    const float mu_n = (vn < -1e-7f) ? -vn : (9.81f * sdt);
    const float max_reduce = f * mu_n;
    if (sp && radius > 0.f) {
        const glm::vec3 r_c = -radius * n;
        const glm::vec3 v_contact = v + glm::cross(sp->angular_vel, r_c);
        const glm::vec3 v_t = v_contact - glm::dot(v_contact, n) * n;
        const float vt_len = glm::length(v_t);
        if (vt_len > 1e-6f) {
            const float reduce = std::min(max_reduce, vt_len);
            const glm::vec3 t = v_t / vt_len;
            p.prev_position += reduce * sdt * t;
            sp->angular_vel -= reduce * sp->inv_inertia * glm::cross(r_c, t);
        }
    } else {
        const glm::vec3 vt = v - vn * n;
        const float vt_len = glm::length(vt);
        if (vt_len > 1e-6f)
            p.prev_position += std::min(max_reduce, vt_len) * sdt * (vt / vt_len);
    }
}

// radius > 0 keeps a sphere particle's surface outside the box, not its centre.
// sdt > 0 enables restitution + friction via prev_position encoding
//   (same approach as solve_plane_contact — consistent bounce across all surfaces).
// sp != nullptr couples rolling friction to angular velocity.
inline void solve_box_contact(particle& p,
                               const glm::vec3& center,
                               const glm::quat& orient,
                               const box_collider& box,
                               float radius = 0.f,
                               float sdt    = 0.f,
                               float extra_restitution = 0.f,
                               float extra_friction    = 0.f,
                               spin* sp     = nullptr)
{
    glm::quat inv_q = glm::inverse(orient);
    glm::vec3 local = inv_q * (p.position - center);
    glm::vec3 he    = box.half_extents;
    const float slop = contact_band_slop(radius);

    auto face_normal = [&](const glm::vec3& loc) -> glm::vec3 {
        float dx = (he.x + radius) - std::abs(loc.x);
        float dy = (he.y + radius) - std::abs(loc.y);
        float dz = (he.z + radius) - std::abs(loc.z);
        if (dx < dy && dx < dz)
            return { loc.x > 0.f ? 1.f : -1.f, 0.f, 0.f };
        if (dy < dz)
            return { 0.f, loc.y > 0.f ? 1.f : -1.f, 0.f };
        return { 0.f, 0.f, loc.z > 0.f ? 1.f : -1.f };
    };

    // Closest point on the solid box; gap = separation − radius (<0 = overlap).
    glm::vec3 closest = glm::clamp(local, -he, he);
    glm::vec3 sep     = local - closest;
    float     sep_len = glm::length(sep);

    glm::vec3 n_local;
    float gap;
    if (sep_len > 1e-9f) {
        n_local = sep / sep_len;
        gap     = sep_len - radius;
    } else {
        float dx = (he.x + radius) - std::abs(local.x);
        float dy = (he.y + radius) - std::abs(local.y);
        float dz = (he.z + radius) - std::abs(local.z);
        if (dx <= 0.f || dy <= 0.f || dz <= 0.f) return;
        n_local = face_normal(local);
        gap     = -std::min({ dx, dy, dz });
    }

    if (gap > slop) return;

    if (gap < 0.f) {
        p.position += orient * n_local * (-gap);
        // One more resolve after shallow corner/edge hits.
        local     = inv_q * (p.position - center);
        closest   = glm::clamp(local, -he, he);
        sep       = local - closest;
        sep_len   = glm::length(sep);
        if (sep_len > 1e-9f) {
            n_local = sep / sep_len;
            gap     = sep_len - radius;
            if (gap < 0.f)
                p.position += orient * n_local * (-gap);
        } else {
            float dx = (he.x + radius) - std::abs(local.x);
            float dy = (he.y + radius) - std::abs(local.y);
            float dz = (he.z + radius) - std::abs(local.z);
            if (dx > 0.f && dy > 0.f && dz > 0.f) {
                n_local = face_normal(local);
                gap     = -std::min({ dx, dy, dz });
                if (gap < 0.f)
                    p.position += orient * n_local * (-gap);
            }
        }
    }

    glm::vec3 n = orient * n_local;

    if (sdt < 1e-9f) return;

    glm::vec3 v  = implied_velocity(p, sdt);
    float vn = glm::dot(v, n);
    if (vn < 0.f) {
        float e = std::max(box.restitution, extra_restitution);
        float f = std::max(box.friction, extra_friction);
        // Restitution via prev_position (consistent with plane contact)
        p.prev_position += (1.f + e) * vn * sdt * n;

        // Friction with optional spin coupling
        f = std::min(f, 1.f);
        if (sp && radius > 0.f) {
            glm::vec3 r_c       = -radius * n;
            glm::vec3 v_contact = v + glm::cross(sp->angular_vel, r_c);
            glm::vec3 v_t       = v_contact - glm::dot(v_contact, n) * n;
            if (glm::length(v_t) > 1e-6f) {
                p.prev_position += f * v_t * sdt;
                sp->angular_vel -= f * sp->inv_inertia * glm::cross(r_c, v_t);
            }
        } else {
            glm::vec3 vt = v - vn * n;
            p.prev_position += f * vt * sdt;
        }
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
                                           float friction    = 0.2f,
                                           float sdt         = 0.f)
{
    glm::vec3 diff = pa.position - pb.position;
    float     dist = glm::length(diff);
    if (dist < 1e-9f) return;

    // Match CCD + static solvers: stay active in a thin separation band so
    // swept placement (probe + ball radius) still receives bounce impulses.
    const float slop = contact_band_slop(combined_radius);
    float     gap    = dist - combined_radius;
    if (gap > slop) return;

    glm::vec3 n = diff / dist;
    float     w = pa.inv_mass + pb.inv_mass;
    if (w < 1e-9f) return;

    // Position correction (separates overlapping spheres)
    if (gap < 0.f) {
        float lambda = (-gap) / w;
        pa.position += n * (lambda * pa.inv_mass);
        pb.position -= n * (lambda * pb.inv_mass);
    }

    if (sdt < 1e-9f) return;

    // Restitution + friction via prev_position so update_velocities picks it up.
    // Position correction zeroes relative normal speed; shift prevs by (1+e)
    // so the derived relative normal velocity becomes −e · v_in.
    glm::vec3 v_rel = implied_velocity(pa, sdt) - implied_velocity(pb, sdt);
    float     v_n   = glm::dot(v_rel, n);
    if (v_n < 0.f) {
        float e_term = (1.f + restitution) * v_n * sdt / w;
        pa.prev_position += pa.inv_mass * e_term * n;
        pb.prev_position -= pb.inv_mass * e_term * n;

        // Coulomb friction on tangential component
        glm::vec3 v_t     = v_rel - v_n * n;
        float     v_t_len = glm::length(v_t);
        if (v_t_len > 1e-6f) {
            float j_n  = std::abs(v_n) * restitution;
            float j_t  = std::min(friction * j_n, v_t_len) * sdt / w;
            glm::vec3 t = v_t / v_t_len;
            pa.prev_position += pa.inv_mass * j_t * t;
            pb.prev_position -= pb.inv_mass * j_t * t;
        }
    }
}

// ============================================================================
// Fixed / weld constraint
// ============================================================================

inline void solve_fixed(entt::registry& reg,
                         const fixed_constraint& fc,
                         float frame_dt)
{
    auto* pa = reg.try_get<particle>(fc.anchor);
    auto* pb = reg.try_get<particle>(fc.child);
    if (!pa || !pb) return;

    glm::vec3 C = (pb->position - pa->position) - fc.rest_offset;
    float w = pa->inv_mass + pb->inv_mass;
    if (w < 1e-9f) return;

    float alpha  = fc.compliance / (frame_dt * frame_dt);
    float lambda = -1.f / (w + alpha);

    pb->position += C * (lambda * pb->inv_mass);
    pa->position -= C * (lambda * pa->inv_mass);
}

// ============================================================================
// Torus collider (ring in plane perpendicular to axis)
// ============================================================================

struct torus_frame {
    glm::vec3 ring_pt;   // nearest point on major ring (centerline)
    glm::vec3 n_out;     // from ring centerline toward point (exterior push dir)
    glm::vec3 rad_dir;   // from torus axis toward point, in ring plane
    float     lv = 0.f;  // |p − ring_pt|
    float     h_rad = 0.f;
};

inline bool torus_centerline_frame(const torus_collider& torus,
                                    const glm::vec3& p,
                                    torus_frame& out);

inline float torus_inner_open_radius(const torus_collider& torus, float sphere_r);

inline bool torus_skip_inner_opening(const torus_collider& torus,
                                      const glm::vec3& p,
                                      float sphere_r,
                                      const glm::vec3& contact_normal);

inline glm::vec3 torus_axis_norm(const torus_collider& torus)
{
    glm::vec3 ax = torus.axis;
    float alen = glm::length(ax);
    return alen < 1e-9f ? glm::vec3(0.f, 1.f, 0.f) : ax / alen;
}

inline bool torus_centerline_frame(const torus_collider& torus,
                                    const glm::vec3& p,
                                    torus_frame& out)
{
    glm::vec3 ax = torus_axis_norm(torus);
    glm::vec3 q  = p - torus.center;
    glm::vec3 plane = q - ax * glm::dot(q, ax);
    out.h_rad = glm::length(plane);
    if (out.h_rad > 1e-9f) {
        out.rad_dir = plane / out.h_rad;
        out.ring_pt = torus.center + out.rad_dir * torus.major_radius;
    } else {
        glm::vec3 ref = (std::abs(ax.y) < 0.9f) ? glm::vec3(0.f, 1.f, 0.f) : glm::vec3(1.f, 0.f, 0.f);
        out.rad_dir = glm::normalize(glm::cross(ax, ref));
        out.ring_pt = torus.center + out.rad_dir * torus.major_radius;
    }

    glm::vec3 v = p - out.ring_pt;
    out.lv = glm::length(v);
    if (out.lv < 1e-9f) return false;
    out.n_out = v / out.lv;
    return true;
}

inline glm::vec3 closest_point_torus(const torus_collider& torus, const glm::vec3& p)
{
    torus_frame frame;
    if (!torus_centerline_frame(torus, p, frame))
        return p;
    return frame.ring_pt + frame.n_out * torus.minor_radius;
}

inline float torus_radial_dist(const torus_collider& torus, const glm::vec3& p)
{
    torus_frame frame;
    return torus_centerline_frame(torus, p, frame) ? frame.h_rad : 0.f;
}

// Horizontal clearance for a sphere centre through the donut hole.
inline float torus_inner_open_radius(const torus_collider& torus, float sphere_r)
{
    const float r = torus.major_radius - torus.minor_radius - sphere_r;
    return r > 0.f ? r : 0.f;
}

// Ignore inner-wall hits while the sphere is still inside the torus opening.
inline bool torus_skip_inner_opening(const torus_collider& torus,
                                      const glm::vec3& p,
                                      float sphere_r,
                                      const glm::vec3& /*contact_normal*/)
{
    torus_frame frame;
    if (!torus_centerline_frame(torus, p, frame)) return true;

    if (frame.h_rad < torus_inner_open_radius(torus, sphere_r))
        return true;

    const float hole_r = torus.major_radius - torus.minor_radius;
    if (frame.h_rad >= hole_r) return false;

    // Inner tube wall: normal from ring toward point opposes the outward radial.
    return glm::dot(frame.n_out, frame.rad_dir) < 0.15f;
}

// Gap between sphere surface and tube exterior (negative = overlap).
inline float torus_sphere_gap(const torus_collider& torus,
                               const glm::vec3& p,
                               float sphere_r,
                               torus_frame* frame_out = nullptr)
{
    torus_frame frame;
    if (!torus_centerline_frame(torus, p, frame)) return 1e9f;
    if (frame_out) *frame_out = frame;
    if (torus_skip_inner_opening(torus, p, sphere_r, frame.n_out))
        return 1e9f;
    return frame.lv - torus.minor_radius - sphere_r;
}

inline void solve_torus_contact(particle& p,
                                 const torus_collider& torus,
                                 float sphere_radius = 0.f,
                                 float sdt           = 0.f,
                                 float extra_restitution = 0.f,
                                 float extra_friction    = 0.f,
                                 spin* sp                = nullptr)
{
    if (sphere_radius < 1e-6f) return;

    torus_frame frame;
    float gap = torus_sphere_gap(torus, p.position, sphere_radius, &frame);
    if (torus_skip_inner_opening(torus, p.position, sphere_radius, frame.n_out))
        return;

    glm::vec3 n = frame.n_out;
    const float slop  = contact_band_slop(sphere_radius);
    if (gap > slop) return;

    if (gap < 0.f) {
        p.position += n * (-gap);
        for (int iter = 1; iter < 4; ++iter) {
            gap = torus_sphere_gap(torus, p.position, sphere_radius, &frame);
            if (gap >= -slop) break;
            p.position += frame.n_out * (-gap);
        }
        n = frame.n_out;
    }

    if (sdt < 1e-9f) return;

    glm::vec3 v  = implied_velocity(p, sdt);
    float vn = glm::dot(v, n);
    if (vn < 0.f) {
        float e = std::max(torus.restitution, extra_restitution);
        float f = std::max(torus.friction,    extra_friction);
        p.prev_position += (1.f + e) * vn * sdt * n;

        if (sp && sphere_radius > 0.f) {
            glm::vec3 r_c       = -sphere_radius * n;
            glm::vec3 v_contact = v + glm::cross(sp->angular_vel, r_c);
            glm::vec3 v_t       = v_contact - glm::dot(v_contact, n) * n;
            float     scale     = std::min(f, 1.f);
            if (glm::length(v_t) > 1e-6f) {
                p.prev_position += scale * v_t * sdt;
                sp->angular_vel -= scale * sp->inv_inertia * glm::cross(r_c, v_t);
            }
        } else {
            glm::vec3 vt = v - vn * n;
            p.prev_position += std::min(f, 1.f) * vt * sdt;
        }
    } else if (gap <= slop) {
        // Sustained contact — rolling / sliding (vn >= 0).
        float f = std::max(torus.friction, extra_friction);
        f = std::min(f, 1.f);
        if (sp && sphere_radius > 0.f) {
            glm::vec3 r_c       = -sphere_radius * n;
            glm::vec3 v_contact = v + glm::cross(sp->angular_vel, r_c);
            glm::vec3 v_t       = v_contact - glm::dot(v_contact, n) * n;
            float vt_len = glm::length(v_t);
            if (vt_len > 1e-6f) {
                float reduce = std::min(f * std::abs(vn) + f * 0.5f, vt_len);
                glm::vec3 t  = v_t / vt_len;
                p.prev_position += reduce * sdt * t;
                sp->angular_vel -= reduce * sp->inv_inertia * glm::cross(r_c, t);
            }
        } else {
            glm::vec3 vt = v - vn * n;
            float vt_len = glm::length(vt);
            if (vt_len > 1e-6f) {
                float reduce = std::min(f * std::max(std::abs(vn), 0.5f), vt_len);
                glm::vec3 t = vt / vt_len;
                p.prev_position += reduce * sdt * t;
            }
        }
    }
}

// ============================================================================
// Capsule contact — sphere particle vs segment [cap_a, cap_b]
// ============================================================================

inline void solve_capsule_contact(particle& p,
                                   const glm::vec3& cap_a,
                                   const glm::vec3& cap_b,
                                   const capsule_collider& cap,
                                   float sphere_radius = 0.f,
                                   float sdt           = 0.f,
                                   float extra_restitution = 0.f,
                                   float extra_friction    = 0.f,
                                   spin* sp                = nullptr)
{
    glm::vec3 ab   = cap_b - cap_a;
    float     len2 = glm::dot(ab, ab);
    glm::vec3 closest = cap_a;
    if (len2 > 1e-12f) {
        float u = glm::clamp(glm::dot(p.position - cap_a, ab) / len2, 0.f, 1.f);
        closest = cap_a + ab * u;
    }

    glm::vec3 diff = p.position - closest;
    float     dist = glm::length(diff);
    float     total_r = cap.radius + sphere_radius;
    if (dist < 1e-9f) {
        diff = glm::vec3(0.f, 1.f, 0.f);
        dist = 1e-9f;
    }

    const float slop = contact_band_slop(sphere_radius);
    const float gap  = dist - total_r;
    if (gap > slop) return;

    glm::vec3 n = diff / dist;
    if (gap < 0.f)
        p.position = closest + n * total_r;

    if (sdt < 1e-9f) return;

    glm::vec3 v  = implied_velocity(p, sdt);
    float vn = glm::dot(v, n);
    if (vn < 0.f) {
        float e = std::max(cap.restitution, extra_restitution);
        float f = std::min(std::max(cap.friction, extra_friction), 1.f);
        p.prev_position += (1.f + e) * vn * sdt * n;

        if (sp && sphere_radius > 0.f) {
            glm::vec3 r_c       = -sphere_radius * n;
            glm::vec3 v_contact = v + glm::cross(sp->angular_vel, r_c);
            glm::vec3 v_t       = v_contact - glm::dot(v_contact, n) * n;
            if (glm::length(v_t) > 1e-6f) {
                p.prev_position += f * v_t * sdt;
                sp->angular_vel -= f * sp->inv_inertia * glm::cross(r_c, v_t);
            }
        } else {
            glm::vec3 vt = v - vn * n;
            p.prev_position += f * vt * sdt;
        }
    }
}

// Sphere vs segment capsule with impulse on both the sphere and segment endpoints.
inline void solve_capsule_contact_two_body(particle& sphere,
                                            particle& seg_a,
                                            particle& seg_b,
                                            const glm::vec3& cap_a,
                                            const glm::vec3& cap_b,
                                            const capsule_collider& cap,
                                            float sphere_radius = 0.f,
                                            float sdt           = 0.f,
                                            float extra_restitution = 0.f,
                                            float extra_friction    = 0.f,
                                            spin* sp                = nullptr)
{
    glm::vec3 ab   = cap_b - cap_a;
    float     len2 = glm::dot(ab, ab);
    float     u    = 0.f;
    glm::vec3 closest = cap_a;
    if (len2 > 1e-12f) {
        u = glm::clamp(glm::dot(sphere.position - cap_a, ab) / len2, 0.f, 1.f);
        closest = cap_a + ab * u;
    }

    glm::vec3 diff = sphere.position - closest;
    float     dist = glm::length(diff);
    float     total_r = cap.radius + sphere_radius;
    if (dist < 1e-9f) {
        diff = glm::vec3(0.f, 1.f, 0.f);
        dist = 1e-9f;
    }

    const float slop = contact_band_slop(sphere_radius);
    const float gap  = dist - total_r;
    if (gap > slop) return;

    glm::vec3 n = diff / dist;
    const float wa = seg_a.inv_mass * (1.f - u) * (1.f - u);
    const float wb = seg_b.inv_mass * u * u;
    const float w  = sphere.inv_mass + wa + wb;
    if (w < 1e-9f) return;

    if (gap < 0.f) {
        const float lambda = (-gap) / w;
        sphere.position += n * (lambda * sphere.inv_mass);
        seg_a.position  -= n * (lambda * seg_a.inv_mass * (1.f - u));
        seg_b.position  -= n * (lambda * seg_b.inv_mass * u);
    }

    if (sdt < 1e-9f) return;

    const glm::vec3 v_sphere = implied_velocity(sphere, sdt);
    const glm::vec3 v_seg    = implied_velocity(seg_a, sdt) * (1.f - u)
                             + implied_velocity(seg_b, sdt) * u;
    const glm::vec3 v_rel    = v_sphere - v_seg;
    const float     vn       = glm::dot(v_rel, n);
    if (vn < 0.f) {
        const float e = std::max(cap.restitution, extra_restitution);
        const float f = std::min(std::max(cap.friction, extra_friction), 1.f);
        const float e_term = (1.f + e) * vn * sdt / w;

        sphere.prev_position += sphere.inv_mass * e_term * n;
        seg_a.prev_position  -= seg_a.inv_mass * (1.f - u) * e_term * n;
        seg_b.prev_position  -= seg_b.inv_mass * u * e_term * n;

        if (sp && sphere_radius > 0.f) {
            glm::vec3 r_c       = -sphere_radius * n;
            glm::vec3 v_contact = v_sphere + glm::cross(sp->angular_vel, r_c);
            glm::vec3 v_t       = v_contact - glm::dot(v_contact, n) * n;
            if (glm::length(v_t) > 1e-6f) {
                sphere.prev_position += f * v_t * sdt;
                sp->angular_vel -= f * sp->inv_inertia * glm::cross(r_c, v_t);
            }
        } else {
            glm::vec3 vt = v_sphere - vn * n;
            sphere.prev_position += f * vt * sdt;
        }
    }
}

// ============================================================================
// Hinge / swing constraint (anchor ↔ child)
// ============================================================================
// Compliant angular spring toward rest_direction (rod length is a separate
// distance_constraint on rigid rods). When axis is set, only the component
// in the plane ⊥ axis is corrected (2D hinge).

inline void solve_hinge(entt::registry& reg,
                         const hinge_constraint& h,
                         float frame_dt)
{
    auto* pa = reg.try_get<particle>(h.anchor);
    auto* pb = reg.try_get<particle>(h.child);
    if (!pa || !pb) return;

    glm::vec3 rest_dir = h.rest_direction;
    float rd_len = glm::length(rest_dir);
    if (rd_len < 1e-9f) return;
    rest_dir /= rd_len;

    glm::vec3 d = pb->position - pa->position;
    float dist = glm::length(d);
    if (dist < 1e-9f) return;
    glm::vec3 dir = d / dist;

    // --- Swing: project onto hinge plane if axis is set ---
    glm::vec3 dir_p = dir;
    glm::vec3 rest_p = rest_dir;
    glm::vec3 ax = h.axis;
    if (glm::length(ax) > 1e-6f) {
        ax = glm::normalize(ax);
        dir_p  = dir  - ax * glm::dot(dir,  ax);
        rest_p = rest_dir - ax * glm::dot(rest_dir, ax);
    }

    float lp = glm::length(dir_p);
    float lr = glm::length(rest_p);
    if (lp < 1e-9f || lr < 1e-9f) return;
    dir_p /= lp;
    rest_p /= lr;

    const float cos_a = glm::clamp(glm::dot(dir_p, rest_p), -1.f, 1.f);
    const float angle = std::acos(cos_a);
    if (angle < 1e-6f) return;

    // The spring normally targets the rest direction. Outside a hard swing
    // cone, target its boundary instead so the limit does not collapse the
    // joint all the way back to the rest pose.
    glm::vec3 goal_dir = rest_p;
    if (h.max_swing_angle > 1e-6f && angle > h.max_swing_angle) {
        glm::vec3 rot_axis = glm::cross(rest_p, dir_p);
        const float axis_len = glm::length(rot_axis);
        if (axis_len > 1e-9f) {
            rot_axis /= axis_len;
            goal_dir = glm::normalize(
                glm::angleAxis(h.max_swing_angle, rot_axis) * rest_p);
        } else {
            // Antiparallel directions have no unique cone meridian.
            glm::vec3 ref = std::abs(rest_p.y) < 0.9f
                ? glm::vec3(0.f, 1.f, 0.f)
                : glm::vec3(1.f, 0.f, 0.f);
            rot_axis = glm::normalize(glm::cross(rest_p, ref));
            goal_dir = glm::normalize(
                glm::angleAxis(h.max_swing_angle, rot_axis) * rest_p);
        }
    }

    glm::vec3 goal_pos = pa->position + goal_dir * h.rest_distance;
    glm::vec3 C_vec    = pb->position - goal_pos;

    float w = pa->inv_mass + pb->inv_mass;
    if (w < 1e-9f) return;

    float alpha  = h.compliance / (frame_dt * frame_dt);
    float lambda = -1.f / (w + alpha);

    pb->position += C_vec * (lambda * pb->inv_mass);
    pa->position -= C_vec * (lambda * pa->inv_mass);
}

} // namespace pbd
