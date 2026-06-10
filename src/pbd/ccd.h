#pragma once

// ============================================================================
// pbd/ccd.h — continuous collision detection (swept sphere)
// ============================================================================
// Before discrete contact resolution, clamps particle motion along
// [prev_position, position] to the first surface hit.
// ============================================================================

#include "components.h"
#include "constraints.h"
#include <glm/glm.hpp>
#include <algorithm>
#include <cmath>

namespace pbd {

struct capsule_segment {
    glm::vec3 a;
    glm::vec3 b;
    float     radius = 0.05f;
};

inline float dist_point_segment(const glm::vec3& p,
                                 const glm::vec3& a,
                                 const glm::vec3& b)
{
    glm::vec3 ab = b - a;
    float len2   = glm::dot(ab, ab);
    if (len2 < 1e-12f) return glm::length(p - a);
    float t = glm::clamp(glm::dot(p - a, ab) / len2, 0.f, 1.f);
    return glm::length(p - (a + t * ab));
}

// Swept sphere vs static capsule (segment ab + radius). Piecewise-linear CCD samples.
inline float sweep_sphere_capsule_t(const glm::vec3& x0,
                                     const glm::vec3& x1,
                                     const glm::vec3& cap_a,
                                     const glm::vec3& cap_b,
                                     float cap_radius,
                                     float sphere_radius,
                                     int samples = 8)
{
    const float R = cap_radius + sphere_radius;
    float best    = 2.f;

    for (int i = 0; i < samples; ++i) {
        float t0 = float(i) / float(samples);
        float t1 = float(i + 1) / float(samples);
        glm::vec3 p0 = glm::mix(x0, x1, t0);
        glm::vec3 p1 = glm::mix(x0, x1, t1);
        float d0 = dist_point_segment(p0, cap_a, cap_b) - R;
        float d1 = dist_point_segment(p1, cap_a, cap_b) - R;
        if (d0 < 0.f) continue;
        if (d1 >= 0.f) continue;
        float denom = d0 - d1;
        if (std::abs(denom) < 1e-12f) continue;
        float local = d0 / denom;
        float t     = t0 + (t1 - t0) * local;
        if (t >= 0.f && t < best) best = t;
    }
    return best < 2.f ? best : -1.f;
}

// First time t in [0,1] along x0→x1 where sphere (radius r) touches the plane.
// Returns -1 if no entering contact in the segment.
inline float sweep_sphere_plane_t(const glm::vec3& x0,
                                   const glm::vec3& x1,
                                   const glm::vec3& normal,
                                   float offset,
                                   float radius)
{
    float d0 = glm::dot(normal, x0) - offset - radius;
    float d1 = glm::dot(normal, x1) - offset - radius;

    if (d0 < 0.f) return -1.f;              // already overlapping — discrete solver
    if (d1 >= 0.f) return -1.f;             // no crossing this substep
    float denom = d0 - d1;
    if (std::abs(denom) < 1e-12f) return -1.f;

    float t = d0 / denom;
    return (t >= 0.f && t <= 1.f) ? t : -1.f;
}

// Swept moving sphere vs static sphere at `center` with combined radius R.
inline float sweep_sphere_sphere_t(const glm::vec3& x0,
                                    const glm::vec3& x1,
                                    const glm::vec3& center,
                                    float combined_radius)
{
    glm::vec3 d = x1 - x0;
    glm::vec3 w = x0 - center;
    float C0    = glm::dot(w, w) - combined_radius * combined_radius;
    if (C0 < 0.f) return -1.f;              // started penetrating

    float a = glm::dot(d, d);
    if (a < 1e-12f) return -1.f;

    float b    = 2.f * glm::dot(w, d);
    float disc = b * b - 4.f * a * C0;
    if (disc < 0.f) return -1.f;

    float sq  = std::sqrt(disc);
    float t   = (-b - sq) / (2.f * a);
    if (t >= 0.f && t <= 1.f) return t;

    t = (-b + sq) / (2.f * a);
    return (t >= 0.f && t <= 1.f) ? t : -1.f;
}

// Segment vs axis-aligned box [bmin, bmax] in local space. First entry t in [0,1].
inline float sweep_segment_aabb_t(const glm::vec3& p0,
                                   const glm::vec3& p1,
                                   const glm::vec3& bmin,
                                   const glm::vec3& bmax)
{
    glm::vec3 d = p1 - p0;
    float t0 = 0.f, t1 = 1.f;

    for (int i = 0; i < 3; ++i) {
        if (std::abs(d[i]) < 1e-8f) {
            if (p0[i] < bmin[i] || p0[i] > bmax[i]) return -1.f;
        } else {
            float inv   = 1.f / d[i];
            float tNear = (bmin[i] - p0[i]) * inv;
            float tFar  = (bmax[i] - p0[i]) * inv;
            if (tNear > tFar) std::swap(tNear, tFar);
            t0 = std::max(t0, tNear);
            t1 = std::min(t1, tFar);
            if (t0 > t1) return -1.f;
        }
    }

    if (t0 < 0.f || t0 > 1.f) return -1.f;
    return t0;
}

// Swept sphere vs oriented box; returns first entry t and world-space contact normal.
inline float sweep_sphere_box_t(const glm::vec3& x0,
                                 const glm::vec3& x1,
                                 const glm::vec3& center,
                                 const glm::quat& orient,
                                 const glm::vec3& half_extents,
                                 float radius,
                                 glm::vec3& out_normal)
{
    glm::quat inv_q = glm::inverse(orient);
    glm::vec3 l0    = inv_q * (x0 - center);
    glm::vec3 l1    = inv_q * (x1 - center);
    glm::vec3 he    = half_extents + glm::vec3(radius);

    // Must start outside the expanded box.
    if (std::abs(l0.x) <= he.x && std::abs(l0.y) <= he.y && std::abs(l0.z) <= he.z)
        return -1.f;

    glm::vec3 bmin = -he;
    glm::vec3 bmax =  he;
    float t = sweep_segment_aabb_t(l0, l1, bmin, bmax);
    if (t < 0.f) return -1.f;

    glm::vec3 local_hit = l0 + (l1 - l0) * t;

    // Face normal from closest slab at entry.
    float dx = he.x - std::abs(local_hit.x);
    float dy = he.y - std::abs(local_hit.y);
    float dz = he.z - std::abs(local_hit.z);
    glm::vec3 n_local;
    if (dx < dy && dx < dz)
        n_local = { local_hit.x > 0.f ? 1.f : -1.f, 0.f, 0.f };
    else if (dy < dz)
        n_local = { 0.f, local_hit.y > 0.f ? 1.f : -1.f, 0.f };
    else
        n_local = { 0.f, 0.f, local_hit.z > 0.f ? 1.f : -1.f };

    out_normal = orient * n_local;
    return t;
}

inline float sweep_sphere_torus_t(const glm::vec3& x0,
                                   const glm::vec3& x1,
                                   const torus_collider& torus,
                                   float sphere_radius,
                                   int samples = 24)
{
    float best = 2.f;

    for (int i = 0; i <= samples; ++i) {
        float t = float(i) / float(samples);
        glm::vec3 p = glm::mix(x0, x1, t);
        float d0  = torus_sphere_gap(torus, p, sphere_radius);

        if (i == samples) break;

        float t1 = float(i + 1) / float(samples);
        glm::vec3 p1 = glm::mix(x0, x1, t1);
        float d1     = torus_sphere_gap(torus, p1, sphere_radius);

        if (d0 >= 0.f && d1 < 0.f) {
            float denom = d0 - d1;
            if (std::abs(denom) > 1e-12f) {
                float local = d0 / denom;
                float hit   = t + (t1 - t) * local;
                if (hit >= 0.f && hit < best) best = hit;
            }
        }
    }
    return best < 2.f ? best : -1.f;
}

// After CCD clamps position, rewind prev so implied velocity equals the full
// substep sweep (x1−x0)/dt — not the truncated path to first contact.
inline void ccd_sync_prev_swept(particle& p, const glm::vec3& x0, const glm::vec3& x1)
{
    p.prev_position = p.position - (x1 - x0);
}

// Clamp particle position to earliest CCD hit; sync prev to predict speed.
inline void apply_ccd_sphere_particle(particle& p,
                                       float particle_radius,
                                       const std::vector<plane_collider>& planes,
                                       const std::vector<glm::vec3>& static_sphere_centers,
                                       const std::vector<sphere_collider>& static_spheres,
                                       const std::vector<glm::vec3>& static_box_centers,
                                       const std::vector<glm::quat>& static_box_orients,
                                       const std::vector<box_collider>& static_boxes,
                                       const std::vector<torus_collider>& static_tori,
                                       float sdt,
                                       float skin = 1e-4f)
{
    if (particle_radius < 1e-6f) return;

    const glm::vec3 x0 = p.prev_position;
    const glm::vec3 x1 = p.position;

    float best_t = 2.f;
    glm::vec3 best_n { 0.f, 1.f, 0.f };

    for (const auto& pl : planes) {
        float t = sweep_sphere_plane_t(x0, x1, pl.normal, pl.offset, particle_radius);
        if (t >= 0.f && t < best_t) {
            best_t = t;
            best_n = pl.normal;
        }
    }

    for (std::size_t i = 0; i < static_spheres.size(); ++i) {
        float R = static_spheres[i].radius + particle_radius;
        float t = sweep_sphere_sphere_t(x0, x1, static_sphere_centers[i], R);
        if (t >= 0.f && t < best_t) {
            glm::vec3 hit = x0 + (x1 - x0) * t;
            best_t = t;
            best_n = glm::normalize(hit - static_sphere_centers[i]);
        }
    }

    for (std::size_t i = 0; i < static_boxes.size(); ++i) {
        glm::vec3 n;
        float t = sweep_sphere_box_t(x0, x1,
            static_box_centers[i], static_box_orients[i],
            static_boxes[i].half_extents, particle_radius, n);
        if (t >= 0.f && t < best_t) {
            best_t = t;
            best_n = n;
        }
    }

    for (const auto& torus : static_tori) {
        float t = sweep_sphere_torus_t(x0, x1, torus, particle_radius);
        if (t >= 0.f && t < best_t) {
            glm::vec3 hit = x0 + (x1 - x0) * t;
            torus_frame frame;
            if (!torus_centerline_frame(torus, hit, frame)) continue;
            if (torus_skip_inner_opening(torus, hit, particle_radius, frame.n_out))
                continue;
            best_t = t;
            best_n = frame.n_out;
        }
    }

    if (best_t <= 1.f) {
        p.position = x0 + (x1 - x0) * best_t + best_n * skin;
        ccd_sync_prev_swept(p, x0, x1);
    }
}

// Update static colliders that follow simulated particles.
inline void update_followed_colliders(entt::registry& reg)
{
    reg.view<box_collider, follows_particle>().each([&](auto, box_collider& bc, const follows_particle& fp) {
        if (auto* p = reg.try_get<particle>(fp.target))
            bc.static_position = p->position + fp.world_offset;
    });

    reg.view<torus_collider, follows_particle>().each([&](auto, torus_collider& tc, const follows_particle& fp) {
        if (auto* p = reg.try_get<particle>(fp.target))
            tc.center = p->position + fp.world_offset;
    });
}

// Earliest CCD hit for one moving sphere against capsule segments (ropes, rigid rods).
inline void apply_ccd_sphere_capsules(particle& p,
                                       float sphere_radius,
                                       const std::vector<capsule_segment>& capsules,
                                       float sdt,
                                       float skin = 1e-4f)
{
    if (sphere_radius < 1e-6f || capsules.empty()) return;

    const glm::vec3 x0 = p.prev_position;
    const glm::vec3 x1 = p.position;
    float best_t         = 2.f;
    glm::vec3 best_n     { 0.f, 1.f, 0.f };

    for (const auto& cap : capsules) {
        float t = sweep_sphere_capsule_t(x0, x1, cap.a, cap.b, cap.radius, sphere_radius);
        if (t < 0.f || t >= best_t) continue;
        glm::vec3 hit = x0 + (x1 - x0) * t;
        glm::vec3 ab  = cap.b - cap.a;
        float len2    = glm::dot(ab, ab);
        glm::vec3 closest;
        if (len2 < 1e-12f)
            closest = cap.a;
        else {
            float u = glm::clamp(glm::dot(hit - cap.a, ab) / len2, 0.f, 1.f);
            closest = cap.a + ab * u;
        }
        glm::vec3 n = hit - closest;
        if (glm::length(n) > 1e-9f) {
            best_t = t;
            best_n = glm::normalize(n);
        }
    }

    if (best_t <= 1.f) {
        p.position = x0 + (x1 - x0) * best_t + best_n * skin;
        ccd_sync_prev_swept(p, x0, x1);
    }
}

// Both spheres move: relative segment r(t) = r0 + t*dr, |r(t)| = R.
inline float sweep_spheres_two_moving_t(const glm::vec3& a0,
                                         const glm::vec3& a1,
                                         float ra,
                                         const glm::vec3& b0,
                                         const glm::vec3& b1,
                                         float rb)
{
    const float R  = ra + rb;
    const glm::vec3 r0 = a0 - b0;
    const glm::vec3 dr = (a1 - a0) - (b1 - b0);
    const float C0 = glm::dot(r0, r0) - R * R;
    if (C0 < 0.f) return -1.f;

    const float a = glm::dot(dr, dr);
    const float b = 2.f * glm::dot(r0, dr);
    const float c = C0;
    if (a < 1e-12f) return -1.f;

    const float disc = b * b - 4.f * a * c;
    if (disc < 0.f) return -1.f;

    const float sq = std::sqrt(disc);
    float best     = 2.f;
    for (float root : { (-b - sq) / (2.f * a), (-b + sq) / (2.f * a) }) {
        if (root >= 0.f && root <= 1.f && root < best)
            best = root;
    }
    return best < 2.f ? best : -1.f;
}

// CCD for dynamic sphere pair (both bodies moving when b_prev/b_curr provided).
inline void apply_ccd_sphere_pair(particle& pa,
                                   particle& pb,
                                   float radius_a,
                                   float radius_b,
                                   float sdt,
                                   float skin = 1e-4f)
{
    const glm::vec3 a0 = pa.prev_position;
    const glm::vec3 a1 = pa.position;
    const glm::vec3 b0 = pb.prev_position;
    const glm::vec3 b1 = pb.position;

    const float R = radius_a + radius_b;
    float t = sweep_spheres_two_moving_t(a0, a1, radius_a, b0, b1, radius_b);

    if (t < 0.f)
        t = sweep_sphere_sphere_t(a0, a1, b1, R);

    if (t >= 0.f && t <= 1.f) {
        glm::vec3 hit_a = a0 + (a1 - a0) * t;
        glm::vec3 hit_b = b0 + (b1 - b0) * t;
        glm::vec3 n     = hit_a - hit_b;
        if (glm::length(n) > 1e-9f) {
            n = glm::normalize(n);
            pa.position = hit_a + n * skin;
            pb.position = hit_b - n * skin;
            ccd_sync_prev_swept(pa, a0, a1);
            ccd_sync_prev_swept(pb, b0, b1);
            return;
        }
    }
}

inline void apply_ccd_sphere_tori(particle& p,
                                   float sphere_radius,
                                   const std::vector<torus_collider>& tori,
                                   float sdt,
                                   float skin = 1e-4f)
{
    if (sphere_radius < 1e-6f || tori.empty()) return;

    const glm::vec3 x0 = p.prev_position;
    const glm::vec3 x1 = p.position;
    float best_t       = 2.f;
    glm::vec3 best_n   { 0.f, 1.f, 0.f };

    for (const auto& torus : tori) {
        float t = sweep_sphere_torus_t(x0, x1, torus, sphere_radius);
        if (t < 0.f || t >= best_t) continue;
        glm::vec3 hit = x0 + (x1 - x0) * t;
        torus_frame frame;
        if (!torus_centerline_frame(torus, hit, frame)) continue;
        if (torus_skip_inner_opening(torus, hit, sphere_radius, frame.n_out))
            continue;
        best_t = t;
        best_n = frame.n_out;
    }

    if (best_t <= 1.f) {
        p.position = x0 + (x1 - x0) * best_t + best_n * skin;
        ccd_sync_prev_swept(p, x0, x1);
    }
}

} // namespace pbd
