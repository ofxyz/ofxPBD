#pragma once

// ============================================================================
// pbd/ccd.h — continuous collision detection (swept sphere)
// ============================================================================
// Before discrete contact resolution, clamps particle motion along
// [prev_position, position] to the first surface hit.
// ============================================================================

#include "components.h"
#include "constraints.h"
#include <entt/entt.hpp>
#include <glm/glm.hpp>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

namespace pbd {

namespace capsule_body_kind {
    constexpr uint8_t kNone     = 0;
    constexpr uint8_t kRope     = 1;
    constexpr uint8_t kCloth  = 2;
    constexpr uint8_t kRigid  = 3;
    constexpr uint8_t kCollider = 4;
}

struct capsule_segment {
    glm::vec3    a;
    glm::vec3    b;
    float        radius = 0.05f;
    entt::entity ea     = entt::null;
    entt::entity eb     = entt::null;
    int          body_key  = -1;
    int          edge_idx  = 0;
    uint8_t      body_kind = capsule_body_kind::kNone;
};

inline void try_smallest_quadratic_root(float a,
                                         float b,
                                         float c,
                                         float t_lo,
                                         float t_hi,
                                         float& best_t)
{
    if (t_lo > t_hi) return;
    if (std::abs(a) < 1e-12f) {
        if (std::abs(b) < 1e-12f) return;
        const float t = -c / b;
        if (t >= t_lo && t <= t_hi && t < best_t) best_t = t;
        return;
    }
    const float disc = b * b - 4.f * a * c;
    if (disc < 0.f) return;
    const float sq = std::sqrt(disc);
    for (const float root : { (-b - sq) / (2.f * a), (-b + sq) / (2.f * a) }) {
        if (root >= t_lo && root <= t_hi && root < best_t) best_t = root;
    }
}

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

inline float capsule_sphere_gap(const glm::vec3& sphere_pos,
                                 float sphere_radius,
                                 const glm::vec3& cap_a,
                                 const glm::vec3& cap_b,
                                 float cap_radius)
{
    return dist_point_segment(sphere_pos, cap_a, cap_b) - (sphere_radius + cap_radius);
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
    if (C0 < 0.f) return -1.f;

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

// Swept sphere vs static capsule (segment ab + radius). Analytic piecewise quadratic.
inline float sweep_sphere_capsule_t(const glm::vec3& x0,
                                     const glm::vec3& x1,
                                     const glm::vec3& cap_a,
                                     const glm::vec3& cap_b,
                                     float cap_radius,
                                     float sphere_radius,
                                     int /*samples*/ = 8)
{
    const float R  = cap_radius + sphere_radius;
    const float R2 = R * R;

    if (dist_point_segment(x0, cap_a, cap_b) < R - 1e-6f) return -1.f;

    const glm::vec3 v  = x1 - x0;
    const glm::vec3 ab = cap_b - cap_a;
    const float     len2 = glm::dot(ab, ab);
    if (len2 < 1e-12f)
        return sweep_sphere_sphere_t(x0, x1, cap_a, R);

    const float u0 = glm::dot(x0 - cap_a, ab) / len2;
    const float u1 = glm::dot(v, ab) / len2;

    float best = 2.f;

    auto solve_region = [&](float t_lo, float t_hi, int region) {
        if (t_lo > t_hi) return;
        t_lo = std::max(t_lo, 0.f);
        t_hi = std::min(t_hi, 1.f);
        if (t_lo > t_hi) return;

        if (region == 1) {
            const glm::vec3 w = x0 - cap_a;
            try_smallest_quadratic_root(glm::dot(v, v), 2.f * glm::dot(w, v),
                glm::dot(w, w) - R2, t_lo, t_hi, best);
        } else if (region == 2) {
            const glm::vec3 w = x0 - cap_b;
            try_smallest_quadratic_root(glm::dot(v, v), 2.f * glm::dot(w, v),
                glm::dot(w, w) - R2, t_lo, t_hi, best);
        } else {
            const glm::vec3 w0 = x0 - cap_a - ab * u0;
            const glm::vec3 w1 = v - ab * u1;
            try_smallest_quadratic_root(glm::dot(w1, w1), 2.f * glm::dot(w0, w1),
                glm::dot(w0, w0) - R2, t_lo, t_hi, best);
        }
    };

    std::vector<float> breaks = { 0.f, 1.f };
    if (std::abs(u1) > 1e-12f) {
        const float t_a = -u0 / u1;
        if (t_a > 0.f && t_a < 1.f) breaks.push_back(t_a);
        const float t_b = (1.f - u0) / u1;
        if (t_b > 0.f && t_b < 1.f) breaks.push_back(t_b);
    }
    std::sort(breaks.begin(), breaks.end());
    breaks.erase(std::unique(breaks.begin(), breaks.end(),
                              [](float a, float b) { return std::abs(a - b) < 1e-6f; }),
        breaks.end());

    for (std::size_t i = 0; i + 1 < breaks.size(); ++i) {
        const float t_lo  = breaks[i];
        const float t_hi  = breaks[i + 1];
        const float t_mid = 0.5f * (t_lo + t_hi);
        const float u_mid = u0 + u1 * t_mid;
        const int   region = (u_mid < 0.f) ? 1 : (u_mid > 1.f ? 2 : 0);
        solve_region(t_lo, t_hi, region);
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

// Distance from segment to axis-aligned box in local space (half-extents already expanded).
inline float dist_segment_aabb(const glm::vec3& p0,
                                const glm::vec3& p1,
                                const glm::vec3& bmin,
                                const glm::vec3& bmax,
                                int seg_samples = 7)
{
    if (seg_samples < 2) seg_samples = 2;

    float best = 1e30f;
    for (int i = 0; i < seg_samples; ++i) {
        const float   u = float(i) / float(seg_samples - 1);
        const glm::vec3 p = glm::mix(p0, p1, u);
        const glm::vec3 c = glm::clamp(p, bmin, bmax);
        best              = std::min(best, glm::length(p - c));
    }
    return best;
}

// Closest points between segments [p1,q1] and [p2,q2]; returns s,t in [0,1].
inline void closest_points_segment_segment(const glm::vec3& p1,
                                            const glm::vec3& q1,
                                            const glm::vec3& p2,
                                            const glm::vec3& q2,
                                            float& s,
                                            float& t,
                                            glm::vec3& c1,
                                            glm::vec3& c2)
{
    const glm::vec3 d1 = q1 - p1;
    const glm::vec3 d2 = q2 - p2;
    const glm::vec3 r  = p1 - p2;
    const float     a  = glm::dot(d1, d1);
    const float     e  = glm::dot(d2, d2);
    const float     f  = glm::dot(d2, r);

    if (a < 1e-12f && e < 1e-12f) {
        s = t = 0.f;
        c1  = p1;
        c2  = p2;
        return;
    }
    if (a < 1e-12f) {
        s = 0.f;
        t = glm::clamp(f / e, 0.f, 1.f);
    } else {
        const float c = glm::dot(d1, r);
        if (e < 1e-12f) {
            t = 0.f;
            s = glm::clamp(-c / a, 0.f, 1.f);
        } else {
            const float b     = glm::dot(d1, d2);
            const float denom = a * e - b * b;
            s = (denom < 1e-12f) ? 0.f : glm::clamp((b * f - c * e) / denom, 0.f, 1.f);
            t = (b * s + f) / e;
            if (t < 0.f) {
                t = 0.f;
                s = glm::clamp(-c / a, 0.f, 1.f);
            } else if (t > 1.f) {
                t = 1.f;
                s = glm::clamp((b - c) / a, 0.f, 1.f);
            }
        }
    }
    c1 = p1 + d1 * s;
    c2 = p2 + d2 * t;
}

inline void repel_capsule_pair(particle& pa,
                                particle& pb,
                                particle& pc,
                                particle& pd,
                                const glm::vec3& a,
                                const glm::vec3& b,
                                const glm::vec3& c,
                                const glm::vec3& d,
                                float ra,
                                float rb)
{
    float     s, t;
    glm::vec3 c1, c2;
    closest_points_segment_segment(a, b, c, d, s, t, c1, c2);

    glm::vec3 diff  = c1 - c2;
    float     dist2 = glm::dot(diff, diff);
    const float min_dist = ra + rb;
    const float min2     = min_dist * min_dist;
    if (dist2 >= min2 || dist2 < 1e-18f) return;

    const float dist = std::sqrt(dist2);
    const glm::vec3 n = diff / dist;
    const float     pen = min_dist - dist;

    const float wa = pa.inv_mass * (1.f - s) * (1.f - s);
    const float wb = pb.inv_mass * s * s;
    const float wc = pc.inv_mass * (1.f - t) * (1.f - t);
    const float wd = pd.inv_mass * t * t;
    const float w  = wa + wb + wc + wd;
    if (w < 1e-9f) return;

    const float lambda = pen / w;
    pa.position += n * (lambda * pa.inv_mass * (1.f - s));
    pb.position += n * (lambda * pb.inv_mass * s);
    pc.position -= n * (lambda * pc.inv_mass * (1.f - t));
    pd.position -= n * (lambda * pd.inv_mass * t);
}

// Swept capsule (moving segment ab + radius) vs oriented box.
// Coarse bracket + bisection on capsule–OBB gap (uses analytic sphere–box for normal).
inline float sweep_capsule_box_t(const glm::vec3& a0,
                                  const glm::vec3& a1,
                                  const glm::vec3& b0,
                                  const glm::vec3& b1,
                                  float cap_radius,
                                  const glm::vec3& center,
                                  const glm::quat& orient,
                                  const glm::vec3& half_extents,
                                  glm::vec3& out_normal,
                                  int seg_samples = 7)
{
    const glm::quat inv_q = glm::inverse(orient);
    const glm::vec3 l_a0  = inv_q * (a0 - center);
    const glm::vec3 l_a1  = inv_q * (a1 - center);
    const glm::vec3 l_b0  = inv_q * (b0 - center);
    const glm::vec3 l_b1  = inv_q * (b1 - center);
    const glm::vec3 he    = half_extents + glm::vec3(cap_radius);
    const glm::vec3 bmin  = -he;
    const glm::vec3 bmax  =  he;

    auto gap_at = [&](float time) {
        const glm::vec3 sa = glm::mix(l_a0, l_a1, time);
        const glm::vec3 sb = glm::mix(l_b0, l_b1, time);
        return dist_segment_aabb(sa, sb, bmin, bmax, seg_samples);
    };

    if (gap_at(0.f) < 1e-6f) return -1.f;
    if (gap_at(1.f) >= 0.f) return -1.f;

    float lo = 0.f;
    float hi = 1.f;
    bool  bracketed = false;
    constexpr int kCoarse = 32;
    for (int i = 0; i < kCoarse; ++i) {
        const float t0 = float(i) / float(kCoarse);
        const float t1 = float(i + 1) / float(kCoarse);
        if (gap_at(t0) >= 0.f && gap_at(t1) < 0.f) {
            lo = t0;
            hi = t1;
            bracketed = true;
            break;
        }
    }
    if (!bracketed) return -1.f;

    for (int k = 0; k < 12; ++k) {
        const float mid = 0.5f * (lo + hi);
        if (gap_at(mid) >= 0.f) lo = mid;
        else hi = mid;
    }

    const float hit_t = hi;
    const glm::vec3 sa = glm::mix(l_a0, l_a1, hit_t);
    const glm::vec3 sb = glm::mix(l_b0, l_b1, hit_t);

    float best_u = 0.5f;
    float best_d = 1e30f;
    for (int i = 0; i < seg_samples; ++i) {
        const float   u = (seg_samples == 1) ? 0.5f : float(i) / float(seg_samples - 1);
        const glm::vec3 lp = glm::mix(sa, sb, u);
        const glm::vec3 c  = glm::clamp(lp, bmin, bmax);
        const float   d  = glm::length(lp - c);
        if (d < best_d) {
            best_d = d;
            best_u = u;
        }
    }

    const glm::vec3 p0_w = glm::mix(a0, b0, best_u);
    const glm::vec3 p1_w = glm::mix(a1, b1, best_u);
    glm::vec3       n;
    if (sweep_sphere_box_t(p0_w, p1_w, center, orient, half_extents, cap_radius, n) < 0.f) {
        const glm::vec3 lp = glm::mix(sa, sb, best_u);
        const glm::vec3 c  = glm::clamp(lp, bmin, bmax);
        glm::vec3       ln = lp - c;
        if (glm::length(ln) < 1e-9f) ln = glm::vec3(0.f, 0.f, 1.f);
        else ln = glm::normalize(ln);
        out_normal = orient * ln;
    } else {
        out_normal = n;
    }

    return hit_t;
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
