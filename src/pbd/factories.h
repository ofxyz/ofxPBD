#pragma once

// ============================================================================
// pbd/factories.h — body and collider factory functions
// ============================================================================

#include "components.h"
#include <entt/entity/registry.hpp>
#include <glm/glm.hpp>
#include <vector>
#include <cmath>

namespace pbd {

// ============================================================================
// Internal helpers
// ============================================================================

namespace detail {
    inline int next_body_id() {
        static int counter = 0;
        return ++counter;
    }
}

inline entt::entity make_particle(entt::registry& reg,
                                   const glm::vec3& pos,
                                   float inv_mass,
                                   int body_id)
{
    auto e  = reg.create();
    auto& p = reg.emplace<particle>(e);
    p.position = p.prev_position = pos;
    p.velocity  = { 0.f, 0.f, 0.f };
    p.inv_mass  = inv_mass;
    p.body_id   = body_id;
    return e;
}

// ============================================================================
// destroyBody — destroy all particles + constraints owned by a body entity
// ============================================================================

inline void destroyBody(entt::registry& reg, entt::entity body)
{
    auto destroy_list = [&](const std::vector<entt::entity>& list) {
        for (auto e : list)
            if (reg.valid(e)) reg.destroy(e);
    };

    if (auto* cb = reg.try_get<cloth_body>(body)) {
        destroy_list(cb->particles);
        destroy_list(cb->constraints);
    }
    if (auto* rb = reg.try_get<rope_body>(body)) {
        destroy_list(rb->particles);
        destroy_list(rb->constraints);
    }
    if (auto* sb = reg.try_get<soft_body>(body)) {
        destroy_list(sb->particles);
        destroy_list(sb->constraints);
    }
    if (auto* rd = reg.try_get<ragdoll_body>(body)) {
        destroy_list(rd->particles);
        destroy_list(rd->constraints);
    }
    if (reg.valid(body)) reg.destroy(body);
}

// ============================================================================
// makeCloth — grid of particles + structural/shear/skip-1-bend constraints
// ============================================================================
// Particles are row-major [r * cols + c].
// Row 0 is the "top" row; it is pinned according to pin_mode.
// right_dir and down_dir define the cloth orientation in world space.

inline entt::entity makeCloth(entt::registry& reg,
                                int cols, int rows, float spacing,
                                const glm::vec3& origin,
                                const glm::vec3& right_dir = { 1.f, 0.f, 0.f },
                                const glm::vec3& down_dir  = { 0.f,-1.f, 0.f },
                                float inv_mass    = 1.0f,
                                ClothPinMode pin_mode = ClothPinMode::TOP_CORNERS)
{
    int bid = detail::next_body_id();

    auto body = reg.create();
    auto& cb  = reg.emplace<cloth_body>(body);
    cb.cols    = cols;
    cb.rows    = rows;
    cb.spacing = spacing;
    cb.particles.resize(cols * rows);

    // --- Particles ---
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            glm::vec3 pos = origin
                          + right_dir * (spacing * float(c))
                          + down_dir  * (spacing * float(r));

            float im = inv_mass;
            if (r == 0) {
                if (pin_mode == ClothPinMode::TOP_ROW)
                    im = 0.f;
                else if (pin_mode == ClothPinMode::TOP_CORNERS && (c == 0 || c == cols - 1))
                    im = 0.f;
            }

            cb.particles[r * cols + c] = make_particle(reg, pos, im, bid);
        }
    }

    auto add_dist = [&](int idxA, int idxB, float compliance) {
        auto ce = reg.create();
        auto& dc = reg.emplace<distance_constraint>(ce);
        dc.a        = cb.particles[idxA];
        dc.b        = cb.particles[idxB];
        dc.rest_len = glm::distance(
            reg.get<particle>(dc.a).position,
            reg.get<particle>(dc.b).position);
        dc.compliance = compliance;
        cb.constraints.push_back(ce);
    };

    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            int idx = r * cols + c;

            // Structural horizontal
            if (c + 1 < cols) add_dist(idx, idx + 1, 0.f);
            // Structural vertical
            if (r + 1 < rows) add_dist(idx, idx + cols, 0.f);
            // Shear diagonals
            if (c + 1 < cols && r + 1 < rows) {
                add_dist(idx,           idx + cols + 1, 1e-6f);
                add_dist(idx + 1,       idx + cols,     1e-6f);
            }
            // Skip-1 bend horizontal
            if (c + 2 < cols) add_dist(idx, idx + 2, 1e-3f);
            // Skip-1 bend vertical
            if (r + 2 < rows) add_dist(idx, idx + 2 * cols, 1e-3f);
        }
    }

    return body;
}

// ============================================================================
// makeRope — chain of particles + distance constraints
// ============================================================================
// points[0] is pinned by default.  Pass inv_mass_first = inv_mass to free it.

inline entt::entity makeRope(entt::registry& reg,
                               const std::vector<glm::vec3>& points,
                               float compliance      = 0.f,
                               float inv_mass        = 1.0f,
                               float inv_mass_first  = 0.f)
{
    int bid  = detail::next_body_id();
    auto body = reg.create();
    auto& rb  = reg.emplace<rope_body>(body);
    rb.particles.reserve(points.size());

    for (std::size_t i = 0; i < points.size(); ++i) {
        float im = (i == 0) ? inv_mass_first : inv_mass;
        rb.particles.push_back(make_particle(reg, points[i], im, bid));
    }

    for (std::size_t i = 0; i + 1 < rb.particles.size(); ++i) {
        float len = glm::distance(points[i], points[i + 1]);
        auto  ce  = reg.create();
        auto& dc  = reg.emplace<distance_constraint>(ce);
        dc.a          = rb.particles[i];
        dc.b          = rb.particles[i + 1];
        dc.rest_len   = len;
        dc.compliance = compliance;
        rb.constraints.push_back(ce);
    }

    return body;
}

// ============================================================================
// makeSoftSphere — octahedral particle cluster + distance + volume constraints
// ============================================================================

inline entt::entity makeSoftSphere(entt::registry& reg,
                                    const glm::vec3& center,
                                    float radius,
                                    float vol_compliance  = 1e-4f,
                                    float dist_compliance = 0.f)
{
    int bid   = detail::next_body_id();
    auto body = reg.create();
    auto& sb  = reg.emplace<soft_body>(body);

    // 7 particles: center + 6 octahedral surface
    std::vector<glm::vec3> positions = {
        center,
        center + glm::vec3( radius, 0.f,   0.f),
        center + glm::vec3(-radius, 0.f,   0.f),
        center + glm::vec3( 0.f,  radius,  0.f),
        center + glm::vec3( 0.f, -radius,  0.f),
        center + glm::vec3( 0.f,  0.f,  radius),
        center + glm::vec3( 0.f,  0.f, -radius),
    };

    sb.particles.reserve(7);
    for (int i = 0; i < 7; ++i)
        sb.particles.push_back(make_particle(reg, positions[i], 1.0f, bid));

    auto add_dist = [&](int a, int b) {
        float len = glm::distance(positions[a], positions[b]);
        auto  ce  = reg.create();
        auto& dc  = reg.emplace<distance_constraint>(ce);
        dc.a = sb.particles[a]; dc.b = sb.particles[b];
        dc.rest_len = len; dc.compliance = dist_compliance;
        sb.constraints.push_back(ce);
    };

    // Center to each surface particle
    for (int i = 1; i <= 6; ++i) add_dist(0, i);
    // Surface pairs (equatorial edges of the octahedron)
    for (auto [a,b] : std::initializer_list<std::pair<int,int>>{
            {1,3},{1,4},{1,5},{1,6},
            {2,3},{2,4},{2,5},{2,6},
            {3,5},{3,6},{4,5},{4,6}})
        add_dist(a, b);

    // 8 tetrahedral volume constraints (faces of the octahedron + center).
    // Vertex order chosen so every signed volume is POSITIVE (CCW winding from
    // outside): dot(p1-p0, cross(p2-p0, p3-p0)) / 6 > 0.
    // The 4 "swapped" entries below were reordered from the naïve combinations
    // to achieve this — mixing positive and negative signed volumes causes the
    // volume corrections to fight each other and diverge to NaN.
    for (auto tet : std::initializer_list<std::array<int,4>>{
            {0,1,3,5},{0,1,6,3},{0,1,5,4},{0,1,4,6},
            {0,2,5,3},{0,2,3,6},{0,2,4,5},{0,2,6,4}})
    {
        glm::vec3 p0 = positions[tet[0]], p1 = positions[tet[1]],
                  p2 = positions[tet[2]], p3 = positions[tet[3]];
        float vol = glm::dot(p1-p0, glm::cross(p2-p0, p3-p0)) / 6.f;
        auto  ce  = reg.create();
        auto& vc  = reg.emplace<volume_constraint>(ce);
        vc.verts       = { sb.particles[tet[0]], sb.particles[tet[1]],
                           sb.particles[tet[2]], sb.particles[tet[3]] };
        vc.rest_vol    = vol;
        vc.compliance  = vol_compliance;
        sb.constraints.push_back(ce);
    }

    // Attach sphere_collider to center particle for body-body interactions
    auto& sc       = reg.emplace<sphere_collider>(sb.particles[0]);
    sc.radius      = radius;
    sc.is_static   = false;
    sc.restitution = 0.4f;
    sc.friction    = 0.3f;

    return body;
}

// ============================================================================
// makeRagdoll — 15-particle humanoid skeleton
// ============================================================================
// base_pos is the midpoint between the two feet on the floor (y = 0 plane).
// The figure starts in a standing T-pose ~1.8 units tall.
// Sphere colliders are placed on the head and torso particles so cannon balls
// register satisfying hits on those large targets.

inline entt::entity makeRagdoll(entt::registry& reg,
                                 const glm::vec3& base_pos,
                                 float inv_mass_feet = 0.f)   // 0 = feet pinned
{
    using D = ragdoll_body;
    int bid  = detail::next_body_id();
    auto body = reg.create();
    auto& rd  = reg.emplace<ragdoll_body>(body);

    // ---- Local joint positions (standing T-pose, feet at y≈0) ----
    glm::vec3 lp[D::COUNT];
    lp[D::HEAD]       = { 0.f,   1.72f,  0.f };
    lp[D::CHEST]      = { 0.f,   1.25f,  0.f };
    lp[D::HIPS]       = { 0.f,   0.85f,  0.f };
    lp[D::L_SHOULDER] = {-0.32f, 1.25f,  0.f };
    lp[D::R_SHOULDER] = { 0.32f, 1.25f,  0.f };
    lp[D::L_ELBOW]    = {-0.38f, 0.88f,  0.f };
    lp[D::R_ELBOW]    = { 0.38f, 0.88f,  0.f };
    lp[D::L_HAND]     = {-0.40f, 0.50f,  0.f };
    lp[D::R_HAND]     = { 0.40f, 0.50f,  0.f };
    lp[D::L_HIP]      = {-0.14f, 0.85f,  0.f };
    lp[D::R_HIP]      = { 0.14f, 0.85f,  0.f };
    lp[D::L_KNEE]     = {-0.16f, 0.45f,  0.f };
    lp[D::R_KNEE]     = { 0.16f, 0.45f,  0.f };
    lp[D::L_FOOT]     = {-0.16f, 0.05f,  0.f };
    lp[D::R_FOOT]     = { 0.16f, 0.05f,  0.f };

    // ---- Particle masses (heavier torso, lighter limbs) ----
    float im[D::COUNT];
    im[D::HEAD]       = 1.0f;
    im[D::CHEST]      = 0.5f;   // heavy torso
    im[D::HIPS]       = 0.5f;
    im[D::L_SHOULDER] = 1.0f;
    im[D::R_SHOULDER] = 1.0f;
    im[D::L_ELBOW]    = 1.4f;
    im[D::R_ELBOW]    = 1.4f;
    im[D::L_HAND]     = 2.0f;   // light hands
    im[D::R_HAND]     = 2.0f;
    im[D::L_HIP]      = 0.8f;
    im[D::R_HIP]      = 0.8f;
    im[D::L_KNEE]     = 1.2f;
    im[D::R_KNEE]     = 1.2f;
    im[D::L_FOOT]     = inv_mass_feet;
    im[D::R_FOOT]     = inv_mass_feet;

    rd.particles.resize(D::COUNT);
    for (int i = 0; i < D::COUNT; ++i)
        rd.particles[i] = make_particle(reg, base_pos + lp[i], im[i], bid);

    // ---- Sphere colliders on high-impact body parts ----
    // Head — satisfying large hit target
    { auto& sc = reg.emplace<sphere_collider>(rd.particles[D::HEAD]);
      sc.radius = 0.13f; sc.is_static = false;
      sc.restitution = 0.3f; sc.friction = 0.4f; }
    // Upper torso
    { auto& sc = reg.emplace<sphere_collider>(rd.particles[D::CHEST]);
      sc.radius = 0.13f; sc.is_static = false;
      sc.restitution = 0.2f; sc.friction = 0.5f; }
    // Hips
    { auto& sc = reg.emplace<sphere_collider>(rd.particles[D::HIPS]);
      sc.radius = 0.11f; sc.is_static = false;
      sc.restitution = 0.2f; sc.friction = 0.5f; }

    // ---- Constraints ----
    auto add_dist = [&](int a, int b, float compliance = 0.f) {
        float len = glm::distance(base_pos + lp[a], base_pos + lp[b]);
        auto  ce  = reg.create();
        auto& dc  = reg.emplace<distance_constraint>(ce);
        dc.a = rd.particles[a]; dc.b = rd.particles[b];
        dc.rest_len = len; dc.compliance = compliance;
        rd.constraints.push_back(ce);
    };

    // Primary skeleton bones (rigid)
    add_dist(D::HEAD,       D::CHEST);
    add_dist(D::CHEST,      D::HIPS);
    add_dist(D::CHEST,      D::L_SHOULDER);
    add_dist(D::CHEST,      D::R_SHOULDER);
    add_dist(D::HIPS,       D::L_HIP);
    add_dist(D::HIPS,       D::R_HIP);
    add_dist(D::L_SHOULDER, D::L_ELBOW);
    add_dist(D::L_ELBOW,    D::L_HAND);
    add_dist(D::R_SHOULDER, D::R_ELBOW);
    add_dist(D::R_ELBOW,    D::R_HAND);
    add_dist(D::L_HIP,      D::L_KNEE);
    add_dist(D::L_KNEE,     D::L_FOOT);
    add_dist(D::R_HIP,      D::R_KNEE);
    add_dist(D::R_KNEE,     D::R_FOOT);

    // Cross constraints — maintain torso shape and shoulder/hip width.
    // Slightly soft (1e-5) so limbs still flop naturally on big impacts.
    add_dist(D::L_SHOULDER, D::R_SHOULDER, 1e-5f);  // clavicle span
    add_dist(D::L_HIP,      D::R_HIP,      1e-5f);  // pelvis span
    add_dist(D::HEAD,       D::L_SHOULDER, 1e-5f);  // prevent head flop
    add_dist(D::HEAD,       D::R_SHOULDER, 1e-5f);
    add_dist(D::CHEST,      D::L_HIP,      1e-5f);  // torso twist stiffness
    add_dist(D::CHEST,      D::R_HIP,      1e-5f);

    return body;
}

// ============================================================================
// makeSoftTetra — regular tetrahedron soft body (4 particles, visible mesh)
// ============================================================================
// Particles lie on a sphere of the given radius, inscribed in a regular
// tetrahedron.  The 4 triangular faces are easily rendered as an ofMesh,
// making deformation much more obvious than a sphere approximation.

inline entt::entity makeSoftTetra(entt::registry& reg,
                                   const glm::vec3& center,
                                   float radius,
                                   float vol_compliance  = 5e-4f,
                                   float dist_compliance = 0.f)
{
    int bid   = detail::next_body_id();
    auto body = reg.create();
    auto& sb  = reg.emplace<soft_body>(body);

    // Regular tetrahedron vertices inscribed in a sphere of `radius`.
    // All four vertices are distance `radius` from the centre.
    //   v0 = top,  v1 = front-right,  v2 = back-left,  v3 = back-right
    const float s2  = std::sqrt(2.f);
    const float s23 = std::sqrt(2.f / 3.f);   // ≈ 0.8165
    std::vector<glm::vec3> positions = {
        center + radius * glm::vec3( 0.f,          1.f,          0.f),
        center + radius * glm::vec3( 2.f*s2/3.f,  -1.f/3.f,     0.f),
        center + radius * glm::vec3(-s2/3.f,       -1.f/3.f,     s23),
        center + radius * glm::vec3(-s2/3.f,       -1.f/3.f,    -s23),
    };

    sb.particles.reserve(4);
    for (const auto& pos : positions)
        sb.particles.push_back(make_particle(reg, pos, 1.0f, bid));

    // 6 edge constraints (all 4-choose-2 pairs = 6 edges of the tetrahedron)
    auto add_dist = [&](int a, int b) {
        float len = glm::distance(positions[a], positions[b]);
        auto  ce  = reg.create();
        auto& dc  = reg.emplace<distance_constraint>(ce);
        dc.a = sb.particles[a]; dc.b = sb.particles[b];
        dc.rest_len = len; dc.compliance = dist_compliance;
        sb.constraints.push_back(ce);
    };
    add_dist(0,1); add_dist(0,2); add_dist(0,3);
    add_dist(1,2); add_dist(1,3); add_dist(2,3);

    // 1 volume constraint — signed volume is positive for this vertex order
    {
        glm::vec3 d1 = positions[1]-positions[0];
        glm::vec3 d2 = positions[2]-positions[0];
        glm::vec3 d3 = positions[3]-positions[0];
        float vol = std::abs(glm::dot(d1, glm::cross(d2, d3))) / 6.f;
        auto  ce  = reg.create();
        auto& vc  = reg.emplace<volume_constraint>(ce);
        vc.verts     = { sb.particles[0], sb.particles[1],
                         sb.particles[2], sb.particles[3] };
        vc.rest_vol  = vol;
        vc.compliance = vol_compliance;
        sb.constraints.push_back(ce);
    }

    return body;
}

// ============================================================================
// Static collider factories
// ============================================================================

inline entt::entity makeStaticPlane(entt::registry& reg,
                                     const glm::vec3& normal  = { 0.f, 1.f, 0.f },
                                     float offset   = 0.f,
                                     float friction = 0.3f,
                                     float restitution = 0.2f)
{
    auto e  = reg.create();
    auto& c = reg.emplace<plane_collider>(e);
    c.normal      = glm::normalize(normal);
    c.offset      = offset;
    c.friction    = friction;
    c.restitution = restitution;
    return e;
}

inline entt::entity makeStaticBox(entt::registry& reg,
                                   const glm::vec3& center,
                                   const glm::vec3& half_extents,
                                   const glm::quat& orient   = { 1.f, 0.f, 0.f, 0.f },
                                   float friction    = 0.4f,
                                   float restitution = 0.1f)
{
    auto e  = reg.create();
    auto& c = reg.emplace<box_collider>(e);
    c.half_extents      = half_extents;
    c.static_position   = center;
    c.static_orientation= orient;
    c.friction          = friction;
    c.restitution       = restitution;
    return e;
}

inline entt::entity makeStaticSphere(entt::registry& reg,
                                      const glm::vec3& center,
                                      float radius,
                                      float friction    = 0.3f,
                                      float restitution = 0.3f)
{
    auto e  = reg.create();
    auto& c = reg.emplace<sphere_collider>(e);
    c.radius          = radius;
    c.is_static       = true;
    c.static_position = center;
    c.friction        = friction;
    c.restitution     = restitution;
    return e;
}

// ============================================================================
// makeDynamicSphere — a single-particle sphere that flies and collides
// ============================================================================

inline entt::entity makeDynamicSphere(entt::registry& reg,
                                       const glm::vec3& center,
                                       float radius,
                                       float inv_mass = 1.0f,
                                       const glm::vec3& initial_velocity = { 0.f, 0.f, 0.f })
{
    int bid = detail::next_body_id();
    auto e  = reg.create();

    auto& p         = reg.emplace<particle>(e);
    p.position      = p.prev_position = center;
    p.velocity      = initial_velocity;
    p.inv_mass      = inv_mass;
    p.body_id       = bid;

    auto& sc        = reg.emplace<sphere_collider>(e);
    sc.radius       = radius;
    sc.is_static    = false;
    sc.restitution  = 0.5f;
    sc.friction     = 0.2f;

    return e;
}

} // namespace pbd
