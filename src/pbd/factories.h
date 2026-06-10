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
    if (auto* rigid = reg.try_get<rigid_body>(body)) {
        destroy_list(rigid->particles);
        destroy_list(rigid->constraints);
    }
    if (auto* hoop = reg.try_get<hoop_body>(body)) {
        destroy_list(hoop->constraints);
        if (reg.valid(hoop->mount_particle)) reg.destroy(hoop->mount_particle);
        if (reg.valid(hoop->rim_particle))   reg.destroy(hoop->rim_particle);
        if (reg.valid(hoop->backboard))      reg.destroy(hoop->backboard);
        if (reg.valid(hoop->rim_torus))      reg.destroy(hoop->rim_torus);
    }
    if (auto* veh = reg.try_get<vehicle_body>(body)) {
        destroy_list(veh->constraints);
        destroy_list(veh->frame_particles);
        auto destroy_wheel = [&](entt::entity w) {
            if (reg.valid(w)) reg.destroy(w);
        };
        destroy_wheel(veh->fl_wheel);
        destroy_wheel(veh->fr_wheel);
        destroy_wheel(veh->rl_wheel);
        destroy_wheel(veh->rr_wheel);
        if (reg.valid(veh->engine)) reg.destroy(veh->engine);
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
// Fixed / weld constraint
// ============================================================================

inline entt::entity makeFixedConstraint(entt::registry& reg,
                                          entt::entity anchor,
                                          entt::entity child,
                                          const glm::vec3& rest_offset,
                                          float compliance = 0.f)
{
    auto e  = reg.create();
    auto& f = reg.emplace<fixed_constraint>(e);
    f.anchor      = anchor;
    f.child       = child;
    f.rest_offset = rest_offset;
    f.compliance  = compliance;
    return e;
}

// ============================================================================
// Torus collider (optionally follows a particle)
// ============================================================================

inline entt::entity makeTorusCollider(entt::registry& reg,
                                       const glm::vec3& center,
                                       float major_radius,
                                       float minor_radius,
                                       entt::entity follow_target = entt::null,
                                       const glm::vec3& follow_offset = { 0.f, 0.f, 0.f },
                                       float friction    = 0.3f,
                                       float restitution = 0.7f)
{
    auto e  = reg.create();
    auto& t = reg.emplace<torus_collider>(e);
    t.center       = center;
    t.major_radius = major_radius;
    t.minor_radius = minor_radius;
    t.friction     = friction;
    t.restitution  = restitution;
    if (reg.valid(follow_target)) {
        auto& fp = reg.emplace<follows_particle>(e);
        fp.target       = follow_target;
        fp.world_offset = follow_offset;
    }
    return e;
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

inline entt::entity makeCapsuleCollider(entt::registry& reg,
                                           entt::entity endpoint_a,
                                           entt::entity endpoint_b,
                                           float radius,
                                           float friction    = 0.3f,
                                           float restitution = 0.2f)
{
    auto e   = reg.create();
    auto& cap = reg.emplace<capsule_collider>(e);
    cap.endpoint_a  = endpoint_a;
    cap.endpoint_b  = endpoint_b;
    cap.radius      = radius;
    cap.friction    = friction;
    cap.restitution = restitution;
    return e;
}

// ============================================================================
// attachSpin — add angular state to an existing particle (typically a ball).
// ============================================================================
// Hollow sphere: I = 2/3 * m * r².  Solid sphere: I = 2/5 * m * r².
inline spin& attachSpin(entt::registry& reg,
                         entt::entity e,
                         float mass,
                         float radius,
                         float magnus_scale = 0.003f,
                         float ang_damping  = 0.995f,
                         bool  hollow       = true)
{
    float I = hollow
        ? (2.f / 3.f) * mass * radius * radius
        : (2.f / 5.f) * mass * radius * radius;
    auto& sp        = reg.get_or_emplace<spin>(e);
    sp.inv_inertia  = I > 0.f ? 1.f / I : 0.f;
    sp.magnus_scale = magnus_scale;
    sp.ang_damping  = ang_damping;
    return sp;
}

// ============================================================================
// Hinge constraint factory
// ============================================================================

inline entt::entity makeHingeConstraint(entt::registry& reg,
                                           entt::entity anchor,
                                           entt::entity child,
                                           const glm::vec3& rest_direction,
                                           float rest_distance,
                                           float compliance      = 1e-3f,
                                           const glm::vec3& axis = { 0.f, 0.f, 0.f },
                                           float max_swing_angle = 0.f)
{
    auto e  = reg.create();
    auto& h = reg.emplace<hinge_constraint>(e);
    h.anchor          = anchor;
    h.child           = child;
    glm::vec3 rd      = rest_direction;
    float len         = glm::length(rd);
    h.rest_direction  = len > 1e-9f ? rd / len : glm::vec3(0.f, 1.f, 0.f);
    h.rest_distance   = rest_distance > 0.f ? rest_distance : len;
    h.compliance      = compliance;
    h.axis            = axis;
    h.max_swing_angle = max_swing_angle;
    return e;
}

// ============================================================================
// Rigid rod — 2 particles, stiff shaft + compliant base hinge
// ============================================================================
struct RigidRodConfig {
    float shaft_compliance  = 1e-10f;   // stretch stiffness along the rod
    float hinge_compliance  = 1e-3f;    // base spring / sway
    float inv_mass          = 0.1f;     // tip mass (root is pinned)
    glm::vec3 hinge_axis    { 0.f, 0.f, 0.f };  // 0 = 3D swing toward rest pose
    float max_swing_angle   = 0.5f;     // radians; 0 = no hard cone cap
};

inline entt::entity makeRigidRod(entt::registry& reg,
                                  const glm::vec3& base_pos,
                                  const glm::vec3& tip_pos,
                                  const RigidRodConfig& cfg = {})
{
    int bid = detail::next_body_id();

    auto body = reg.create();
    auto& rb  = reg.emplace<rigid_body>(body);

    rb.root_particle = make_particle(reg, base_pos, 0.f, bid);
    rb.tip_particle  = make_particle(reg, tip_pos, cfg.inv_mass, bid);
    rb.particles     = { rb.root_particle, rb.tip_particle };

    glm::vec3 delta = tip_pos - base_pos;
    float     len   = glm::length(delta);
    glm::vec3 rest_dir = len > 1e-9f ? delta / len : glm::vec3(0.f, 1.f, 0.f);
    if (len < 1e-9f) len = 1.f;

    {
        auto ce = reg.create();
        auto& dc = reg.emplace<distance_constraint>(ce);
        dc.a          = rb.root_particle;
        dc.b          = rb.tip_particle;
        dc.rest_len   = len;
        dc.compliance = cfg.shaft_compliance;
        rb.constraints.push_back(ce);
    }

    {
        auto he = makeHingeConstraint(reg,
            rb.root_particle, rb.tip_particle,
            rest_dir, len,
            cfg.hinge_compliance, cfg.hinge_axis, cfg.max_swing_angle);
        rb.constraints.push_back(he);
    }

    // Rod orientation on tip (pseudo rigid-body spin for rendering / future torque).
    float mass = cfg.inv_mass > 1e-9f ? 1.f / cfg.inv_mass : 10.f;
    float shaft_r = glm::length(delta) * 0.04f;
    if (shaft_r < 0.05f) shaft_r = 0.05f;
    auto& sp = attachSpin(reg, rb.tip_particle, mass, shaft_r, 0.f, 0.995f, true);
    if (len > 1e-9f) {
        glm::vec3 up(0.f, 1.f, 0.f);
        glm::vec3 dir = rest_dir;
        glm::vec3 axis = glm::cross(up, dir);
        float ang = std::acos(glm::clamp(glm::dot(up, dir), -1.f, 1.f));
        if (glm::length(axis) > 1e-9f)
            sp.orientation = glm::normalize(glm::angleAxis(ang, glm::normalize(axis)));
    }

    return body;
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
