#pragma once

// ============================================================================
// pbd/components.h — all ECS component structs for ofxPBD
// ============================================================================
// All components live in namespace pbd.
// The entt::registry IS the physics world — no central world object.
//
// Entity types:
//   particle entity   — has pbd::particle; the fundamental simulation unit
//   body entity       — has pbd::cloth_body / rope_body / soft_body; owns lists
//                       of particle + constraint entities
//   constraint entity — has one constraint component; solved each substep
//   collider entity   — has one collider component; checked in broadphase
// ============================================================================

#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>
#include <entt/entity/entity.hpp>
#include <entt/entity/registry.hpp>
#include <vector>
#include <array>

namespace pbd {

// ============================================================================
// Particle — the fundamental simulation unit
// ============================================================================

struct particle {
    glm::vec3 position;
    glm::vec3 prev_position;
    glm::vec3 velocity     { 0.f, 0.f, 0.f };
    float     inv_mass     = 1.0f;   // 0 = pinned / static
    int       body_id      = -1;     // shared ID for all particles of one body;
                                     // used by broadphase to skip intra-body pairs
};

// Marks a particle as kinematic — position driven externally each frame.
// The solver skips force integration but still resolves constraints against it.
struct kinematic_tag {};

// ============================================================================
// Body type markers  (one per logical body entity)
// ============================================================================

struct cloth_body {
    int   cols;
    int   rows;
    float spacing;
    std::vector<entt::entity> particles;    // row-major [r*cols + c]
    std::vector<entt::entity> constraints;  // all constraint entities owned by this body
};

struct rope_body {
    std::vector<entt::entity> particles;
    std::vector<entt::entity> constraints;
};

struct soft_body {
    std::vector<entt::entity> particles;
    std::vector<entt::entity> constraints;
};

// Pseudo-rigid assembly: stiff distance links between particles.
// Use with hinge_constraint at the root for base spring / sway.
// tip_particle is the free end; root is often pinned.
struct rigid_body {
    std::vector<entt::entity> particles;
    std::vector<entt::entity> constraints;   // distance + hinge entities
    entt::entity root_particle = entt::null;
    entt::entity tip_particle  = entt::null;
};

// Wheeled assembly: frame particles + sprung wheels + optional engine mass.
struct vehicle_body {
    entt::entity fl_hub = entt::null;
    entt::entity fr_hub = entt::null;
    entt::entity rl_hub = entt::null;
    entt::entity rr_hub = entt::null;
    entt::entity fl_wheel = entt::null;
    entt::entity fr_wheel = entt::null;
    entt::entity rl_wheel = entt::null;
    entt::entity rr_wheel = entt::null;
    entt::entity center   = entt::null;
    entt::entity engine   = entt::null;
    entt::entity engine_weld = entt::null;  // fixed_constraint center → engine
    entt::entity fl_susp = entt::null;      // fixed_constraint hub → wheel (strut)
    entt::entity fr_susp = entt::null;
    entt::entity rl_susp = entt::null;
    entt::entity rr_susp = entt::null;
    std::vector<entt::entity> frame_particles;
    std::vector<entt::entity> constraints;
};

// Torus-rim assembly welded via fixed_constraint; colliders follow particles.
struct hoop_body {
    entt::entity mount_particle = entt::null;
    entt::entity rim_particle   = entt::null;
    entt::entity backboard      = entt::null;
    entt::entity rim_torus      = entt::null;
    std::vector<entt::entity> constraints;
};

// ============================================================================
// Constraint components  (each constraint is its own entity)
// ============================================================================

struct distance_constraint {
    entt::entity a, b;
    float rest_len;
    float compliance = 0.0f;   // 0 = perfectly rigid; larger = stretchier
};

// Dihedral bending — four particles forming two triangles that share edge (b,c).
// Triangle 1: (a, b, c)   Triangle 2: (d, b, c)
struct bend_constraint {
    entt::entity a, b, c, d;
    float rest_angle  = 0.0f;   // radians
    float compliance  = 1e-3f;
};

// Hinge / swing joint between anchor (often pinned) and child particle.
// Keeps |child - anchor| = rest_distance and pulls direction toward rest_direction.
// axis != 0  → rotation only in the plane perpendicular to axis (2D hinge).
// axis == 0  → 3D swing; optional max_swing_angle limits cone half-angle (rad).
// Weld: keeps (b.position - a.position) == rest_offset in world space.
struct fixed_constraint {
    entt::entity anchor = entt::null;
    entt::entity child  = entt::null;
    glm::vec3  rest_offset { 0.f };
    float      compliance  = 0.f;
};

struct hinge_constraint {
    entt::entity anchor = entt::null;
    entt::entity child  = entt::null;
    glm::vec3  rest_direction { 0.f, 1.f, 0.f };   // unit: anchor → child at rest
    float      rest_distance  = 1.f;
    glm::vec3  axis           { 0.f, 0.f, 0.f };   // zero = 3D swing toward rest_direction
    float      max_swing_angle = 0.f;              // 0 = no extra limit (only spring to rest)
    float      compliance     = 1e-3f;
};

// Tetrahedral volume preservation for soft bodies
struct volume_constraint {
    std::array<entt::entity, 4> verts;
    float rest_vol;
    float compliance = 1e-4f;
};

// ============================================================================
// Collider components
// ============================================================================

struct plane_collider {
    glm::vec3 normal      { 0.f, 1.f, 0.f };
    float     offset      = 0.f;     // signed distance from world origin along normal
    float     friction    = 0.3f;
    float     restitution = 0.2f;
};

struct sphere_collider {
    float     radius      = 0.5f;
    float     friction    = 0.3f;
    float     restitution = 0.4f;
    // If is_static == true  → position read from static_position.
    // If is_static == false → position read from the entity's pbd::particle.
    bool      is_static   = true;
    glm::vec3 static_position { 0.f, 0.f, 0.f };
};

struct box_collider {
    glm::vec3 half_extents      { 0.5f, 0.5f, 0.5f };
    float     friction          = 0.4f;
    float     restitution       = 0.1f;
    glm::vec3 static_position   { 0.f, 0.f, 0.f };
    glm::quat static_orientation{ 1.f, 0.f, 0.f, 0.f };
};

// Ring in the XZ plane (axis = world Y). major_radius = ring radius, minor_radius = tube.
struct torus_collider {
    glm::vec3 center          { 0.f, 0.f, 0.f };
    glm::vec3 axis            { 0.f, 1.f, 0.f };
    float     major_radius    = 0.5f;
    float     minor_radius    = 0.05f;
    float     friction        = 0.3f;
    float     restitution     = 0.7f;
};

// Static collider pose driven by a simulated particle each substep.
struct follows_particle {
    entt::entity target       = entt::null;
    glm::vec3    world_offset { 0.f };
};

// Capsule segment between two particles.
struct capsule_collider {
    entt::entity endpoint_a   = entt::null;
    entt::entity endpoint_b   = entt::null;
    float        radius       = 0.05f;
    float        friction     = 0.3f;
    float        restitution  = 0.2f;
};

// ============================================================================
// Collision layers — optional on any entity (particles, colliders, …)
// ============================================================================
struct collision_filter {
    uint16_t layer = 1u;    // bit I am on
    uint16_t mask  = 0xFFFFu; // bits I collide with
};

namespace collision {
    constexpr uint16_t kDefault = 1u;
    constexpr uint16_t kProjectile = 2u;
    constexpr uint16_t kDeformable = 4u;
    constexpr uint16_t kWorld   = 8u;

    inline bool canCollide(const collision_filter& a, const collision_filter& b)
    {
        return (a.layer & b.mask) != 0 && (b.layer & a.mask) != 0;
    }
}

inline collision_filter collision_filter_of(const entt::registry& reg, entt::entity e)
{
    if (auto* f = reg.try_get<collision_filter>(e)) return *f;
    return {};
}

// ============================================================================
// Global force components  (one entity each, read by the solver)
// ============================================================================

// Override per-scene gravity (default is {0, -9.81, 0} in SolverConfig).
struct gravity_override {
    glm::vec3 gravity { 0.f, -9.81f, 0.f };
};

// A wind impulse applied to every non-pinned particle each substep.
struct wind_force {
    glm::vec3 direction { 1.f, 0.f, 0.f };
    float     strength  = 0.f;
};

// Angular state for spinning particles. Opt-in via attachSpin().
//   inv_inertia = 5 / (2 * m * r²)  solid sphere
//   inv_inertia = 3 / (2 * m * r²)  hollow sphere
struct spin {
    glm::quat  orientation  = glm::quat(1.f, 0.f, 0.f, 0.f);
    glm::vec3  angular_vel  = glm::vec3(0.f);   // rad/s, world space
    float      inv_inertia  = 1.f;              // 1 / I
    float      magnus_scale = 0.003f;           // ρ_air · V factor: 0 = no curve
    float      ang_damping  = 0.995f;           // multiplier per substep
};

// ============================================================================
// Pin mode enum  (used by makeCloth factory)
// ============================================================================

enum class ClothPinMode {
    NONE,         // all particles free
    TOP_ROW,      // entire top row pinned (inv_mass = 0)
    TOP_CORNERS,  // only top-left and top-right corners pinned
};

} // namespace pbd
