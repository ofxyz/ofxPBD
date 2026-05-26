#pragma once

// ============================================================================
// pbd/broadphase.h — collision detection and resolution
// ============================================================================
// resolve_collisions() is called once per substep inside the solver.
// It performs:
//   1. All particles vs static plane/sphere/box colliders (one-sided)
//   2. All non-sphere particles vs dynamic sphere colliders (two-sided)
//   3. Dynamic sphere vs dynamic sphere pairs (two-sided, each pair once)
// ============================================================================

#include "components.h"
#include "constraints.h"
#include <entt/entity/registry.hpp>
#include <vector>

namespace pbd {

inline void resolve_collisions(entt::registry& reg)
{
    // ---- Gather static colliders ----------------------------------------
    struct PlaneInfo  { plane_collider  col; };
    struct StaticSphInfo { glm::vec3 center; sphere_collider col; };
    struct StaticBoxInfo { glm::vec3 center; glm::quat orient; box_collider col; };

    std::vector<PlaneInfo>    planes;
    std::vector<StaticSphInfo> static_spheres;
    std::vector<StaticBoxInfo>  static_boxes;

    reg.view<plane_collider>().each([&](auto, const plane_collider& c) {
        planes.push_back({ c });
    });

    reg.view<sphere_collider>().each([&](auto, const sphere_collider& sc) {
        if (sc.is_static)
            static_spheres.push_back({ sc.static_position, sc });
    });

    reg.view<box_collider>().each([&](auto, const box_collider& bc) {
        static_boxes.push_back({ bc.static_position, bc.static_orientation, bc });
    });

    // ---- Gather dynamic sphere colliders ---------------------------------
    struct DynSphInfo { entt::entity entity; sphere_collider col; };
    std::vector<DynSphInfo> dyn_spheres;

    reg.view<sphere_collider>().each([&](auto e, const sphere_collider& sc) {
        if (!sc.is_static)
            dyn_spheres.push_back({ e, sc });
    });

    // ---- Pass 1: every particle vs static colliders ---------------------
    reg.view<particle>().each([&](auto e, particle& p) {
        if (p.inv_mass < 1e-9f) return;

        // If this particle carries a sphere_collider, offset the plane by its
        // radius so the sphere *surface* (not its centre) rests on the plane.
        float sph_r = 0.f;
        if (auto* sc = reg.try_get<sphere_collider>(e); sc && !sc->is_static)
            sph_r = sc->radius;

        for (auto& pl : planes)
            solve_plane_contact(p, pl.col, sph_r);

        for (auto& sp : static_spheres)
            solve_sphere_contact_static(p, sp.center, sp.col);

        for (auto& bx : static_boxes)
            solve_box_contact(p, bx.center, bx.orient, bx.col);
    });

    // ---- Pass 2: non-sphere particles vs dynamic spheres (two-body) -----
    for (auto& ds : dyn_spheres) {
        auto* sp = reg.try_get<particle>(ds.entity);
        if (!sp) continue;

        // Dynamic sphere itself vs static colliders (already done in pass 1
        // because it has a pbd::particle, but only if inv_mass > 0)

        // Check all other particles against this sphere
        reg.view<particle>().each([&](auto e, particle& p) {
            if (e == ds.entity) return;                           // self
            if (p.inv_mass < 1e-9f && sp->inv_mass < 1e-9f) return;
            // Skip intra-body pairs — particles of the same body are held
            // together by constraints, not by collision.
            if (p.body_id != -1 && p.body_id == sp->body_id) return;
            // Skip other dynamic-sphere particles here; handled in pass 3.
            if (reg.all_of<sphere_collider>(e) && !reg.get<sphere_collider>(e).is_static)
                return;

            solve_sphere_contact_two_body(p, *sp, ds.col.radius,
                                           ds.col.restitution, ds.col.friction);
        });
    }

    // ---- Pass 3: dynamic sphere vs dynamic sphere (each pair once) ------
    for (std::size_t i = 0; i < dyn_spheres.size(); ++i) {
        for (std::size_t j = i + 1; j < dyn_spheres.size(); ++j) {
            auto* pi = reg.try_get<particle>(dyn_spheres[i].entity);
            auto* pj = reg.try_get<particle>(dyn_spheres[j].entity);
            if (!pi || !pj) continue;
            // Skip intra-body pairs (e.g. head + chest on the same ragdoll).
            if (pi->body_id != -1 && pi->body_id == pj->body_id) continue;

            float combined = dyn_spheres[i].col.radius + dyn_spheres[j].col.radius;
            float rest = (dyn_spheres[i].col.restitution + dyn_spheres[j].col.restitution) * 0.5f;
            float fric = (dyn_spheres[i].col.friction    + dyn_spheres[j].col.friction)    * 0.5f;
            solve_sphere_contact_two_body(*pi, *pj, combined, rest, fric);
        }
    }
}

} // namespace pbd
