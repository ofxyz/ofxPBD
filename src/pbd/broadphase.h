#pragma once

// ============================================================================
// pbd/broadphase.h — collision detection and resolution
// ============================================================================
// resolve_collisions() is called once per substep inside the solver.
//   Pass 1a — segment CCD vs static boxes (rope/cloth strands vs backboard)
//   Pass 1  — particles vs static colliders
//   Pass 1b — dynamic spheres vs chain/cloth segment capsules (CCD + discrete)
//   Pass 2  — point particles vs dynamic spheres
//   Pass 3  — dynamic sphere pairs
//   Pass 4  — cloth/rope particle + segment self-collision
// ============================================================================

#include "components.h"
#include "constraints.h"
#include "ccd.h"
#include <entt/entity/registry.hpp>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace pbd {

inline bool capsule_covers_endpoints(const entt::registry& reg,
                                      entt::entity a,
                                      entt::entity b)
{
    bool found = false;
    reg.view<capsule_collider>().each([&](auto, const capsule_collider& cap) {
        if ((cap.endpoint_a == a && cap.endpoint_b == b) ||
            (cap.endpoint_a == b && cap.endpoint_b == a))
            found = true;
    });
    return found;
}

// Build capsule segments from cloth grids, ropes, rigid chains, and capsule_collider entities.
inline void gather_body_capsules(entt::registry& reg,
                                  std::vector<capsule_segment>& out,
                                  float default_rope_radius = 0.012f,
                                  float point_probe_radius  = 0.04f)
{
    auto add_chain = [&](const std::vector<entt::entity>& parts,
                          float default_r,
                          int body_key,
                          uint8_t kind) {
        for (std::size_t i = 0; i + 1 < parts.size(); ++i) {
            auto* pa = reg.try_get<particle>(parts[i]);
            auto* pb = reg.try_get<particle>(parts[i + 1]);
            if (!pa || !pb) continue;
            float r = default_r;
            if (auto* sca = reg.try_get<sphere_collider>(parts[i]); sca && !sca->is_static)
                r = std::max(r, sca->radius);
            if (auto* scb = reg.try_get<sphere_collider>(parts[i + 1]); scb && !scb->is_static)
                r = std::max(r, scb->radius);
            out.push_back({ pa->position, pb->position, r, parts[i], parts[i + 1],
                            body_key, int(i), kind });
        }
    };

    reg.view<cloth_body>().each([&](entt::entity body_e, const cloth_body& cb) {
        const int body_key = int(entt::to_integral(body_e));
        const float seg_r = std::max(point_probe_radius * 0.5f, cb.spacing * 0.25f);
        for (int r = 0; r < cb.rows; ++r) {
            for (int c = 0; c < cb.cols; ++c) {
                const int idx = r * cb.cols + c;
                auto* pa = reg.try_get<particle>(cb.particles[idx]);
                if (!pa) continue;
                if (c + 1 < cb.cols) {
                    if (auto* pb = reg.try_get<particle>(cb.particles[idx + 1]))
                        out.push_back({ pa->position, pb->position, seg_r,
                                        cb.particles[idx], cb.particles[idx + 1],
                                        body_key, idx, capsule_body_kind::kCloth });
                }
                if (r + 1 < cb.rows) {
                    if (auto* pb = reg.try_get<particle>(cb.particles[idx + cb.cols]))
                        out.push_back({ pa->position, pb->position, seg_r,
                                        cb.particles[idx], cb.particles[idx + cb.cols],
                                        body_key, idx + cb.cols * cb.rows,
                                        capsule_body_kind::kCloth });
                }
            }
        }
    });

    reg.view<rigid_body>().each([&](entt::entity body_e, const rigid_body& rb) {
        if (rb.particles.size() == 2 &&
            capsule_covers_endpoints(reg, rb.particles[0], rb.particles[1]))
            return;
        add_chain(rb.particles, default_rope_radius,
                  int(entt::to_integral(body_e)), capsule_body_kind::kRigid);
    });

    reg.view<rope_body>().each([&](entt::entity body_e, const rope_body& rb) {
        add_chain(rb.particles, default_rope_radius,
                  int(entt::to_integral(body_e)), capsule_body_kind::kRope);
    });

    reg.view<capsule_collider>().each([&](entt::entity body_e, const capsule_collider& cap) {
        auto* pa = reg.try_get<particle>(cap.endpoint_a);
        auto* pb = reg.try_get<particle>(cap.endpoint_b);
        if (pa && pb)
            out.push_back({ pa->position, pb->position, cap.radius,
                            cap.endpoint_a, cap.endpoint_b,
                            int(entt::to_integral(body_e)), 0,
                            capsule_body_kind::kCollider });
    });
}

inline void repel_particles(particle& pa, particle& pb, float min_dist)
{
    glm::vec3 diff  = pa.position - pb.position;
    float     dist2 = glm::dot(diff, diff);
    const float min2 = min_dist * min_dist;
    if (dist2 >= min2 || dist2 < 1e-18f) return;

    float     dist = std::sqrt(dist2);
    glm::vec3 n    = diff / dist;
    float     pen  = min_dist - dist;
    float     w    = pa.inv_mass + pb.inv_mass;
    if (w < 1e-9f) return;

    float lambda = pen / w;
    pa.position += n * (lambda * pa.inv_mass);
    pb.position -= n * (lambda * pb.inv_mass);
}

inline bool segment_pair_skip(const capsule_segment& a, const capsule_segment& b)
{
    if (a.body_key != b.body_key) return false;
    const bool share = a.ea == b.ea || a.ea == b.eb || a.eb == b.ea || a.eb == b.eb;
    if (!share) return false;
    if (a.body_kind == capsule_body_kind::kRope || a.body_kind == capsule_body_kind::kRigid)
        return std::abs(a.edge_idx - b.edge_idx) <= 1;
    if (a.body_kind == capsule_body_kind::kCloth)
        return true;
    return false;
}

inline void resolve_segment_self_collision(entt::registry& reg,
                                            std::vector<capsule_segment>& segs)
{
    for (auto& s : segs) {
        if (auto* pa = reg.try_get<particle>(s.ea)) s.a = pa->position;
        if (auto* pb = reg.try_get<particle>(s.eb)) s.b = pb->position;
    }

    struct entry {
        uint32_t  idx;
        glm::vec3 mid;
    };

    std::vector<entry> items;
    items.reserve(segs.size());
    float cell = 0.02f;

    for (uint32_t i = 0; i < segs.size(); ++i) {
        const auto& s = segs[i];
        if (s.ea == entt::null || s.eb == entt::null) continue;
        // Cloth grids already use particle self-collision; segment repulsion here is
        // too stiff (1000+ edges × 4-particle corrections) and destabilises curtains.
        if (s.body_kind == capsule_body_kind::kCloth) continue;
        const float len = glm::length(s.b - s.a);
        cell            = std::max(cell, len + s.radius * 2.f);
        items.push_back({ i, 0.5f * (s.a + s.b) });
    }
    if (items.size() < 2) return;

    constexpr int kOffset = 512;
    auto cell_key = [&](int cx, int cy, int cz) -> uint64_t {
        return (uint64_t(uint32_t(cx + kOffset)) << 42)
             | (uint64_t(uint32_t(cy + kOffset)) << 21)
             |  uint64_t(uint32_t(cz + kOffset));
    };

    std::unordered_map<uint64_t, std::vector<uint32_t>> grid;
    grid.reserve(items.size() * 2);
    for (uint32_t i = 0; i < items.size(); ++i) {
        const glm::vec3& pos = items[i].mid;
        grid[cell_key(int(std::floor(pos.x / cell)),
                      int(std::floor(pos.y / cell)),
                      int(std::floor(pos.z / cell)))].push_back(i);
    }

    for (uint32_t ii = 0; ii < items.size(); ++ii) {
        const auto& si = segs[items[ii].idx];
        auto* pa = reg.try_get<particle>(si.ea);
        auto* pb = reg.try_get<particle>(si.eb);
        if (!pa || !pb) continue;

        const glm::vec3& pos = items[ii].mid;
        const int bx = int(std::floor(pos.x / cell));
        const int by = int(std::floor(pos.y / cell));
        const int bz = int(std::floor(pos.z / cell));
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    auto it = grid.find(cell_key(bx + dx, by + dy, bz + dz));
                    if (it == grid.end()) continue;
                    for (uint32_t jj : it->second) {
                        if (jj <= ii) continue;
                        const auto& sj = segs[items[jj].idx];
                        if (segment_pair_skip(si, sj)) continue;

                        auto* pc = reg.try_get<particle>(sj.ea);
                        auto* pd = reg.try_get<particle>(sj.eb);
                        if (!pc || !pd) continue;

                        repel_capsule_pair(*pa, *pb, *pc, *pd,
                            si.a, si.b, sj.a, sj.b, si.radius, sj.radius);
                    }
                }
            }
        }
    }
}

// Repel rope particles that are close in space but not adjacent on the same strand.
inline void resolve_rope_self_collision(entt::registry& reg, float spacing_scale = 0.4f)
{
    struct entry {
        particle* p;
        int         rope_id;
        int         index;
    };

    std::vector<entry> pts;
    int rope_id = 0;
    float cell  = 0.02f;

    reg.view<rope_body>().each([&](auto, const rope_body& rb) {
        for (int i = 0; i < (int)rb.particles.size(); ++i) {
            auto* p = reg.try_get<particle>(rb.particles[i]);
            if (!p) continue;
            pts.push_back({ p, rope_id, i });
            if (i + 1 < (int)rb.particles.size()) {
                if (auto* pn = reg.try_get<particle>(rb.particles[i + 1])) {
                    cell = std::max(cell, glm::length(pn->position - p->position));
                }
            }
        }
        ++rope_id;
    });

    if (pts.size() < 2) return;

    const float min_dist = std::max(cell, 1e-4f) * spacing_scale;

    constexpr int kOffset = 512;
    auto cell_key = [&](int cx, int cy, int cz) -> uint64_t {
        return (uint64_t(uint32_t(cx + kOffset)) << 42)
             | (uint64_t(uint32_t(cy + kOffset)) << 21)
             |  uint64_t(uint32_t(cz + kOffset));
    };

    std::unordered_map<uint64_t, std::vector<uint32_t>> grid;
    grid.reserve(pts.size() * 2);
    for (uint32_t i = 0; i < pts.size(); ++i) {
        const glm::vec3& pos = pts[i].p->position;
        grid[cell_key(int(std::floor(pos.x / cell)),
                      int(std::floor(pos.y / cell)),
                      int(std::floor(pos.z / cell)))].push_back(i);
    }

    for (uint32_t i = 0; i < pts.size(); ++i) {
        const glm::vec3& pos = pts[i].p->position;
        const int bx = int(std::floor(pos.x / cell));
        const int by = int(std::floor(pos.y / cell));
        const int bz = int(std::floor(pos.z / cell));
        for (int dz = -1; dz <= 1; ++dz) {
            for (int dy = -1; dy <= 1; ++dy) {
                for (int dx = -1; dx <= 1; ++dx) {
                    auto it = grid.find(cell_key(bx + dx, by + dy, bz + dz));
                    if (it == grid.end()) continue;
                    for (uint32_t j : it->second) {
                        if (j <= i) continue;
                        if (pts[i].rope_id == pts[j].rope_id &&
                            std::abs(pts[i].index - pts[j].index) <= 1)
                            continue;
                        repel_particles(*pts[i].p, *pts[j].p, min_dist);
                    }
                }
            }
        }
    }
}

// Repel cloth particles that are close in space but not neighbors on the mesh grid.
inline void resolve_cloth_self_collision(entt::registry& reg, float spacing_scale = 0.4f)
{
    struct entry {
        particle* p;
        int         r, c;
    };

    reg.view<cloth_body>().each([&](auto, const cloth_body& cb) {
        const int   n        = cb.cols * cb.rows;
        const float cell     = std::max(cb.spacing, 1e-4f);
        const float min_dist = cell * spacing_scale;

        std::vector<entry> pts;
        pts.reserve(std::size_t(n));
        for (int r = 0; r < cb.rows; ++r) {
            for (int c = 0; c < cb.cols; ++c) {
                auto* p = reg.try_get<particle>(cb.particles[r * cb.cols + c]);
                if (!p) continue;
                pts.push_back({ p, r, c });
            }
        }
        if (pts.size() < 2) return;

        constexpr int kOffset = 512;
        auto cell_key = [&](int cx, int cy, int cz) -> uint64_t {
            return (uint64_t(uint32_t(cx + kOffset)) << 42)
                 | (uint64_t(uint32_t(cy + kOffset)) << 21)
                 |  uint64_t(uint32_t(cz + kOffset));
        };

        std::unordered_map<uint64_t, std::vector<uint32_t>> grid;
        grid.reserve(pts.size() * 2);
        for (uint32_t i = 0; i < pts.size(); ++i) {
            const glm::vec3& pos = pts[i].p->position;
            grid[cell_key(int(std::floor(pos.x / cell)),
                          int(std::floor(pos.y / cell)),
                          int(std::floor(pos.z / cell)))].push_back(i);
        }

        for (uint32_t i = 0; i < pts.size(); ++i) {
            const glm::vec3& pos = pts[i].p->position;
            const int bx = int(std::floor(pos.x / cell));
            const int by = int(std::floor(pos.y / cell));
            const int bz = int(std::floor(pos.z / cell));
            for (int dz = -1; dz <= 1; ++dz) {
                for (int dy = -1; dy <= 1; ++dy) {
                    for (int dx = -1; dx <= 1; ++dx) {
                        auto it = grid.find(cell_key(bx + dx, by + dy, bz + dz));
                        if (it == grid.end()) continue;
                        for (uint32_t j : it->second) {
                            if (j <= i) continue;
                            if (std::abs(pts[i].r - pts[j].r) <= 1 &&
                                std::abs(pts[i].c - pts[j].c) <= 1)
                                continue;
                            repel_particles(*pts[i].p, *pts[j].p, min_dist);
                        }
                    }
                }
            }
        }
    });
}

inline void resolve_collisions(entt::registry& reg,
                                float sdt = 0.f,
                                bool enable_ccd = true,
                                float ccd_skin = 1e-4f,
                                float ccd_point_radius = 0.04f,
                                bool enable_cloth_self = true,
                                float cloth_self_scale = 0.4f,
                                bool resolve_self_collision = true,
                                bool resolve_deformable = true)
{
    update_followed_colliders(reg);

    // ---- Gather static colliders ----------------------------------------
    struct PlaneInfo     { entt::entity entity; plane_collider col; };
    struct StaticSphInfo { entt::entity entity; glm::vec3 center; sphere_collider col; };
    struct StaticBoxInfo { entt::entity entity; glm::vec3 center; glm::quat orient; box_collider col; };
    struct TorusInfo     { entt::entity entity; torus_collider col; };
    struct CapsuleInfo   { entt::entity entity; glm::vec3 a, b; capsule_collider col; };

    std::vector<PlaneInfo>     planes;
    std::vector<StaticSphInfo> static_spheres;
    std::vector<StaticBoxInfo> static_boxes;
    std::vector<TorusInfo>     tori;
    std::vector<CapsuleInfo>   capsules;

    reg.view<plane_collider>().each([&](auto e, const plane_collider& c) {
        planes.push_back({ e, c });
    });

    reg.view<sphere_collider>().each([&](auto e, const sphere_collider& sc) {
        if (sc.is_static)
            static_spheres.push_back({ e, sc.static_position, sc });
    });

    reg.view<box_collider>().each([&](auto e, const box_collider& bc) {
        static_boxes.push_back({ e, bc.static_position, bc.static_orientation, bc });
    });

    reg.view<torus_collider>().each([&](auto e, const torus_collider& tc) {
        tori.push_back({ e, tc });
    });

    reg.view<capsule_collider>().each([&](auto e, const capsule_collider& cap) {
        auto* pa = reg.try_get<particle>(cap.endpoint_a);
        auto* pb = reg.try_get<particle>(cap.endpoint_b);
        if (pa && pb)
            capsules.push_back({ e, pa->position, pb->position, cap });
    });

    std::vector<plane_collider> plane_cols;
    plane_cols.reserve(planes.size());
    for (auto& pl : planes) plane_cols.push_back(pl.col);

    std::vector<glm::vec3> box_centers;
    std::vector<glm::quat> box_orients;
    std::vector<box_collider> box_cols;
    box_centers.reserve(static_boxes.size());
    box_orients.reserve(static_boxes.size());
    box_cols.reserve(static_boxes.size());
    for (auto& bx : static_boxes) {
        box_centers.push_back(bx.center);
        box_orients.push_back(bx.orient);
        box_cols.push_back(bx.col);
    }

    std::vector<glm::vec3> sph_centers;
    std::vector<sphere_collider> sph_cols;
    sph_centers.reserve(static_spheres.size());
    sph_cols.reserve(static_spheres.size());
    for (auto& sp : static_spheres) {
        sph_centers.push_back(sp.center);
        sph_cols.push_back(sp.col);
    }

    std::vector<torus_collider> torus_cols;
    torus_cols.reserve(tori.size());
    for (auto& tr : tori)
        torus_cols.push_back(tr.col);

    // ---- Gather dynamic sphere colliders ---------------------------------
    struct DynSphInfo { entt::entity entity; sphere_collider col; };
    std::vector<DynSphInfo> dyn_spheres;

    reg.view<sphere_collider>().each([&](auto e, const sphere_collider& sc) {
        if (!sc.is_static)
            dyn_spheres.push_back({ e, sc });
    });

    std::vector<capsule_segment> body_capsules;
    gather_body_capsules(reg, body_capsules,
                         ccd_point_radius * 0.35f, ccd_point_radius);

    // Per-particle contact radius for cloth (≈ half spacing) — used in Pass 2, not tiny probe.
    std::unordered_map<uint32_t, float> cloth_particle_radius;
    reg.view<cloth_body>().each([&](auto, const cloth_body& cb) {
        const float pr = std::max(cb.spacing * 0.36f, 1e-4f);
        for (auto pe : cb.particles)
            cloth_particle_radius[entt::to_integral(pe)] = pr;
    });

    // ---- Pass 1a: segment CCD vs static boxes (net/cloth strands) -------
    if (enable_ccd && !body_capsules.empty()) {
        for (const auto& seg : body_capsules) {
            if (seg.ea == entt::null || seg.eb == entt::null) continue;

            auto* pa = reg.try_get<particle>(seg.ea);
            auto* pb = reg.try_get<particle>(seg.eb);
            if (!pa || !pb) continue;
            if (pa->inv_mass < 1e-9f && pb->inv_mass < 1e-9f) continue;

            const collision_filter fa = collision_filter_of(reg, seg.ea);
            const collision_filter fb = collision_filter_of(reg, seg.eb);

            const glm::vec3 a0 = pa->prev_position;
            const glm::vec3 a1 = pa->position;
            const glm::vec3 b0 = pb->prev_position;
            const glm::vec3 b1 = pb->position;

            float     best_t = 2.f;
            glm::vec3 best_n { 0.f, 1.f, 0.f };

            for (auto& bx : static_boxes) {
                const collision_filter bf = collision_filter_of(reg, bx.entity);
                if (!collision::canCollide(fa, bf) && !collision::canCollide(fb, bf))
                    continue;

                glm::vec3 n;
                float t = sweep_capsule_box_t(a0, a1, b0, b1, seg.radius,
                    bx.center, bx.orient, bx.col.half_extents, n);
                if (t >= 0.f && t < best_t) {
                    best_t = t;
                    best_n = n;
                }
            }

            if (best_t <= 1.f) {
                pa->position = a0 + (a1 - a0) * best_t + best_n * ccd_skin;
                pb->position = b0 + (b1 - b0) * best_t + best_n * ccd_skin;
                ccd_sync_prev_swept(*pa, a0, a1);
                ccd_sync_prev_swept(*pb, b0, b1);
            }
        }
    }

    // ---- Pass 1: every particle vs static colliders ---------------------
    reg.view<particle>().each([&](auto e, particle& p) {
        if (p.inv_mass < 1e-9f) return;

        // Per-particle sphere collider radius + contact material (when present).
        float sph_r    = 0.f;
        float sph_rest = 0.f;
        float sph_fric = 0.f;
        if (auto* sc = reg.try_get<sphere_collider>(e); sc && !sc->is_static) {
            sph_r    = sc->radius;
            sph_rest = sc->restitution;
            sph_fric = sc->friction;
        }

        // CCD: clamp motion to first hit along prev → predicted (before discrete solve).
        if (enable_ccd) {
            float ccd_r = sph_r > 1e-6f ? sph_r : ccd_point_radius;
            apply_ccd_sphere_particle(p, ccd_r,
                plane_cols, sph_centers, sph_cols,
                box_centers, box_orients, box_cols, torus_cols, sdt, ccd_skin);
        }

        // Optional spin — rolling friction at contacts.
        spin* sp_ptr = reg.try_get<spin>(e);
        const collision_filter pf = collision_filter_of(reg, e);

        for (auto& pl : planes) {
            if (!collision::canCollide(pf, collision_filter_of(reg, pl.entity))) continue;
            solve_plane_contact(p, pl.col, sph_r, sdt, sph_rest, sph_fric, sp_ptr);
        }

        for (auto& sp : static_spheres) {
            if (!collision::canCollide(pf, collision_filter_of(reg, sp.entity))) continue;
            solve_sphere_contact_static(
                p, sp.center, sp.col, sph_r, sdt, sph_rest, sph_fric, sp_ptr);
        }

        for (auto& bx : static_boxes) {
            if (!collision::canCollide(pf, collision_filter_of(reg, bx.entity))) continue;
            solve_box_contact(p, bx.center, bx.orient, bx.col, sph_r, sdt, sph_rest, sph_fric, sp_ptr);
        }

        for (auto& tr : tori) {
            if (!collision::canCollide(pf, collision_filter_of(reg, tr.entity))) continue;
            solve_torus_contact(p, tr.col, sph_r, sdt, sph_rest, sph_fric, sp_ptr);
        }

        for (auto& cap : capsules) {
            if (!collision::canCollide(pf, collision_filter_of(reg, cap.entity))) continue;
            solve_capsule_contact(p, cap.a, cap.b, cap.col, sph_r, sdt, sph_rest, sph_fric, sp_ptr);
        }
    });

    // ---- Pass 1b: dynamic spheres vs segment capsules (cloth, rope, rods) --
    if (resolve_deformable && !body_capsules.empty()) {
        for (auto& seg : body_capsules) {
            if (auto* pa = reg.try_get<particle>(seg.ea)) seg.a = pa->position;
            if (auto* pb = reg.try_get<particle>(seg.eb)) seg.b = pb->position;
        }
        for (auto& ds : dyn_spheres) {
            auto* p = reg.try_get<particle>(ds.entity);
            if (!p || p->inv_mass < 1e-9f) continue;
            spin* sp_ptr = reg.try_get<spin>(ds.entity);
            // Ropes/rods only — cloth uses Pass 2 with spacing-sized particle radius.
            std::vector<capsule_segment> rope_capsules;
            rope_capsules.reserve(body_capsules.size());
            for (const auto& seg : body_capsules) {
                // Collider capsules were already resolved in Pass 1.
                if (seg.body_kind == capsule_body_kind::kCloth ||
                    seg.body_kind == capsule_body_kind::kCollider)
                    continue;
                rope_capsules.push_back(seg);
            }

            if (enable_ccd && !rope_capsules.empty())
                apply_ccd_sphere_capsules(*p, ds.col.radius, rope_capsules, sdt, ccd_skin);

            const float contact_slop = contact_band_slop(ds.col.radius);
            for (const auto& seg : rope_capsules) {
                const glm::vec3 mid = 0.5f * (seg.a + seg.b);
                const float     reach = ds.col.radius + glm::length(seg.b - seg.a) * 0.5f
                                      + seg.radius + 0.25f;
                if (glm::length(p->position - mid) > reach) continue;

                const float gap = capsule_sphere_gap(p->position, ds.col.radius,
                    seg.a, seg.b, seg.radius);
                if (gap > contact_slop) continue;

                capsule_collider seg_mat;
                seg_mat.radius      = seg.radius;
                seg_mat.restitution = ds.col.restitution;
                seg_mat.friction    = ds.col.friction;
                auto* sa = (seg.ea != entt::null) ? reg.try_get<particle>(seg.ea) : nullptr;
                auto* sb = (seg.eb != entt::null) ? reg.try_get<particle>(seg.eb) : nullptr;
                if (sa && sb && (sa->inv_mass > 1e-9f || sb->inv_mass > 1e-9f)) {
                    solve_capsule_contact_two_body(*p, *sa, *sb, seg.a, seg.b, seg_mat,
                        ds.col.radius, sdt, ds.col.restitution, ds.col.friction, sp_ptr);
                } else {
                    solve_capsule_contact(*p, seg.a, seg.b, seg_mat,
                        ds.col.radius, sdt, ds.col.restitution, ds.col.friction, sp_ptr);
                }
            }
        }
    }

    // ---- Pass 2: non-sphere particles vs dynamic spheres (two-body) -----
    if (resolve_deformable) {
        for (auto& ds : dyn_spheres) {
            auto* sp = reg.try_get<particle>(ds.entity);
            if (!sp) continue;

            const collision_filter ball_filter = collision_filter_of(reg, ds.entity);

            reg.view<particle>().each([&](auto e, particle& p) {
                if (e == ds.entity) return;
                if (p.inv_mass < 1e-9f && sp->inv_mass < 1e-9f) return;
                if (p.body_id != -1 && p.body_id == sp->body_id) return;
                if (reg.all_of<sphere_collider>(e) && !reg.get<sphere_collider>(e).is_static)
                    return;
                if (!collision::canCollide(collision_filter_of(reg, e), ball_filter)) return;

                float probe_r = ccd_point_radius;
                float fric    = ds.col.friction;
                if (auto it = cloth_particle_radius.find(entt::to_integral(e));
                    it != cloth_particle_radius.end()) {
                    probe_r = it->second;
                    fric    = std::min(fric, 0.12f);
                }

                if (enable_ccd)
                    apply_ccd_sphere_pair(p, *sp, probe_r, ds.col.radius, sdt, ccd_skin);

                const float combined = ds.col.radius + probe_r;
                solve_sphere_contact_two_body(p, *sp, combined,
                                              ds.col.restitution, fric, sdt);
            });
        }
    }

    // ---- Pass 3: dynamic sphere vs dynamic sphere (each pair once) ------
    for (std::size_t i = 0; i < dyn_spheres.size(); ++i) {
        for (std::size_t j = i + 1; j < dyn_spheres.size(); ++j) {
            if (!collision::canCollide(
                    collision_filter_of(reg, dyn_spheres[i].entity),
                    collision_filter_of(reg, dyn_spheres[j].entity)))
                continue;

            auto* pi = reg.try_get<particle>(dyn_spheres[i].entity);
            auto* pj = reg.try_get<particle>(dyn_spheres[j].entity);
            if (!pi || !pj) continue;
            if (pi->body_id != -1 && pi->body_id == pj->body_id) continue;

            float combined = dyn_spheres[i].col.radius + dyn_spheres[j].col.radius;
            float rest = (dyn_spheres[i].col.restitution + dyn_spheres[j].col.restitution) * 0.5f;
            float fric = (dyn_spheres[i].col.friction    + dyn_spheres[j].col.friction)    * 0.5f;

            if (enable_ccd)
                apply_ccd_sphere_pair(*pi, *pj,
                    dyn_spheres[i].col.radius, dyn_spheres[j].col.radius, sdt, ccd_skin);

            solve_sphere_contact_two_body(*pi, *pj, combined, rest, fric, sdt);
        }
    }

    // ---- Pass 4: cloth/rope particle + rope segment self-collision ------
    if (enable_cloth_self && resolve_self_collision) {
        resolve_cloth_self_collision(reg, cloth_self_scale);
        resolve_rope_self_collision(reg, cloth_self_scale);
        resolve_segment_self_collision(reg, body_capsules);
    }
}

} // namespace pbd
