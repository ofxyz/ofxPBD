#pragma once

#include "ofMain.h"
#include "ofxPBD.h"
#include <glm/glm.hpp>
#include <cmath>
#include <vector>

struct car_terrain_settings {
    bool  enabled      = false;  // flat court by default so drive response is clear
    float amplitude    = 1.4f;
    float frequency    = 0.07f;
    int   octaves      = 3;
    float persistence  = 0.5f;
    float lacunarity   = 2.f;
    int   gridCells    = 32;   // mesh resolution per axis
    float extent       = 70.f; // half-size of terrain patch
    float bumpRadius   = 1.15f; // unused (legacy UI); colliders are heightfield-only
    float baseOffset   = 0.f;
};

inline float sampleTerrainHeight(float x, float z, const car_terrain_settings& t)
{
    if (!t.enabled) return t.baseOffset;

    float amp  = t.amplitude;
    float freq = t.frequency;
    float h    = 0.f;

    for (int o = 0; o < glm::clamp(t.octaves, 1, 6); ++o) {
        h += amp * std::sin(x * freq + 0.31f * float(o)) * std::cos(z * freq * 1.13f);
        h += amp * 0.55f * std::sin(x * freq * 2.17f + z * freq * 1.71f + float(o));
        amp  *= t.persistence;
        freq *= t.lacunarity;
    }
    return t.baseOffset + h;
}

inline glm::vec3 sampleTerrainNormal(float x, float z, const car_terrain_settings& t, float eps = 0.4f)
{
    float h  = sampleTerrainHeight(x, z, t);
    float hx = sampleTerrainHeight(x + eps, z, t) - h;
    float hz = sampleTerrainHeight(x, z + eps, t) - h;
    return glm::normalize(glm::vec3(-hx / eps, 1.f, -hz / eps));
}

// Hub height so wheels rest on the heightfield at spawn xz.
inline float vehicleHubHeightAt(const glm::vec3& spawnOrigin, const pbd::VehicleConfig& cfg,
                                const car_terrain_settings& t)
{
    const float ground = sampleTerrainHeight(spawnOrigin.x, spawnOrigin.z, t);
    return ground + cfg.wheelRadius + cfg.suspensionRest;
}

inline void drawTerrainMesh(const car_terrain_settings& t, bool wireframe)
{
    if (!t.enabled) return;

    const int   n    = glm::clamp(t.gridCells, 4, 80);
    const float step = (2.f * t.extent) / float(n);

    ofMesh mesh;
    mesh.setMode(OF_PRIMITIVE_TRIANGLES);

    auto idx = [&](int ix, int iz) { return ix * (n + 1) + iz; };

    const float eps = step * 0.5f;

    for (int ix = 0; ix <= n; ++ix) {
        for (int iz = 0; iz <= n; ++iz) {
            float x = -t.extent + step * float(ix);
            float z = -t.extent + step * float(iz);
            float y = sampleTerrainHeight(x, z, t);
            mesh.addVertex({ x, y, z });
            mesh.addNormal(sampleTerrainNormal(x, z, t, eps));
        }
    }

    for (int ix = 0; ix < n; ++ix) {
        for (int iz = 0; iz < n; ++iz) {
            int i00 = idx(ix, iz);
            int i10 = idx(ix + 1, iz);
            int i01 = idx(ix, iz + 1);
            int i11 = idx(ix + 1, iz + 1);
            mesh.addIndex(i00);
            mesh.addIndex(i10);
            mesh.addIndex(i11);
            mesh.addIndex(i00);
            mesh.addIndex(i11);
            mesh.addIndex(i01);
        }
    }

    ofPushStyle();
    ofEnableDepthTest();

    if (wireframe) {
        ofDisableLighting();
        ofNoFill();
        ofSetColor(165, 195, 230);
        ofSetLineWidth(1.5f);
        mesh.drawWireframe();
    } else {
        ofEnableLighting();
        ofEnableBlendMode(OF_BLENDMODE_ALPHA);

        ofLight key;
        key.setDirectional();
        key.setDiffuseColor(ofFloatColor(0.72f, 0.78f, 0.88f));
        key.setAmbientColor(ofFloatColor(0.38f, 0.42f, 0.52f));
        key.setPosition({ 55.f, 90.f, 45.f });
        key.enable();

        ofMaterial mat;
        mat.setDiffuseColor(ofFloatColor(0.55f, 0.62f, 0.74f));
        mat.setAmbientColor(ofFloatColor(0.32f, 0.38f, 0.48f));
        mat.setSpecularColor(ofFloatColor(0.12f, 0.14f, 0.18f));
        mat.setShininess(18.f);
        mat.begin();
        ofFill();
        mesh.drawFaces();
        mat.end();
        key.disable();
        ofDisableLighting();

        ofNoFill();
        ofSetColor(120, 145, 175, 160);
        ofSetLineWidth(1.f);
        mesh.drawWireframe();
    }

    ofSetLineWidth(1.f);
    ofPopStyle();
}

// One wheel vs local tangent plane; re-sample height after position fixes (slope contact).
inline void solveTerrainWheelParticle(pbd::particle& p,
                                      const pbd::sphere_collider& sc,
                                      const car_terrain_settings& t,
                                      float sdt)
{
    for (int iter = 0; iter < 3; ++iter) {
        const float x = p.position.x;
        const float z = p.position.z;
        const glm::vec3 n = sampleTerrainNormal(x, z, t);
        const float h = sampleTerrainHeight(x, z, t);
        const glm::vec3 surfacePt { x, h, z };

        pbd::plane_collider ground;
        ground.normal      = n;
        ground.offset      = glm::dot(n, surfacePt);
        ground.friction    = sc.friction;
        ground.restitution = sc.restitution;

        pbd::solve_plane_contact(p, ground, sc.radius, sdt);

        const float dist = glm::dot(n, p.position) - ground.offset - sc.radius;
        if (dist >= -1e-5f) break;
        p.position -= n * dist;
    }
}

// Clamp substep motion so fast wheels do not tunnel through the heightfield.
inline void ccdTerrainWheelContacts(entt::registry& reg, const car_terrain_settings& t)
{
    if (!t.enabled) return;

    reg.view<pbd::vehicle_body>().each([&](entt::entity, pbd::vehicle_body& vb) {
        const entt::entity wheels[] = {
            vb.fl_wheel, vb.fr_wheel, vb.rl_wheel, vb.rr_wheel
        };

        for (entt::entity w : wheels) {
            if (!reg.valid(w)) continue;
            auto* p  = reg.try_get<pbd::particle>(w);
            auto* sc = reg.try_get<pbd::sphere_collider>(w);
            if (!p || !sc || sc->is_static) continue;

            const glm::vec3 x0 = p->prev_position;
            glm::vec3       x1 = p->position;
            constexpr int   kSteps = 8;

            for (int s = 1; s <= kSteps; ++s) {
                glm::vec3 x = glm::mix(x0, x1, float(s) / float(kSteps));
                const glm::vec3 n = sampleTerrainNormal(x.x, x.z, t);
                const float h = sampleTerrainHeight(x.x, x.z, t);
                const float dist =
                    glm::dot(n, x) - glm::dot(n, glm::vec3(x.x, h, x.z)) - sc->radius;
                if (dist < 0.f)
                    x1 = x - n * dist;
            }
            p->position = x1;
        }
    });
}

// Wheels only. Must run after XPBD constraints — suspension otherwise pulls tires through hills.
inline void solveTerrainWheelContacts(entt::registry& reg,
                                      const car_terrain_settings& t,
                                      float sdt)
{
    if (!t.enabled || sdt < 1e-9f) return;

    reg.view<pbd::vehicle_body>().each([&](entt::entity, pbd::vehicle_body& vb) {
        const entt::entity wheels[] = {
            vb.fl_wheel, vb.fr_wheel, vb.rl_wheel, vb.rr_wheel
        };

        for (entt::entity w : wheels) {
            if (!reg.valid(w)) continue;
            auto* p  = reg.try_get<pbd::particle>(w);
            auto* sc = reg.try_get<pbd::sphere_collider>(w);
            if (!p || !sc || sc->is_static) continue;
            solveTerrainWheelParticle(*p, *sc, t, sdt);
        }
    });
}

// Visual mesh only. Overlapping static spheres fought the vehicle constraints and launched cars.
inline void rebuildTerrainColliders(entt::registry& reg,
                                    std::vector<entt::entity>& out,
                                    const car_terrain_settings& /*t*/)
{
    for (auto e : out)
        if (reg.valid(e))
            reg.destroy(e);
    out.clear();
}
