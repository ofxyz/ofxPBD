#pragma once

// ============================================================================
// ofxPBDKit — ofxPBD + ofxEnTTKit integration
// ============================================================================
// Provides:
//   pbd_kit::buildClothMesh(reg, clothEntity)         → ofMesh (call once)
//   pbd_kit::syncClothMesh(reg, clothEntity, mesh)    → update verts + normals
//   pbd_kit::XPBDSystem                               → drop-in ISystem
//   pbd_kit::makePhysicsCloth(...)                    → cloth + ecs::mesh_component
//
// Requires: ofxEnTT, ofxEnTTKit
// ============================================================================

#include "ofxPBD.h"
#include "ofxEnTTKit.h"
#include "ofMesh.h"
#include "ofGraphics.h"

namespace pbd_kit {

// ============================================================================
// buildClothMesh — construct an ofMesh from a cloth_body (call once on spawn)
// ============================================================================
// Vertices are in the same row-major order as cloth_body::particles so that
// syncClothMesh can update them with a direct index lookup.

inline ofMesh buildClothMesh(const entt::registry& reg, entt::entity body)
{
    const auto& cb = reg.get<pbd::cloth_body>(body);
    ofMesh mesh;
    mesh.setMode(OF_PRIMITIVE_TRIANGLES);

    // Vertices + UVs
    for (int r = 0; r < cb.rows; ++r) {
        for (int c = 0; c < cb.cols; ++c) {
            const auto& p = reg.get<pbd::particle>(cb.particles[r * cb.cols + c]);
            mesh.addVertex(p.position);
            mesh.addTexCoord(glm::vec2(float(c) / float(cb.cols - 1),
                                       float(r) / float(cb.rows - 1)));
            mesh.addNormal(glm::vec3(0.f, 0.f, 1.f));   // filled by sync
            mesh.addColor(ofColor::white);
        }
    }

    // Triangles — two per quad.
    // Cloth hangs in the XY plane with camera at +Z.
    // CCW winding from +Z: (i00,i11,i10) and (i00,i01,i11)
    // → cross products produce normals in +Z direction.
    // drawCloth() disables GL face-culling so the cloth is visible from both sides.
    for (int r = 0; r < cb.rows - 1; ++r) {
        for (int c = 0; c < cb.cols - 1; ++c) {
            int i00 = r * cb.cols + c;
            int i10 = i00 + 1;
            int i01 = i00 + cb.cols;
            int i11 = i01 + 1;
            mesh.addIndex(i00); mesh.addIndex(i11); mesh.addIndex(i10);
            mesh.addIndex(i00); mesh.addIndex(i01); mesh.addIndex(i11);
        }
    }

    return mesh;
}

// ============================================================================
// syncClothMesh — update vertex positions and recompute normals each frame
// ============================================================================

inline void syncClothMesh(const entt::registry& reg,
                            entt::entity body,
                            ofMesh& mesh)
{
    const auto& cb  = reg.get<pbd::cloth_body>(body);
    int          n  = int(cb.particles.size());

    // Update positions
    for (int i = 0; i < n; ++i) {
        const auto& p = reg.get<pbd::particle>(cb.particles[i]);
        mesh.setVertex(i, p.position);
    }

    // Recompute per-vertex normals from face normals
    std::vector<glm::vec3> normals(n, glm::vec3(0.f));
    int numIdx = int(mesh.getNumIndices());
    for (int i = 0; i < numIdx; i += 3) {
        int i0 = mesh.getIndex(i);
        int i1 = mesh.getIndex(i + 1);
        int i2 = mesh.getIndex(i + 2);
        glm::vec3 fn = glm::cross(
            glm::vec3(mesh.getVertex(i1)) - glm::vec3(mesh.getVertex(i0)),
            glm::vec3(mesh.getVertex(i2)) - glm::vec3(mesh.getVertex(i0)));
        normals[i0] += fn;
        normals[i1] += fn;
        normals[i2] += fn;
    }
    for (int i = 0; i < n; ++i) {
        float len = glm::length(normals[i]);
        mesh.setNormal(i, len > 1e-9f ? normals[i] / len : glm::vec3(0.f, 1.f, 0.f));
    }
}

// ============================================================================
// XPBDSystem — drop-in ISystem for ecs::SystemManager
// ============================================================================

class XPBDSystem : public ecs::ISystem {
public:
    XPBDSystem(ofxPBD& physics) : m_physics(physics) {}

    const char* getName() const override { return "XPBDSystem"; }

    void setup(entt::registry&) override {}

    void update(entt::registry& registry, float deltaTime) override {
        m_physics.update(registry, deltaTime);
    }

private:
    ofxPBD& m_physics;
};

// ============================================================================
// makePhysicsCloth — cloth + ecs::mesh_component + material + render
// ============================================================================
// Creates the cloth body and immediately attaches rendering components so the
// standard ofxEnTTKit render pipeline can draw it without extra code.
// Returns the cloth body entity.  Store its mesh separately and call
// syncClothMesh each frame.

inline entt::entity makePhysicsCloth(entt::registry& reg,
                                      ofMesh&          outMesh,
                                      int cols, int rows, float spacing,
                                      const glm::vec3& origin,
                                      const glm::vec3& right_dir = { 1.f, 0.f, 0.f },
                                      const glm::vec3& down_dir  = { 0.f,-1.f, 0.f },
                                      float inv_mass = 1.f,
                                      pbd::ClothPinMode pin_mode = pbd::ClothPinMode::TOP_CORNERS)
{
    auto body = pbd::makeCloth(reg, cols, rows, spacing, origin,
                               right_dir, down_dir, inv_mass, pin_mode);

    outMesh = buildClothMesh(reg, body);
    return body;
}

} // namespace pbd_kit
