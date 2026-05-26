#pragma once

// ============================================================================
// ofxPBD — unified XPBD physics for openFrameworks  (standalone wrapper)
// ============================================================================
// Implements Extended Position-Based Dynamics (Macklin et al. 2016) entirely
// from scratch using GLM math and EnTT components — no external sim library.
//
// Handles cloth, ropes, soft bodies, and flying rigid spheres in one solver.
//
// Quick-start (standalone — no ofxEnTTKit required)
// --------------------------------------------------
//   entt::registry reg;
//   ofxPBD        physics;
//   physics.setup();                        // sets gravity, substeps …
//
//   auto cloth  = pbd::makeCloth(reg, 30, 20, 0.3f, origin);
//   auto ground = pbd::makeStaticPlane(reg);
//   auto ball   = pbd::makeDynamicSphere(reg, spawnPos, 0.4f, 1.f, vel);
//
//   // each frame:
//   physics.update(reg, ofGetLastFrameTime());
//   physics.drawDebug(reg);                 // wire-frame particles + edges
//
// For the full ofxEnTTKit integration (mesh sync, system manager) see:
//   ofxPBDKit.h
// ============================================================================

#include "pbd/components.h"
#include "pbd/constraints.h"
#include "pbd/broadphase.h"
#include "pbd/solver.h"
#include "pbd/factories.h"

#include "ofGraphics.h"
#include "ofVectorMath.h"

class ofxPBD {
public:

    // -----------------------------------------------------------------------
    // Lifecycle
    // -----------------------------------------------------------------------

    void setup(const pbd::SolverConfig& cfg = {}) {
        solver.config = cfg;
    }

    void update(entt::registry& reg, float dt) {
        if (paused) return;
        solver.update(reg, dt);
    }

    void step(entt::registry& reg, float dt) {
        solver.update(reg, dt);
    }

    // -----------------------------------------------------------------------
    // Config accessors
    // -----------------------------------------------------------------------

    void setSubsteps(int n)               { solver.config.substeps = n; }
    int  getSubsteps() const              { return solver.config.substeps; }

    void setGravity(const glm::vec3& g)   { solver.config.gravity  = g; }
    glm::vec3 getGravity() const          { return solver.config.gravity; }

    void setDamping(float d)              { solver.config.damping  = d; }
    float getDamping() const              { return solver.config.damping; }

    void setPaused(bool p)                { paused = p; }
    bool isPaused() const                 { return paused; }
    void togglePaused()                   { paused = !paused; }

    pbd::SolverConfig&       config()     { return solver.config; }
    const pbd::SolverConfig& config() const { return solver.config; }

    // -----------------------------------------------------------------------
    // Debug draw — wire-frame particles + constraint edges (no kit required)
    // -----------------------------------------------------------------------

    static void drawDebug(entt::registry& reg) {
        ofPushStyle();
        ofNoFill();

        // Particles — small cross
        ofSetColor(80, 200, 255);
        reg.view<pbd::particle>().each([](const pbd::particle& p) {
            float r = 0.04f;
            ofDrawLine(p.position + glm::vec3(-r,0,0), p.position + glm::vec3(r,0,0));
            ofDrawLine(p.position + glm::vec3(0,-r,0), p.position + glm::vec3(0,r,0));
            ofDrawLine(p.position + glm::vec3(0,0,-r), p.position + glm::vec3(0,0,r));
        });

        // Distance constraint edges
        ofSetColor(120, 220, 120, 160);
        reg.view<pbd::distance_constraint>().each([&](const pbd::distance_constraint& c) {
            auto* pa = reg.try_get<pbd::particle>(c.a);
            auto* pb = reg.try_get<pbd::particle>(c.b);
            if (pa && pb)
                ofDrawLine(pa->position, pb->position);
        });

        // Dynamic sphere colliders
        ofSetColor(255, 160, 60);
        reg.view<pbd::sphere_collider>().each([&](auto e, const pbd::sphere_collider& sc) {
            if (!sc.is_static) {
                if (auto* p = reg.try_get<pbd::particle>(e))
                    ofDrawSphere(p->position, sc.radius);
            }
        });

        // Static sphere colliders
        ofSetColor(180, 100, 60, 120);
        reg.view<pbd::sphere_collider>().each([](const pbd::sphere_collider& sc) {
            if (sc.is_static)
                ofDrawSphere(sc.static_position, sc.radius);
        });

        // Static box colliders
        ofSetColor(180, 180, 60, 120);
        reg.view<pbd::box_collider>().each([](const pbd::box_collider& bc) {
            ofPushMatrix();
            ofTranslate(bc.static_position);
            ofQuaternion q(bc.static_orientation.x, bc.static_orientation.y,
                           bc.static_orientation.z, bc.static_orientation.w);
            float ang; ofVec3f ax;
            q.getRotate(ang, ax);
            ofRotateDeg(ang, ax.x, ax.y, ax.z);
            ofDrawBox(0,0,0,
                      bc.half_extents.x * 2.f,
                      bc.half_extents.y * 2.f,
                      bc.half_extents.z * 2.f);
            ofPopMatrix();
        });

        ofPopStyle();
    }

private:
    pbd::XPBDSolver solver;
    bool            paused = false;
};

// ============================================================================
// Example camera helpers  (shared by ofxPBD example apps)
// ============================================================================
#include "ofEasyCam.h"
#include "imgui.h"

namespace ofxPBDExample {

/// Left-drag orbit, middle-drag pan (double-click reset is off by default).
inline void setupViewCam(ofEasyCam& cam) {
    cam.removeAllInteractions();
    cam.addInteraction(ofEasyCam::TRANSFORM_ROTATE, OF_MOUSE_BUTTON_LEFT);
    cam.addInteraction(ofEasyCam::TRANSFORM_TRANSLATE_XY, OF_MOUSE_BUTTON_MIDDLE);
}

/// Same as setupViewCam but leaves the left button free for scene clicks (cannon).
inline void setupViewCamReserveLeftClick(ofEasyCam& cam) {
    cam.removeAllInteractions();
    cam.addInteraction(ofEasyCam::TRANSFORM_ROTATE, OF_MOUSE_BUTTON_RIGHT);
    cam.addInteraction(ofEasyCam::TRANSFORM_TRANSLATE_XY, OF_MOUSE_BUTTON_MIDDLE);
}

/// Dock host window flags — must include NoInputs when using PassthruCentralNode,
/// otherwise the fullscreen host window steals mouse from ofEasyCam.
inline ImGuiWindowFlags dockHostWindowFlags() {
    return ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoTitleBar
         | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize
         | ImGuiWindowFlags_NoMove     | ImGuiWindowFlags_NoBringToFrontOnFocus
         | ImGuiWindowFlags_NoNavFocus | ImGuiWindowFlags_NoBackground
         | ImGuiWindowFlags_NoInputs;
}

inline void updateViewCamInput(ofEasyCam& cam, bool imguiWantsMouse) {
    if (imguiWantsMouse) cam.disableMouseInput();
    else                 cam.enableMouseInput();
}

} // namespace ofxPBDExample
