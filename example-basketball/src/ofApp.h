#pragma once

#include "ofMain.h"
#include "ofxPBD.h"
#include "BasketballScene.h"
#include "ofxBulletKit.h"
#include "HybridBall.h"

#include "ofxImGui.h"
#include "ofxPBDExampleCam.h"
#include "ofxPBDExampleDock.h"
#include "ImTheme.h"
#include "ImThemeRegistry.h"
#include "ImFonts.h"
#include "IconsFontAwesome5.h"
#include "imgui_internal.h"

#include <vector>

// ============================================================================
// Physics preset — baked property sets.
// Presets progress from "Real World" to "Unnatural Wonders".
// ============================================================================
struct PhysicsPreset {
    const char* name;
    const char* emoji;
    float gravityY;
    float ballMass;
    float ballRadius;
    float ballRestitution;
    float ballFriction;
    float netCompliance;
    bool  chaos;
    bool  rainbow;
};

static const PhysicsPreset kPresets[] = {
//  name            emoji   grav    mass   rad   rest  fric  netC    chaos   rainbow
    { "NBA",        "",    -9.81f, 0.62f, 0.24f, 0.76f, 0.40f, 5e-5f, false, false },
    { "Moon Shot",  "",    -1.62f, 0.62f, 0.24f, 0.76f, 0.40f, 1e-3f, false, false },
    { "Pinball",    "",    -9.81f, 0.15f, 0.22f, 1.50f, 0.05f, 1e-5f, false, false },
    { "Zero G",     "",    -0.20f, 0.05f, 0.30f, 1.80f, 0.02f, 5e-2f, false, false },
    { "Psychedelic","",    -3.00f, 0.05f, 0.32f, 1.70f, 0.02f, 5e-2f, true,  true  },
};
static constexpr int kPresetCount = int(sizeof(kPresets) / sizeof(kPresets[0]));

// ============================================================================
class ofApp : public ofBaseApp {
public:
    void setup()  override;
    void update() override;
    void draw()   override;
    void exit()   override;

    void keyPressed  (int key)                    override;
    void keyReleased (int key)                    override;
    void mousePressed(int x, int y, int button)   override;
    void mouseReleased(int x, int y, int button)  override;
    void mouseDragged(int x, int y, int button)   override;
    void windowResized(int w, int h)              override;

private:
    // ── Scene lifecycle ──────────────────────────────────────────────────────
    void computeHoopAssembly();           // visual anchors from rim/backboard state
    void refreshHoopAnchorsFromPhysics(); // read mount/rim particles after simulation
    void buildCourt();
    void resetCourt();
    void applyPreset(int idx);
    void applySolverForPreset(int idx);
    void syncFixedHoopState();
    void pinFixedHoop();
    void setFreeThrowCamera();

    // ── Ball mechanics ───────────────────────────────────────────────────────
    void fireBall(int screenX, int screenY, float speed);
    void clearBalls();
    void checkScoring();
    void checkPoleHit();
    void setupBullet();
    void syncBulletMirrors();
    void syncFloorCollisionForHybrid();

    // ── Rendering ───────────────────────────────────────────────────────────
    void drawScene();
    void drawCourt();
    void drawHoop();
    void drawNet();
    void drawBalls();
    void drawTrajectoryGhost();
    void drawScoreFlash();

    // ── UI ───────────────────────────────────────────────────────────────────
    void drawUI();
    void drawDockspace();
    void drawControlPanel();

    // ── Physics ──────────────────────────────────────────────────────────────
    entt::registry reg;
    ofxPBD         physics;

    entt::entity   groundPlane = entt::null;
    entt::entity   hoopBody    = entt::null;   // pbd::hoop_body (welded to pole tip)
    entt::entity   poleBody    = entt::null;   // pbd::rigid_body (rod + base hinge)
    entt::entity   poleCapsule = entt::null;  // capsule_collider along pole shaft
    entt::entity   windEntity  = entt::null;

    // ── Hoop ─────────────────────────────────────────────────────────────────
    std::vector<entt::entity>              netWeldConstraints; // net tops → rim particle
    std::vector<entt::entity>              netRopes;
    std::vector<entt::entity>              netCrossLinks;
    std::vector<std::vector<entt::entity>> netGrid;    // [rope][segment]

    // Hoop geometry — changing any of these requires resetCourt()
    glm::vec3 rimCenter     = { 0.f,  6.5f,  0.f  };
    float     rimRadius     = 0.55f;   // radius of the steel rim ring
    int       rimNodeCount  = 10;      // polygon resolution of the rim ring
    float     rimNodeRadius = 0.055f;  // visual tube radius
    float     netRadius     = 0.35f;   // radius of the net opening at the bottom
    float     netHeight     = 1.3f;
    int       netSegments   = 5;
    float     netCompliance = 1e-4f;

    // Backboard & pole — positions are DERIVED from rimCenter.y in buildCourt()
    // so the whole assembly moves with rim height. Only the half-extents are
    // fixed visual sizes that don't need to follow the rim.
    glm::vec3 backboardPos  = { 0.f,  0.f,  -1.0f };   // y filled in buildCourt
    glm::vec3 backboardHalf = { 1.2f, 0.85f, 0.04f };
    // Offset behind the board so the vertical post reads clearly (not hidden in the board).
    glm::vec3 polePos       = { 0.f,  0.f,  -2.35f };   // vertical pole line (x,z); y from assembly
    glm::vec3 poleHalf      = { 0.11f, 0.f,  0.11f };   // tube radius = poleHalf.x

    // Hoop assembly anchors (filled by computeHoopAssembly — pole → plate → arm → rim)
    glm::vec3 poleBase;          // ground end of pole
    glm::vec3 poleTop;           // top of pole / start of backboard bracket
    glm::vec3 boardRearMount;    // pole bolts to back of backboard here
    glm::vec3 rimMountPlate;     // extension arm bolts to this plate (front face)
    glm::vec3 rimBackAttach;     // arm meets the back of the steel ring here
    glm::vec3 rimMountPlateHalf = { 0.28f, 0.14f, 0.025f };

    glm::vec3 hoopBoardCenterOffset;  // backboard centre − mount (for hoop factory)
    glm::vec3 hoopMountDesign;        // design mount position (fixed hoop pin target)
    glm::vec3 hoopRimDesign;          // design rim centre (fixed hoop pin target)
    float     hoopMountInvMass = 0.01f;
    float     hoopRimInvMass   = 0.01f;

    // Rigid pole (shaft + base hinge)
    float     poleCompliance     = 1e-10f;  // shaft stretch stiffness
    float     poleHingeCompliance= 1e-8f;   // base spring / sway (stiff = upright pole)
    float     poleMaxSwing       = 0.35f;   // max lean angle (rad)
    std::vector<entt::entity> poleParticles;  // rigid_body root + tip

    // Ring visual effect (triggered on ball hit)
    float     poleRingAmp     = 0.f;
    float     poleRingPhase   = 0.f;
    float     poleHitCooldown = 0.f;

    // ── Balls ────────────────────────────────────────────────────────────────
    struct BallState {
        entt::entity entity       = entt::null;  // PBD particle (full sim or kinematic mirror)
        entt::entity bulletEntity = entt::null;  // Bullet rigid body when hybrid mode is on
        float        prevY        = 999.f;       // previous frame y — for scoring detection
        bool         scored       = false;       // prevent double-count per pass
        float        hueOff       = 0.f;         // per-ball rainbow hue offset (0–360)
    };
    std::vector<BallState> balls;

    // Ball physics (applied to the next shot)
    float ballRadius      = 0.24f;
    float ballMass        = 0.62f;
    float ballRestitution = 0.76f;
    float ballFriction    = 0.40f;
    float shootSpeed      = 12.f;
    float ballSpin        = 0.6f;    // backspin at launch (0=none, 1=rolling, 2=heavy)
    float magnusScale     = 0.003f;  // Magnus aerodynamic coefficient

    // ── World physics ────────────────────────────────────────────────────────
    float gravityY     = -9.81f;
    float windStrength = 0.f;
    float windPhase    = 0.f;
    bool  chaosMode    = false;   // oscillating gravity + turbulent wind
    int   activePresetIndex = 0;
    bool  fixedHoop         = true;
    bool  singleBallMode    = false;
    // PBD-only by default (stable on load). Optional Bullet hybrid via UI / NBA toggle.
    bool  useBulletBall     = false;

    // Hybrid rigid ball (optional — PBD-only when off)
    ofxBulletWorldRigid bulletWorld;
    bullet_kit::BulletSystem bulletSystem { bulletWorld };
    ofxBulletStaticPlane     bulletFloor;
    bool                     bulletReady  = false;

    // Fixed-timestep physics (cap spike frames)
    float physicsAccumulator = 0.f;
    static constexpr float kFixedPhysicsStep = 1.f / 60.f;
    static constexpr float kMaxPhysicsStep   = kFixedPhysicsStep * 3.f;

    // ── Score ────────────────────────────────────────────────────────────────
    int   score         = 0;
    float lastScoreTime = -99.f;

    // ── Visual ───────────────────────────────────────────────────────────────
    bool rainbowBalls = false;
    bool wireframe    = false;

    // ── Camera ───────────────────────────────────────────────────────────────
    ofEasyCam cam;

    // Drag-to-shoot aim (left button; processed in mouseReleased)
    bool isAiming     = false;
    int  aimStartX    = 0;
    int  aimStartY    = 0;
    int  aimCurrentX  = 0;
    int  aimCurrentY  = 0;

    // ── Lights & materials ───────────────────────────────────────────────────
    ofLight    keyLight, fillLight;
    ofMaterial matBall, matRim, matBoard, matBoardTarget, matPole, matMount, matCourt, matNet;

    // ── ImGui ────────────────────────────────────────────────────────────────
    ofxImGui::Gui gui;
    bool          dockLayoutBuilt = false;

};
