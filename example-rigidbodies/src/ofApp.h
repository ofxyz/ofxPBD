#pragma once
#include "ofMain.h"
#include "ofxImGui.h"
#include "ofxPBDExampleCam.h"
#include "ofxPBDExampleDock.h"
#include "ImTheme.h"
#include "ImThemeRegistry.h"
#include "ImFonts.h"
#include "IconsFontAwesome5.h"
#include "imgui_internal.h"
#include "ofxPBD.h"
#include "pbd/factories.h"

class ofApp : public ofBaseApp {
public:
    void setup() override;
    void update() override;
    void draw() override;

    void keyPressed(int key) override;
    void mousePressed(int x, int y, int button) override;
    void windowResized(int w, int h) override;

private:
    // --- physics ---
    entt::registry      reg;
    ofxPBD              physics;

    entt::entity        groundPlane { entt::null };
    entt::entity        wallFront   { entt::null };
    entt::entity        wallBack    { entt::null };
    entt::entity        wallLeft    { entt::null };
    entt::entity        wallRight   { entt::null };

    struct BallInfo {
        entt::entity entity;
        ofColor      color;
        float        radius;
    };
    std::vector<BallInfo> pyramidBalls;
    std::vector<BallInfo> cannonBalls;
    std::vector<entt::entity> rigidRods;

    void buildScene();
    void clearScene();
    void spawnBall(int screenX, int screenY);
    void clearCannonBalls();

    // Pending fire requests (processed in draw() when camera matrices are valid)
    struct FireReq { int x, y; };
    std::vector<FireReq> pendingFires;

    // --- camera ---
    ofEasyCam cam;

    // --- lighting ---
    ofLight    keyLight;
    ofLight    fillLight;

    std::array<ofColor, 4> layerColors {
        ofColor(220, 80,  60),   // layer 0 – red
        ofColor(255, 170, 40),   // layer 1 – amber
        ofColor(60,  180, 90),   // layer 2 – green
        ofColor(70,  140, 220)   // layer 3 – blue
    };
    ofColor cannonColor { 210, 210, 210 };

    void drawScene();
    void drawBall(const glm::vec3& pos, float r, const ofColor& col);
    void drawArena();
    void drawUI();

    // --- UI ---
    ofxImGui::Gui   gui;
    bool            dockLayoutBuilt { false };

    bool  wireframe    { false };
    float cannonRadius { 0.35f };
    float cannonMass   { 2.0f };
    float cannonSpeed  { 18.f };
    float ballRadius   { 0.28f };
    int   substeps     { 18 };

    int   shotCount    { 0 };

    // arena half-size
    const float arenaHalf { 5.0f };
};
