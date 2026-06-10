#pragma once

#include "ofMain.h"
#include "ofxPBDKit.h"

#include "ofxImGui.h"
#include "ofxPBDExampleCam.h"
#include "ofxPBDExampleDock.h"
#include "ImTheme.h"
#include "ImThemeRegistry.h"
#include "ImFonts.h"
#include "IconsFontAwesome5.h"
#include "imgui_internal.h"

#include <vector>
#include <set>

class ofApp : public ofBaseApp {
public:
    void setup()  override;
    void update() override;
    void draw()   override;
    void exit()   override;

    void keyPressed(int key)  override;
    void keyReleased(int key) override;
    void mousePressed(int x, int y, int button)  override;
    void windowResized(int w, int h) override;

private:
    // Scene setup / reset
    void resetScene();
    void spawnBall(int screenX, int screenY);
    void clearBalls();
    void syncBallMasses();

    // Rendering
    void drawScene();
    void drawGrid();
    void drawCloth();
    void drawBalls();

    // UI
    void drawUI();
    void drawDockspace();
    void drawControlPanel();

    // ---- Physics ----
    entt::registry reg;
    ofxPBD         physics;

    // Cloth
    entt::entity   clothBody    = entt::null;
    ofMesh         clothMesh;
    int            clothCols    = 28;
    int            clothRows    = 20;
    float          clothSpacing = 0.35f;

    // Compliance params (live-editable → applied on reset)
    float  stretch        = 0.f;      // 0 = rigid rest length, higher = more droop
    float  bendCompliance = 1e-3f;

    float edgeCompliance() const {
        // Linear + quadratic so low values are subtle, high end can droop freely
        constexpr float kLinear = 0.025f;
        constexpr float kQuad   = 0.015f;
        return stretch * kLinear + stretch * stretch * kQuad;
    }

    // Dynamic balls (cannon)
    std::vector<entt::entity> balls;
    float  ballRadius = 0.35f;
    float  ballMass   = 2.0f;
    float  ballSpeed  = 18.f;

    // ---- Camera ----
    ofEasyCam cam;

    // Pending fire requests (computed during draw when cam matrices are valid)
    struct FireReq { int x, y; };
    std::vector<FireReq> pendingFires;

    // ---- Lighting ----
    ofLight    keyLight;
    ofLight    fillLight;
    ofMaterial matCloth;
    ofMaterial matBall;

    // ---- ImGui ----
    ofxImGui::Gui gui;
    bool          dockLayoutBuilt = false;

    // ---- Runtime state ----
    std::set<int>  keysHeld;
    bool           wireframe = false;
};
