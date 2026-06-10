#pragma once

#include "ofMain.h"
#include "ofxPBD.h"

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

    void keyPressed(int key)                      override;
    void keyReleased(int key)                     override;
    void mousePressed(int x, int y, int button)   override;
    void windowResized(int w, int h)              override;

private:
    void buildBridge();
    void resetBridge();
    void fireBall(int screenX, int screenY);
    void clearBalls();
    void drawScene();
    void drawGround();
    void drawBridge();
    void drawWalker();
    void drawBalls();
    void drawUI();
    void drawDockspace();
    void drawControlPanel();

    // Physics
    entt::registry reg;
    ofxPBD         physics;

    // Bridge ropes: two handrail ropes (L/R) + center deck particles + constraints
    entt::entity ropeL = entt::null;
    entt::entity ropeR = entt::null;
    std::vector<entt::entity> deckParticles;     // center walkway at z=0
    std::vector<entt::entity> crossConstraints;  // all inter-rail + deck constraints
    entt::entity groundPlane = entt::null;
    entt::entity windEntity  = entt::null;

    int   bridgeSegments   = 20;
    float bridgeSpan       = 14.f;
    float bridgeHeight     = 6.f;
    float bridgeWidth      = 1.2f;
    float bridgeCompliance = 0.f;

    // Walker — a heavy kinematic sphere that rolls across the bridge
    entt::entity walker       = entt::null;
    float        walkerRadius = 0.45f;
    float        walkerTargetX = 0.f;
    float        walkerSpeed   = 3.5f;

    // Wind
    float windStrength = 4.f;  // non-zero default so bridge sways immediately
    float windPhase    = 0.f;

    // Cannonballs
    std::vector<entt::entity> balls;
    float ballRadius = 0.35f;
    float ballMass   = 2.f;
    float ballSpeed  = 18.f;

    // Deferred fire requests (camera matrices needed during draw)
    struct FireReq { int x, y; };
    std::vector<FireReq> pendingFires;

    // Camera
    ofEasyCam cam;

    // Lighting
    ofLight keyLight, fillLight;
    ofMaterial matRope, matWalker, matPlank, matBall;

    // ImGui
    ofxImGui::Gui gui;
    bool          dockLayoutBuilt = false;
    bool          wireframe       = false;

    std::set<int> keysHeld;
};
