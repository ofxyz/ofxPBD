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

// Soft-body sandbox: drop squishy XPBD volumes into a walled pit and watch
// them squash, bounce, and settle. Spheres are jelly balls; tetras are
// pointy jelly crystals for contrast.

class ofApp : public ofBaseApp {
public:
    void setup()  override;
    void update() override;
    void draw()   override;

    void keyPressed(int key)             override;
    void windowResized(int w, int h)     override;

private:
    void resetScene();
    void spawnSoftSphere();
    void spawnSoftTetra();
    void spawnWave();
    void applyLiveCompliance();
    void drawScene();
    void drawGround();
    void drawSoftBodies();
    void drawUI();
    void drawDockspace();
    void drawControlPanel();

    entt::registry reg;
    ofxPBD         physics;

    enum class SoftShape { Sphere, Tetra };

    struct SoftBodyEntry {
        entt::entity body;
        float        radius;
        ofColor      color;
        SoftShape    shape = SoftShape::Sphere;
    };
    std::vector<SoftBodyEntry> softBodies;

    float spawnRadius      = 0.85f;
    float volCompliance    = 2e-3f;   // higher = squishier volume
    float distCompliance   = 4e-4f;   // higher = looser skin
    int   maxBodies        = 16;
    float spawnHeight      = 10.f;
    int   shapeChoice      = 1;       // default: jelly spheres (clearest demo)

    ofLight    keyLight;
    ofLight    fillLight;
    ofEasyCam  cam;

    ofxImGui::Gui gui;
    bool          dockLayoutBuilt = false;
    bool          wireframe       = false;
    bool          showHelp        = true;
};
