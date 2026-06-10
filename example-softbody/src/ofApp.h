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
    void drawScene();
    void drawGround();
    void drawSoftBodies();
    void drawUI();
    void drawDockspace();
    void drawControlPanel();

    // Physics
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

    // Params
    float spawnRadius      = 0.7f;
    float volCompliance    = 8e-4f;   // squishier default so deformation is visible
    float distCompliance   = 1e-5f;   // stiff enough to hold shape
    int   maxBodies        = 14;
    float spawnHeight      = 9.f;
    int   shapeChoice      = 0;       // 0=mix, 1=sphere, 2=tetra

    // Lighting
    ofLight    keyLight;
    ofLight    fillLight;

    // Camera
    ofEasyCam cam;

    // ImGui
    ofxImGui::Gui gui;
    bool          dockLayoutBuilt = false;
    bool          wireframe       = false;
};
