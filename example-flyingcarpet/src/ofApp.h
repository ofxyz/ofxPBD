#pragma once

#include "ofMain.h"
#include "ofxPBDKit.h"
#include "ofxImGui.h"

#include <array>
#include <set>
#include <vector>

class ofApp : public ofBaseApp {
public:
    void setup() override;
    void update() override;
    void draw() override;
    void keyPressed(int key) override;
    void keyReleased(int key) override;

private:
    void resetScene();
    void applyClothCompliance();
    void updateFlight(float dt);
    void updateCamera(float dt);
    void syncMesh();
    void drawWorld();
    void drawNightSky();
    void drawCarpet();
    void drawTassels();
    void drawUI();
    void rebuildStars();

    entt::registry reg;
    ofxPBD physics;

    entt::entity carpetBody = entt::null;
    entt::entity windEntity = entt::null;
    std::array<entt::entity, 4> handles { entt::null, entt::null, entt::null, entt::null };
    std::vector<entt::entity> tasselBodies;
    std::vector<entt::entity> tasselWelds;
    ofMesh carpetMesh;

    // Softer Aladdin cloth — higher compliance = more drape / billow
    int cols = 28;
    int rows = 18;
    float spacing = 0.28f;
    float stretchCompliance = 8e-5f;
    float bendCompliance = 1.2e-2f;
    float clothInvMass = 1.1f;
    float tasselLength = 1.15f;
    int tasselsPerEdge = 18;       // denser fringe
    int tasselSegments = 10;
    float tasselCompliance = 4e-4f;

    // Flight response
    float throttleAccel = 8.f;
    float maxForwardSpeed = 10.f;
    float maxReverseSpeed = 3.f;
    float speedDrag = 0.72f;
    float steerRate = 0.55f;
    float liftAccel = 7.f;
    float maxLiftSpeed = 4.f;
    float bankFromSteer = 0.34f;
    float pitchFromThrottle = 0.16f;

    // Wind / roll
    float windStrength = 2.8f;
    float windWorldAngle = 1.1f;
    float windGust = 1.6f;
    float windRollAmount = 0.62f;
    float windDrift = 2.0f;
    float rippleAmount = 0.28f;
    float rippleSpeed = 2.4f;
    float roll = 0.f;

    glm::vec3 flightPosition { 0.f, 7.f, 0.f };
    float heading = 0.f;
    float forwardSpeed = 0.f;
    float verticalSpeed = 0.f;
    float bank = 0.f;
    float pitch = 0.f;
    float flightTime = 0.f;
    std::set<int> keysHeld;

    struct Star {
        glm::vec3 dir;
        float brightness;
        float twinkle;
    };
    std::vector<Star> stars;

    ofEasyCam cam;
    ofxImGui::Gui gui;
    bool paused = false;
    bool wireframe = false;
    bool chaseCamera = true;
};
