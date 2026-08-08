#pragma once

#include "ofMain.h"
#include "ofxKit.h"
#include "ofxPBD.h"
#include "ofxPBDExampleCam.h"
#include "CarKitComponents.h"
#include "CarPhysics.h"
#include "CarTerrain.h"
#include "CarMinesField.h"

#include <memory>
#include <set>
#include <unordered_map>
#include <vector>

// ofKitty + ofxEnTTKit showcase: PBD vehicles in the scene graph with full
// Runtime inspector (CTRL+E). Press 0 for world camera, 1-3 for chase cams.

class ofApp : public ofBaseApp {
public:
    void setup()  override;
    void update() override;
    void draw()   override;
    void exit()   override;

    void keyPressed(int key) override;
    void keyReleased(int key) override;

    entt::registry& registry() { return m_registry; }

private:
    void buildScene();
    void resetCars();
    void pollDrivingInput();
    void syncCarNodes();
    void drawGround();
    void drawAllCars(float alphaScale);
    void drawObstacles();
    void rebuildTerrain();
    void rebuildMines();
    void setupMenusAndPanels();
    entt::entity carForEditPanel();

    car_physics::CarDrawOptions carDrawOpts(float alphaScale) const;

    entt::registry m_registry;
    ofxPBD         m_physics;
    entt::entity   m_groundPlane = entt::null;

    std::vector<entt::entity> m_cars;
    int m_viewMode   = -1;   // -1 world, 0.. active chase
    int m_driveIndex = 0;

    ofEasyCam m_worldCam;
    std::unordered_map<entt::entity, std::unique_ptr<ofEasyCam>> m_chaseCams;

    std::set<int> m_keysHeld;

    bool m_wireframe     = false;
    bool m_showColliders = false;
    std::vector<entt::entity> m_obstacles;
    std::vector<entt::entity> m_terrainSpheres;
    car_terrain_settings        m_terrain;
    car_mines_settings          m_mines;
    CarMinesField               m_mineField;
};
