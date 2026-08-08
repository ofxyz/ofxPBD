#include "ofApp.h"
#include "CarPhysics.h"
#include "PbdCarInspectors.h"
#include "ComponentInspector.h"

using namespace ofkitty;

static entt::entity carAt(const std::vector<entt::entity>& cars, int index) {
    if (index < 0 || std::size_t(index) >= cars.size()) return entt::null;
    return cars[std::size_t(index)];
}

// ---------------------------------------------------------------------------
void ofApp::drawGround() {
    constexpr float extent = 80.f;

    if (m_terrain.enabled) {
        ofPushStyle();
        ofEnableDepthTest();
        drawTerrainMesh(m_terrain, m_wireframe);
        m_mineField.draw(m_mines, m_terrain, m_wireframe);
        ofPopStyle();
        return;
    }

    constexpr int lines = 40;
    ofSetColor(32, 38, 50);
    ofDrawRectangle(-extent, -0.02f, -extent, extent * 2.f, extent * 2.f);

    ofSetColor(85, 95, 115);
    ofSetLineWidth(1.5f);
    float step = (2.f * extent) / float(lines);
    for (int i = 0; i <= lines; ++i) {
        float x = -extent + step * float(i);
        ofDrawLine(x, 0.f, -extent, x, 0.f, extent);
        ofDrawLine(-extent, 0.f, x, extent, 0.f, x);
    }
    ofSetColor(130, 145, 170);
    ofDrawLine(-extent, 0.f, 0.f, extent, 0.f, 0.f);
    ofDrawLine(0.f, 0.f, -extent, 0.f, 0.f, extent);
    ofSetLineWidth(1.f);
}

void ofApp::rebuildTerrain() {
    rebuildTerrainColliders(m_registry, m_terrainSpheres, m_terrain);

    if (m_terrain.enabled) {
        if (m_registry.valid(m_groundPlane)) {
            m_registry.destroy(m_groundPlane);
            m_groundPlane = entt::null;
        }
    } else if (!m_registry.valid(m_groundPlane)) {
        m_groundPlane = pbd::makeStaticPlane(m_registry, { 0.f, 1.f, 0.f }, 0.f, 1.1f, 0.08f);
    }
    rebuildMines();
}

void ofApp::rebuildMines() {
    std::vector<glm::vec3> avoid = {
        {-14.f, 0.f, 0.f}, {0.f, 0.f, 0.f}, {14.f, 0.f, 0.f}
    };
    for (auto root : m_cars) {
        if (m_registry.valid(root) && m_registry.all_of<car_profile_component>(root))
            avoid.push_back(m_registry.get<car_profile_component>(root).spawnOrigin);
    }
    m_mineField.rebuild(m_mines, m_terrain, avoid, 11.f);
}

car_physics::CarDrawOptions ofApp::carDrawOpts(float alphaScale) const {
    car_physics::CarDrawOptions o;
    o.alphaScale    = alphaScale;
    o.wireframe     = m_wireframe;
    o.showColliders = m_showColliders;
    return o;
}

void ofApp::drawAllCars(float alphaScale) {
    for (auto root : m_cars) {
        if (!m_registry.valid(root) || !m_registry.all_of<car_profile_component>(root))
            continue;
        car_physics::drawCar(m_registry,
            m_registry.get<car_profile_component>(root), carDrawOpts(alphaScale));
    }
}

void ofApp::drawObstacles() {
    ofSetColor(160, 170, 190, 200);
    if (m_wireframe) ofNoFill();
    else             ofFill();

    for (auto e : m_obstacles) {
        if (!m_registry.valid(e) || !m_registry.all_of<pbd::box_collider>(e))
            continue;
        const auto& bc = m_registry.get<pbd::box_collider>(e);
        ofPushMatrix();
        ofTranslate(bc.static_position);
        ofQuaternion q(bc.static_orientation.x, bc.static_orientation.y,
                       bc.static_orientation.z, bc.static_orientation.w);
        float ang;
        ofVec3f ax;
        q.getRotate(ang, ax);
        ofRotateDeg(ang, ax.x, ax.y, ax.z);
        ofDrawBox(0.f, 0.f, 0.f,
                  bc.half_extents.x * 2.f,
                  bc.half_extents.y * 2.f,
                  bc.half_extents.z * 2.f);
        ofPopMatrix();
    }
    ofNoFill();
}

void ofApp::setup() {
    ofSetFrameRate(60);
    ofEnableDepthTest();
    ofBackground(18, 20, 28);

    runtime().enableAllBuiltInWindows();
    runtime().setDataSubdir("example-car");

    car_inspector::registerPbdInspectorHook();
    car_inspector::setTerrainContext(&m_terrain);

    ofxPBDExample::setupViewCam(m_worldCam);
    m_worldCam.setPosition(0.f, 24.f, 42.f);
    m_worldCam.lookAt({ 0.f, 1.f, 0.f });
    runtime().setSceneCamera(&m_worldCam);

    pbd::SolverConfig cfg;
    cfg.substeps   = 20;
    cfg.enable_ccd = true;
    cfg.gravity    = { 0.f, -9.81f, 0.f };
    cfg.afterCollision = [this](entt::registry& reg, float /*sdt*/) {
        if (m_terrain.enabled)
            ccdTerrainWheelContacts(reg, m_terrain);
    };
    cfg.afterConstraints = [this](entt::registry& reg, float sdt) {
        for (auto root : m_cars) {
            if (!m_registry.valid(root) || !m_registry.all_of<car_profile_component>(root))
                continue;
            auto& prof = m_registry.get<car_profile_component>(root);
            car_physics::stabilizeWheelStruts(
                reg, prof.vehicleBody, prof.physicsCfg.suspensionRest);
        }
        if (!m_terrain.enabled) return;
        solveTerrainWheelContacts(reg, m_terrain, sdt);
        solveTerrainWheelContacts(reg, m_terrain, sdt);
        for (auto root : m_cars) {
            if (!m_registry.valid(root) || !m_registry.all_of<car_profile_component>(root))
                continue;
            auto& prof = m_registry.get<car_profile_component>(root);
            car_physics::stabilizeWheelStruts(
                reg, prof.vehicleBody, prof.physicsCfg.suspensionRest);
        }
    };
    m_physics.setup(cfg);

    setupMenusAndPanels();

    runtime().setViewportRenderer([this] {
        drawGround();
        drawObstacles();
        if (m_viewMode < 0)
            drawAllCars(1.f);
        else {
            entt::entity root = carAt(m_cars, m_viewMode);
            if (root != entt::null && m_registry.all_of<car_profile_component>(root))
                car_physics::drawCar(m_registry,
                    m_registry.get<car_profile_component>(root), carDrawOpts(1.f));
        }
    });

    runtime().addViewportWindow("World View");

    buildScene();
    m_viewMode   = -1;
    m_driveIndex = 0;
}

void ofApp::exit() {
    for (auto root : m_cars) {
        if (!m_registry.valid(root)) continue;
        if (auto* prof = m_registry.try_get<car_profile_component>(root)) {
            if (m_registry.valid(prof->vehicleBody))
                pbd::destroyBody(m_registry, prof->vehicleBody);
        }
    }
    m_cars.clear();
    m_chaseCams.clear();
}

void ofApp::setupMenusAndPanels() {
    runtime().addMenuBarGroup("Cars", [this] {
        if (ImGui::BeginMenu("Fleet")) {
            if (ImGui::MenuItem("Reset all")) resetCars();
            ImGui::Separator();
            for (std::size_t i = 0; i < m_cars.size(); ++i) {
                if (!m_registry.valid(m_cars[i])) continue;
                const auto& name = m_registry.get<car_profile_component>(m_cars[i]).name;
                if (ImGui::MenuItem(name.c_str())) {
                    m_driveIndex = int(i);
                    m_viewMode   = int(i);
                    runtime().select(m_cars[i]);
                }
            }
            ImGui::EndMenu();
        }
        ImGui::Separator();
        if (ImGui::MenuItem("Wireframe (F)", nullptr, m_wireframe))
            m_wireframe = !m_wireframe;
        if (ImGui::MenuItem("Show colliders (C)", nullptr, m_showColliders))
            m_showColliders = !m_showColliders;
        ImGui::Separator();
        if (ImGui::MenuItem("World camera (0)", nullptr, m_viewMode < 0))
            m_viewMode = -1;
        for (std::size_t i = 0; i < m_cars.size(); ++i) {
            if (!m_registry.valid(m_cars[i])) continue;
            std::string label = std::to_string(i + 1) + " — "
                + m_registry.get<car_profile_component>(m_cars[i]).name;
            if (ImGui::MenuItem(label.c_str(), nullptr, m_viewMode == int(i)))
                m_viewMode = int(i);
        }
    });

    runtime().registerWindow({
        "Car Fleet", "Cars", true, true,
        [this](bool& visible) {
            if (!ImGui::Begin("Car Fleet###car.fleet", &visible)) {
                ImGui::End();
                return;
            }
            ImGui::Text("Drive target: %d", m_driveIndex + 1);
            ImGui::Text("View: %s", m_viewMode < 0 ? "World (0)" : ("Car " + std::to_string(m_viewMode + 1)).c_str());
            ImGui::TextDisabled("0 world | 1-3 chase | Tab cycle drive | CTRL+E inspector");
            if (ImGui::Button("Reset all")) resetCars();
            ImGui::Separator();
            for (std::size_t i = 0; i < m_cars.size(); ++i) {
                auto root = m_cars[i];
                if (!m_registry.valid(root)) continue;
                auto& prof = m_registry.get<car_profile_component>(root);
                if (ImGui::Selectable((prof.name + "###car" + std::to_string(i)).c_str(),
                                      runtime().selected() == root)) {
                    runtime().select(root);
                    m_driveIndex = int(i);
                }
            }
            ImGui::End();
        }
    });

    runtime().registerWindow({
        "PBD Solver", "Cars", true, true,
        [this](bool& visible) {
            if (!ImGui::Begin("PBD Solver###car.pbd", &visible)) {
                ImGui::End();
                return;
            }
            int sub = m_physics.getSubsteps();
            if (ImGui::SliderInt("Substeps", &sub, 1, 40))
                m_physics.setSubsteps(sub);
            bool ccd = m_physics.config().enable_ccd;
            if (ImGui::Checkbox("CCD", &ccd))
                m_physics.config().enable_ccd = ccd;
            glm::vec3 g = m_physics.getGravity();
            if (ImGui::DragFloat3("Gravity", &g.x, 0.05f, -30.f, 10.f))
                m_physics.setGravity(g);
            if (m_physics.isPaused()) {
                if (ImGui::Button("Resume")) m_physics.setPaused(false);
            } else {
                if (ImGui::Button("Pause")) m_physics.setPaused(true);
            }
            ImGui::Separator();
            if (ImGui::Checkbox("Wireframe (F)", &m_wireframe))
                { }
            if (ImGui::Checkbox("Show colliders (C)", &m_showColliders))
                { }
            ImGui::TextDisabled("Wireframe: wheel spokes show roll");
            ImGui::TextDisabled("Colliders: wheels + hubs + body + engine");
            ImGui::End();
        }
    });

    runtime().registerWindow({
        "Car Geometry", "Cars", true, true,
        [this](bool& visible) {
            if (!ImGui::Begin("Car Geometry###car.geometry", &visible)) {
                ImGui::End();
                return;
            }
            car_inspector::drawCarGeometryPanel(m_registry, carForEditPanel());
            ImGui::End();
        }
    });

    runtime().registerWindow({
        "Terrain", "Cars", true, true,
        [this](bool& visible) {
            if (!ImGui::Begin("Terrain###car.terrain", &visible)) {
                ImGui::End();
                return;
            }
            bool changed = false;
            inspector::ComponentInspector ci("Hills###terrain.settings");
            ci.addProperty("Enabled", &m_terrain.enabled);
            ci.addProperty("Amplitude", &m_terrain.amplitude, 0.f, 5.f, 0.05f);
            ci.addProperty("Frequency", &m_terrain.frequency, 0.01f, 0.25f, 0.005f);
            ci.addProperty("Octaves", &m_terrain.octaves, 1, 6, 1);
            ci.addProperty("Persistence", &m_terrain.persistence, 0.1f, 0.9f, 0.02f);
            ci.addProperty("Lacunarity", &m_terrain.lacunarity, 1.2f, 3.f, 0.05f);
            ci.addProperty("Grid cells", &m_terrain.gridCells, 8, 48, 1);
            ci.addProperty("Extent", &m_terrain.extent, 20.f, 100.f, 1.f);
            ci.addProperty("Bump radius", &m_terrain.bumpRadius, 0.5f, 2.5f, 0.05f);
            ci.addProperty("Base offset", &m_terrain.baseOffset, -2.f, 2.f, 0.05f);
            changed = ci.draw();
            if (changed || ImGui::Button("Rebuild terrain###terrain.rebuild"))
                rebuildTerrain();
            ImGui::TextDisabled("Hills: mesh + heightfield (wheels). Reset cars after edits.");
            ImGui::End();
        }
    });

    runtime().registerWindow({
        "Minesweeper Field", "Cars", true, true,
        [this](bool& visible) {
            if (!ImGui::Begin("Minesweeper Field###car.mines", &visible)) {
                ImGui::End();
                return;
            }
            ImGui::TextDisabled("Curt Johnson — Minesweeper (1990)");
            bool changed = false;
            inspector::ComponentInspector ci("Field###mines.settings");
            ci.addProperty("Enabled", &m_mines.enabled);
            ci.addProperty("Grid cells", &m_mines.gridCells, 8, 32, 1);
            ci.addProperty("Extent", &m_mines.extent, 20.f, 65.f, 1.f);
            ci.addProperty("Mines", &m_mines.mineCount, 4, 80, 1);
            ci.addProperty("Flags", &m_mines.flagCount, 0, 40, 1);
            ci.addProperty("Show flags", &m_mines.showFlags);
            ci.addProperty("Show grid", &m_mines.showCellGrid);
            ci.addProperty("Show counts", &m_mines.showAdjacentNums);
            changed = ci.draw();
            if (changed || ImGui::Button("Rebuild field###mines.rebuild"))
                rebuildMines();
            ImGui::TextDisabled("Visual only — audio is in example-sound-demo");
            ImGui::End();
        }
    });

    runtime().addDefaultLayoutLeftDock("Car Fleet###car.fleet");
    runtime().addDefaultLayoutRightDock("Car Geometry###car.geometry");
    runtime().addDefaultLayoutRightDock("Properties###ofxkit.window.properties");
}

entt::entity ofApp::carForEditPanel() {
    entt::entity sel = runtime().selected();
    if (sel != entt::null && m_registry.valid(sel)
        && m_registry.all_of<car_profile_component>(sel))
        return sel;
    return carAt(m_cars, m_driveIndex);
}

void ofApp::buildScene() {
    if (m_registry.valid(m_groundPlane))
        m_registry.destroy(m_groundPlane);
    for (auto e : m_obstacles)
        if (m_registry.valid(e))
            m_registry.destroy(e);
    m_obstacles.clear();
    for (auto e : m_terrainSpheres)
        if (m_registry.valid(e))
            m_registry.destroy(e);
    m_terrainSpheres.clear();

    if (!m_terrain.enabled)
        m_groundPlane = pbd::makeStaticPlane(m_registry, { 0.f, 1.f, 0.f }, 0.f, 1.1f, 0.08f);
    else
        m_groundPlane = entt::null;

    rebuildTerrain();

    auto addBox = [&](glm::vec3 center, glm::vec3 half) {
        m_obstacles.push_back(
            pbd::makeStaticBox(m_registry, center, half, { 1.f, 0.f, 0.f, 0.f }, 0.9f, 0.05f));
    };
    addBox({ 0.f,  0.55f,  9.f },  { 2.2f, 0.55f, 0.45f });
    addBox({ -6.f, 0.4f,  4.f },  { 0.5f, 0.4f, 2.f });
    addBox({  6.f, 0.4f, -4.f },  { 0.5f, 0.4f, 2.f });
    m_obstacles.push_back(
        pbd::makeStaticSphere(m_registry, { 3.f, 0.55f, -7.f }, 0.55f, 0.85f, 0.1f));

    m_cars.clear();
    m_chaseCams.clear();

    auto add = [&](const std::string& name, glm::vec3 spawn, ofColor col, float engineKg,
                    float suspC = 2e-5f) {
        pbd::VehicleConfig cfg;
        cfg.engineMass = engineKg;
        cfg.suspensionCompliance = suspC;
        auto root = car_physics::spawnCarRoot(m_registry, name, spawn, col, cfg, m_terrain);
        m_cars.push_back(root);
        m_chaseCams[root] = std::make_unique<ofEasyCam>();
        ofxPBDExample::setupViewCamReserveLeftClick(*m_chaseCams[root]);
        m_chaseCams[root]->setNearClip(0.1f);
        m_chaseCams[root]->setFarClip(5000.f);
    };

    add("Light",    { -14.f, 0.f, 0.f }, ofColor(80, 180, 255),  85.f);
    add("Standard", {   0.f, 0.f, 0.f }, ofColor(120, 220, 100), 140.f);
    add("Heavy",    {  14.f, 0.f, 0.f }, ofColor(255, 120, 90),  220.f, 1.2e-3f);

    if (!m_cars.empty())
        runtime().select(m_cars.front());

    rebuildMines();
}

void ofApp::resetCars() {
    for (auto root : m_cars)
        car_physics::respawnCar(m_registry, root, m_terrain);
}

void ofApp::pollDrivingInput() {
    auto root = carAt(m_cars, m_driveIndex);
    if (!m_registry.valid(root) || !m_registry.all_of<car_profile_component>(root))
        return;

    auto& prof = m_registry.get<car_profile_component>(root);
    prof.throttle = 0.f;
    prof.steer    = 0.f;
    prof.brake    = 0.f;

    // Poll hardware keys too — ofKitty / ImGui can swallow keyPressed events.
    const bool w = m_keysHeld.count('w') || m_keysHeld.count('W') || ofGetKeyPressed('w') || ofGetKeyPressed('W');
    const bool s = m_keysHeld.count('s') || m_keysHeld.count('S') || ofGetKeyPressed('s') || ofGetKeyPressed('S');
    const bool a = m_keysHeld.count('a') || m_keysHeld.count('A') || ofGetKeyPressed('a') || ofGetKeyPressed('A');
    const bool d = m_keysHeld.count('d') || m_keysHeld.count('D') || ofGetKeyPressed('d') || ofGetKeyPressed('D');
    const bool brake = m_keysHeld.count(' ') || ofGetKeyPressed(' ');

    if (w) prof.throttle += 1.f;
    if (s) prof.throttle -= 1.f;
    if (a) prof.steer -= 1.f;
    if (d) prof.steer += 1.f;
    if (brake) prof.brake = 1.f;

    prof.throttle = glm::clamp(prof.throttle, -1.f, 1.f);
    prof.steer    = glm::clamp(prof.steer, -1.f, 1.f);
}

void ofApp::syncCarNodes() {
    for (auto root : m_cars) {
        if (!m_registry.valid(root) || !m_registry.all_of<car_profile_component>(root))
            continue;
        auto& prof = m_registry.get<car_profile_component>(root);
        if (!m_registry.all_of<ecs::LocalTransform>(root)) continue;

        glm::vec3 center, forward, right, up;
        car_physics::getFrameBasis(m_registry, prof.vehicleBody, center, forward, right, up);
        m_registry.get<ecs::LocalTransform>(root).position = center;
    }
    ecs::TransformSystem::update(m_registry);
}

void ofApp::update() {
    float dt = std::min(float(ofGetLastFrameTime()), 1.f / 30.f);

    pollDrivingInput();

    for (auto root : m_cars) {
        if (!m_registry.valid(root) || !m_registry.all_of<car_profile_component>(root))
            continue;
        car_physics::syncEngineFromConfig(m_registry,
            m_registry.get<car_profile_component>(root));
    }

    {
        entt::entity root = carAt(m_cars, m_driveIndex);
        if (root != entt::null && m_registry.all_of<car_profile_component>(root))
            car_physics::applyDrive(m_registry,
                m_registry.get<car_profile_component>(root), dt);
    }

    m_physics.update(m_registry, dt);

    {
        entt::entity root = carAt(m_cars, m_driveIndex);
        if (root != entt::null && m_registry.all_of<car_profile_component>(root)) {
            auto& prof = m_registry.get<car_profile_component>(root);
            car_physics::applyDriftGrip(m_registry, prof, dt);
            car_physics::updateWheelVisuals(m_registry, prof, dt);
        }
    }

    for (auto root : m_cars) {
        if (root == carAt(m_cars, m_driveIndex)) continue;
        if (!m_registry.valid(root) || !m_registry.all_of<car_profile_component>(root))
            continue;
        car_physics::updateWheelVisuals(m_registry,
            m_registry.get<car_profile_component>(root), dt);
    }

    syncCarNodes();

    for (auto root : m_cars) {
        auto it = m_chaseCams.find(root);
        if (it == m_chaseCams.end() || !it->second) continue;
        if (!m_registry.all_of<car_profile_component>(root)) continue;

        glm::vec3 center, forward, right, up;
        car_physics::getFrameBasis(m_registry,
            m_registry.get<car_profile_component>(root).vehicleBody,
            center, forward, right, up);

        const float chaseBack  = 7.f;
        const float chaseUp    = 2.8f;
        const float chaseSide  = 0.6f;
        glm::vec3 eye = center - forward * chaseBack + up * chaseUp + right * chaseSide;
        it->second->setPosition(eye);
        it->second->lookAt(center + forward * 1.5f, up);
    }
}

void ofApp::draw() {
    bool imguiMouse = ImGui::GetIO().WantCaptureMouse;

    if (m_viewMode < 0) {
        ofxPBDExample::updateViewCamInput(m_worldCam, imguiMouse);
        m_worldCam.begin();
        ofEnableDepthTest();
        drawGround();
        drawObstacles();
        drawAllCars(1.f);
        ofDisableDepthTest();
        m_worldCam.end();
    } else {
        auto root = carAt(m_cars, m_viewMode);
        auto it   = root != entt::null ? m_chaseCams.find(root) : m_chaseCams.end();
        if (it != m_chaseCams.end() && it->second) {
            ofxPBDExample::updateViewCamInput(*it->second, imguiMouse);
            it->second->begin();
            ofEnableDepthTest();
            drawGround();
            drawObstacles();
            if (m_registry.all_of<car_profile_component>(root))
                car_physics::drawCar(m_registry,
                    m_registry.get<car_profile_component>(root), carDrawOpts(1.f));
            for (std::size_t i = 0; i < m_cars.size(); ++i) {
                if (int(i) == m_viewMode) continue;
                auto other = m_cars[i];
                if (m_registry.all_of<car_profile_component>(other)) {
                    auto o = carDrawOpts(0.35f);
                    car_physics::drawCar(m_registry,
                        m_registry.get<car_profile_component>(other), o);
                }
            }
            ofDisableDepthTest();
            it->second->end();
        }
    }

    runtime().setSceneCamera(m_viewMode < 0
        ? &m_worldCam
        : (m_chaseCams.count(carAt(m_cars, m_viewMode))
            ? m_chaseCams[carAt(m_cars, m_viewMode)].get()
            : &m_worldCam));

    if (!runtime().isEditMode()) {
        ofSetColor(255, 255, 255, 80);
        ofDrawBitmapString(
            "CTRL+E — editor  |  0 world  |  1-3 chase  |  WASD drive  |  F wire  |  C colliders",
            14, ofGetHeight() - 14);
    }
}

void ofApp::keyPressed(int key) {
    m_keysHeld.insert(key);

    if (key == '0') {
        m_viewMode = -1;
        return;
    }
    if (key == OF_KEY_TAB) {
        if (!m_cars.empty())
            m_driveIndex = (m_driveIndex + 1) % int(m_cars.size());
        return;
    }
    if (key >= '1' && key <= '9') {
        int idx = key - '1';
        if (idx < int(m_cars.size())) {
            m_driveIndex = idx;
            m_viewMode   = idx;
            runtime().select(m_cars[std::size_t(idx)]);
        }
        return;
    }
    switch (key) {
        case 'r': case 'R': resetCars(); break;
        case 'p': case 'P': m_physics.togglePaused(); break;
        case 'f': case 'F': m_wireframe = !m_wireframe; break;
        case 'c': case 'C': m_showColliders = !m_showColliders; break;
        default: break;
    }
}

void ofApp::keyReleased(int key) {
    m_keysHeld.erase(key);
}
