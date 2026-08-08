#include "ofApp.h"
#include <cmath>
#include <algorithm>

// ============================================================================
void ofApp::setup() {
    ofSetWindowTitle("ofxPBD — Rigid Bodies");
    ofBackground(12, 12, 20);
    ofSetFrameRate(0);
    ofEnableDepthTest();
    ofSetSphereResolution(64);
    ofSetCircleResolution(64);

    // Camera — angled view of the pyramid
    cam.setAutoDistance(false);
    cam.setDistance(22.f);
    cam.setTarget(glm::vec3(0.f, 1.8f, 0.f));
    cam.setNearClip(0.1f);
    cam.setFarClip(500.f);
    ofxPBDExample::setupViewCamReserveLeftClick(cam);

    // Lights — point lights with explicit positions.
    // Key: upper-right-front → lights the front/top of pyramid.
    keyLight.setPosition(10.f, 20.f, 14.f);
    keyLight.setDiffuseColor(ofColor(255, 245, 220));
    keyLight.setSpecularColor(ofColor(255, 255, 255));
    keyLight.setAmbientColor(ofColor(35, 32, 45));

    // Fill: opposite side — softer cool tone.
    fillLight.setPosition(-8.f, 12.f, -10.f);
    fillLight.setDiffuseColor(ofColor(70, 90, 180));
    fillLight.setSpecularColor(ofColor(0, 0, 0));
    fillLight.setAmbientColor(ofColor(15, 14, 22));

    // ImGui
    ImGuiConfigFlags flags = ImGuiConfigFlags_DockingEnable;
#ifndef TARGET_OPENGLES
    flags |= ImGuiConfigFlags_ViewportsEnable;
#endif
    gui.setup(nullptr, false, flags, true);
    if (ImFont* f = ImFonts::LoadDefaultFonts(ImGui::GetIO().Fonts, 15.f))
        gui.setDefaultFont(f);
    gui.rebuildFontsTexture();
    ImTheme::Setup("MicrosoftStyle", 0.f);

    // Physics — match cloth example defaults (damping 0.9995 per substep, not 0.98)
    pbd::SolverConfig cfg;
    cfg.substeps = substeps;
    physics.setup(cfg);

    buildScene();
}

// ============================================================================
void ofApp::update() {
    ofxPBDExample::updateViewCamInput(cam, ImGui::GetIO().WantCaptureMouse);

    // Cull cannonballs that have left the scene
    static const glm::vec3 sceneCenter { 0.f, 2.f, 0.f };
    cannonBalls.erase(std::remove_if(cannonBalls.begin(), cannonBalls.end(),
        [&](BallInfo& bi) {
            if (!reg.valid(bi.entity)) return true;
            auto* p = reg.try_get<pbd::particle>(bi.entity);
            if (p && glm::distance(p->position, sceneCenter) > 60.f) {
                reg.destroy(bi.entity); return true;
            }
            return false;
        }), cannonBalls.end());

    physics.update(reg, ofGetLastFrameTime());
}

// ============================================================================
void ofApp::draw() {
    cam.begin();

    // Process deferred fire requests now that camera matrices are valid
    for (auto& req : pendingFires) spawnBall(req.x, req.y);
    pendingFires.clear();

    drawScene();
    cam.end();

    gui.begin();
    drawUI();
    gui.end();
    gui.draw();
}

// ============================================================================
void ofApp::buildScene() {
    clearScene();

    // Ground at y=0 — broadphase offsets by each sphere's collider radius.
    groundPlane = pbd::makeStaticPlane(reg, { 0.f, 1.f, 0.f }, 0.f, 0.4f, 0.35f);
    wallFront   = pbd::makeStaticPlane(reg, { 0.f, 0.f,  1.f }, -arenaHalf, 0.3f, 0.1f);
    wallBack    = pbd::makeStaticPlane(reg, { 0.f, 0.f, -1.f }, -arenaHalf, 0.3f, 0.1f);
    wallLeft    = pbd::makeStaticPlane(reg, { 1.f, 0.f,  0.f }, -arenaHalf, 0.3f, 0.1f);
    wallRight   = pbd::makeStaticPlane(reg, {-1.f, 0.f,  0.f }, -arenaHalf, 0.3f, 0.1f);

    // Pyramid of coloured spheres — 4-layer FCC-style stack.
    // Layer k:  (4-k) × (4-k) balls, centres in the pockets of the layer below.
    // y_k = r * (1 + k * sqrt(2))
    const float r   = ballRadius;
    const float dy  = r * std::sqrt(2.f);  // height increment per layer

    for (int layer = 0; layer < 4; ++layer) {
        int n = 4 - layer;  // balls per side: 4,3,2,1
        float y = r + float(layer) * dy;
        ofColor col = layerColors[layer];

        for (int i = 0; i < n; ++i) {
            for (int j = 0; j < n; ++j) {
                // Centre positions are offset by one radius per layer
                float x = (float(i) - float(n - 1) * 0.5f) * 2.f * r + float(layer) * r;
                float z = (float(j) - float(n - 1) * 0.5f) * 2.f * r + float(layer) * r;
                auto e = pbd::makeDynamicSphere(reg, { x, y, z }, r, 1.f / (r * r * r));
                pyramidBalls.push_back({ e, col, r });
            }
        }
    }

    // A rack of compliant rigid rods demonstrates the addon's articulated
    // rigid-body API alongside the sphere stack.
    pbd::RigidRodConfig rodCfg;
    rodCfg.inv_mass = 0.35f;
    rodCfg.hinge_compliance = 2e-3f;
    rodCfg.max_swing_angle = glm::radians(55.f);
    for (int i = 0; i < 3; ++i) {
        const glm::vec3 base(-3.5f + float(i) * 1.1f, 4.8f, -3.5f);
        rigidRods.push_back(pbd::makeRigidRod(
            reg, base, base + glm::vec3(0.35f * float(i - 1), -2.2f, 0.f), rodCfg));
    }

    shotCount = 0;
}

// ============================================================================
void ofApp::clearScene() {
    for (auto& bi : pyramidBalls)  if (reg.valid(bi.entity)) reg.destroy(bi.entity);
    for (auto& bi : cannonBalls)   if (reg.valid(bi.entity)) reg.destroy(bi.entity);
    for (auto body : rigidRods) if (reg.valid(body)) pbd::destroyBody(reg, body);
    pyramidBalls.clear();
    cannonBalls.clear();
    rigidRods.clear();

    auto destroyIfValid = [&](entt::entity& e) {
        if (reg.valid(e)) reg.destroy(e);
        e = entt::null;
    };
    destroyIfValid(groundPlane);
    destroyIfValid(wallFront);
    destroyIfValid(wallBack);
    destroyIfValid(wallLeft);
    destroyIfValid(wallRight);
}

// ============================================================================
void ofApp::clearCannonBalls() {
    for (auto& bi : cannonBalls)
        if (reg.valid(bi.entity)) reg.destroy(bi.entity);
    cannonBalls.clear();
}

// ============================================================================
void ofApp::spawnBall(int screenX, int screenY) {
    glm::vec3 camPos = cam.getGlobalPosition();

    // ofCamera::screenToWorld already flips Y internally (passes height−y to
    // glm::unProject), so we pass mouse coordinates as-is.
    glm::vec3 worldFar = cam.screenToWorld(glm::vec3(float(screenX), float(screenY), 1.f));
    glm::vec3 dir      = glm::normalize(worldFar - camPos);

    glm::vec3 spawnPos = camPos + dir * 2.f;
    float invMass = 1.f / std::max(cannonMass, 0.01f);
    auto e = pbd::makeDynamicSphere(reg, spawnPos, cannonRadius, invMass, dir * cannonSpeed);

    if (auto* sc = reg.try_get<pbd::sphere_collider>(e)) {
        sc->restitution = 0.35f;
        sc->friction    = 0.15f;
    }

    cannonBalls.push_back({ e, cannonColor, cannonRadius });
    ++shotCount;
}

// ============================================================================
// Rendering
// ============================================================================

void ofApp::drawScene() {
    drawArena();
    if (wireframe) {
        ofxPBD::drawDebug(reg);
    } else {
        // Pyramid balls
        for (auto& bi : pyramidBalls)
            if (reg.valid(bi.entity))
                if (auto* p = reg.try_get<pbd::particle>(bi.entity))
                    drawBall(p->position, bi.radius, bi.color);

        // Cannonballs
        for (auto& bi : cannonBalls)
            if (reg.valid(bi.entity))
                if (auto* p = reg.try_get<pbd::particle>(bi.entity))
                    drawBall(p->position, bi.radius, bi.color);

        ofPushStyle();
        ofSetLineWidth(8.f);
        ofSetColor(90, 205, 230);
        for (auto body : rigidRods) {
            if (!reg.valid(body)) continue;
            const auto& rod = reg.get<pbd::rigid_body>(body);
            const auto& root = reg.get<pbd::particle>(rod.root_particle);
            const auto& tip = reg.get<pbd::particle>(rod.tip_particle);
            ofDrawLine(root.position, tip.position);
            ofDrawSphere(root.position, 0.10f);
            ofDrawSphere(tip.position, 0.16f);
        }
        ofPopStyle();
    }
}

void ofApp::drawBall(const glm::vec3& pos, float r, const ofColor& col) {
    ofEnableLighting();
    keyLight.enable();
    fillLight.enable();

    ofMaterial mat;
    mat.setDiffuseColor(col);
    mat.setAmbientColor(ofColor(col.r / 4, col.g / 4, col.b / 4));
    mat.setSpecularColor(ofColor(220, 220, 220));
    mat.setShininess(60.f);

    mat.begin();
    ofFill();
    ofDrawSphere(pos, r);
    mat.end();

    keyLight.disable();
    fillLight.disable();
    ofDisableLighting();
}

void ofApp::drawArena() {
    // Solid floor
    ofPushStyle();
    ofSetColor(30, 30, 44);
    ofFill();
    ofPushMatrix();
    ofRotateDeg(90, 1, 0, 0);
    ofDrawPlane(0, 0, arenaHalf * 2.f, arenaHalf * 2.f);
    ofPopMatrix();

    // Grid lines for spatial reference
    ofSetColor(50, 50, 70, 160);
    ofNoFill();
    ofSetLineWidth(0.5f);
    int ticks = int(arenaHalf);
    for (int i = -ticks; i <= ticks; ++i) {
        float f = float(i);
        ofDrawLine(f, 0.f, -arenaHalf, f, 0.f, arenaHalf);
        ofDrawLine(-arenaHalf, 0.f, f, arenaHalf, 0.f, f);
    }
    // Make the four collision planes visible so impacts have an obvious cause.
    ofSetColor(80, 100, 135, 90);
    ofDrawBox(0.f, 2.5f, -arenaHalf, arenaHalf * 2.f, 5.f, 0.04f);
    ofDrawBox(0.f, 2.5f,  arenaHalf, arenaHalf * 2.f, 5.f, 0.04f);
    ofDrawBox(-arenaHalf, 2.5f, 0.f, 0.04f, 5.f, arenaHalf * 2.f);
    ofDrawBox( arenaHalf, 2.5f, 0.f, 0.04f, 5.f, arenaHalf * 2.f);
    ofPopStyle();
}

// ============================================================================
// UI
// ============================================================================

void ofApp::drawUI() {
    ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->WorkPos);
    ImGui::SetNextWindowSize(vp->WorkSize);
    ImGui::SetNextWindowViewport(vp->ID);

    ImGuiWindowFlags rootFlags = ofxPBDExample::dockHostWindowFlags();

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding,   0.f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,    ImVec2(0, 0));
    ImGui::Begin("##rb_dock", nullptr, rootFlags);
    ImGui::PopStyleVar(3);

    ImGuiID id = ImGui::GetID("##rb_dock");
    ImGui::DockSpace(id, ImVec2(0, 0), ImGuiDockNodeFlags_PassthruCentralNode);

    if (!dockLayoutBuilt) {
        ImGui::DockBuilderRemoveNode(id);
        ImGui::DockBuilderAddNode(id, ImGuiDockNodeFlags_DockSpace | ImGuiDockNodeFlags_PassthruCentralNode);
        ImGui::DockBuilderSetNodeSize(id, vp->WorkSize);
        ImGuiID left, center;
        ImGui::DockBuilderSplitNode(id, ImGuiDir_Left, 0.30f, &left, &center);
        ImGui::DockBuilderDockWindow(ICON_FA_BOWLING_BALL " Rigid Bodies", left);
        ImGui::DockBuilderFinish(id);
        dockLayoutBuilt = true;
    }
    ImGui::End();

    if (!ImGui::Begin(ICON_FA_BOWLING_BALL " Rigid Bodies")) { ImGui::End(); return; }

    ImGui::SeparatorText("Stats");
    ImGui::Text("FPS        %d",   (int)ofGetFrameRate());
    ImGui::Text("Shots      %d",   shotCount);
    ImGui::Text("Balls      %d",   (int)(pyramidBalls.size() + cannonBalls.size()));
    ImGui::Text("Particles  %d",   (int)reg.view<pbd::particle>().size());

    ImGui::SeparatorText("Simulation");
    if (ImGui::SliderInt("Substeps", &substeps, 1, 30))
        physics.setSubsteps(substeps);
    if (physics.isPaused()) {
        if (ImGui::Button(ICON_FA_PLAY " Resume", ImVec2(-1, 0))) physics.setPaused(false);
        if (ImGui::Button(ICON_FA_STEP_FORWARD " Step", ImVec2(-1, 0)))
            physics.step(reg, 1.f / 60.f);
    } else {
        if (ImGui::Button(ICON_FA_PAUSE " Pause", ImVec2(-1, 0))) physics.setPaused(true);
    }

    ImGui::SeparatorText("Cannon");
    ImGui::SliderFloat("Radius",  &cannonRadius, 0.1f,  1.5f);
    ImGui::SliderFloat("Mass",    &cannonMass,   0.1f,  50.f);
    ImGui::SliderFloat("Speed",   &cannonSpeed,  2.f,   80.f);
    if (ImGui::Button(ICON_FA_CIRCLE " Clear Cannonballs", ImVec2(-1, 0)))
        clearCannonBalls();

    ImGui::SeparatorText("Scene");
    ImGui::SliderFloat("Ball Radius##stack", &ballRadius, 0.1f, 0.7f);
    if (ImGui::Button(ICON_FA_REDO " Reset Pyramid", ImVec2(-1, 0))) buildScene();

    ImGui::SeparatorText("Render");
    ImGui::Checkbox("Wireframe  (W)", &wireframe);

    ImGui::SeparatorText("Help");
    ImGui::TextDisabled("Left-click  →  fire cannon");
    ImGui::TextDisabled("Right-drag  →  orbit   Middle-drag  →  pan");
    ImGui::TextDisabled("R  →  reset pyramid");
    ImGui::TextDisabled("W  →  wireframe toggle");
    ImGui::TextDisabled("Space  →  pause");

    ImGui::End();
}

// ============================================================================
// Input
// ============================================================================

void ofApp::keyPressed(int key) {
    if (ImGui::GetIO().WantCaptureKeyboard) return;
    switch (key) {
        case 'r': case 'R': buildScene();           break;
        case 'w': case 'W': wireframe = !wireframe;  break;
        case ' ':           physics.togglePaused();  break;
    }
}

void ofApp::mousePressed(int x, int y, int button) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    if (button == OF_MOUSE_BUTTON_LEFT)
        pendingFires.push_back({ x, y });
}

void ofApp::windowResized(int w, int h) {
    dockLayoutBuilt = false;
}
