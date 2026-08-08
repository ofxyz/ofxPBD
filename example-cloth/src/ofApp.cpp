#include "ofApp.h"

// ============================================================================
void ofApp::setup() {
    ofSetWindowTitle("ofxPBD — Cloth Cannon");
    ofBackground(14, 14, 22);
    ofSetFrameRate(0);
    ofEnableDepthTest();
    ofSetSphereResolution(64);    // smooth spheres
    ofSetCircleResolution(64);

    // Camera
    cam.setAutoDistance(false);
    cam.setDistance(22.f);
    cam.setTarget(glm::vec3(0.f, 3.f, 0.f));
    cam.setNearClip(0.1f);
    cam.setFarClip(500.f);
    ofxPBDExample::setupViewCamReserveLeftClick(cam);

    // Lights — point lights so we can position them clearly.
    // Key light: upper-right in FRONT of cloth → illuminates front face.
    keyLight.setPosition(8.f, 18.f, 14.f);
    keyLight.setDiffuseColor(ofColor(255, 248, 230));
    keyLight.setSpecularColor(ofColor(255, 255, 255));
    keyLight.setAmbientColor(ofColor(45, 42, 55));

    // Fill light: upper-left BEHIND cloth (negative Z) → illuminates back face.
    fillLight.setPosition(-7.f, 12.f, -14.f);
    fillLight.setDiffuseColor(ofColor(90, 110, 200));
    fillLight.setSpecularColor(ofColor(0, 0, 0));
    fillLight.setAmbientColor(ofColor(20, 18, 28));

    // Materials — higher ambient so the cloth is never completely dark on its back.
    matCloth.setDiffuseColor(ofColor(210, 190, 150));
    matCloth.setAmbientColor(ofColor(110, 100, 80));
    matCloth.setSpecularColor(ofColor(70, 70, 50));
    matCloth.setShininess(8.f);

    matBall.setDiffuseColor(ofColor(220, 80, 50));
    matBall.setAmbientColor(ofColor(60, 20, 10));
    matBall.setSpecularColor(ofColor(255, 180, 150));
    matBall.setShininess(90.f);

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

    // Physics
    pbd::SolverConfig cfg;
    cfg.substeps = 14;
    cfg.enable_cloth_self_collision = false;
    physics.setup(cfg);

    resetScene();
}

// ============================================================================
void ofApp::update() {
    ofxPBDExample::updateViewCamInput(cam, ImGui::GetIO().WantCaptureMouse);

    // Remove balls that have flown far outside the scene
    static const glm::vec3 sceneCenter { 0.f, 4.f, 0.f };
    balls.erase(std::remove_if(balls.begin(), balls.end(), [&](entt::entity e) {
        if (!reg.valid(e)) return true;
        auto* p = reg.try_get<pbd::particle>(e);
        if (p && glm::distance(p->position, sceneCenter) > 50.f) {
            reg.destroy(e); return true;
        }
        return false;
    }), balls.end());

    physics.update(reg, ofGetLastFrameTime());

    if (reg.valid(clothBody))
        pbd_kit::syncClothMesh(reg, clothBody, clothMesh);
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
void ofApp::exit() {}

// ============================================================================
void ofApp::resetScene() {
    // Destroy previous bodies
    if (reg.valid(clothBody)) pbd::destroyBody(reg, clothBody);
    clearBalls();

    // Cloth — vertical curtain centred on x=0, top at y=8
    float halfW = float(clothCols - 1) * clothSpacing * 0.5f;
    glm::vec3 origin = { -halfW, 8.f, 0.f };
    // Lighter than cannon balls (mass 2 default) so momentum transfer reads clearly.
    clothBody = pbd_kit::makePhysicsCloth(reg, clothMesh,
                                           clothCols, clothRows, clothSpacing,
                                           origin,
                                           { 1.f, 0.f, 0.f },
                                           { 0.f,-1.f, 0.f },
                                           0.85f);

    // Apply live compliance values to all constraints of this cloth
    const auto& cb = reg.get<pbd::cloth_body>(clothBody);
    for (auto ce : cb.constraints) {
        if (auto* dc = reg.try_get<pbd::distance_constraint>(ce)) {
            // Skip-1 bend constraints have non-zero rest compliance already;
            // scale by user sliders relative to default.
            bool isBend = dc->rest_len > clothSpacing * 1.5f;
            dc->compliance = isBend ? bendCompliance : edgeCompliance();
        }
    }

    // No ground plane — open world, balls that miss the cloth are culled by distance.
}

// ============================================================================
void ofApp::clearBalls() {
    for (auto e : balls)
        if (reg.valid(e)) reg.destroy(e);
    balls.clear();
}

void ofApp::syncBallMasses() {
    const float inv = 1.f / std::max(ballMass, 0.01f);
    for (auto e : balls) {
        if (!reg.valid(e)) continue;
        if (auto* p = reg.try_get<pbd::particle>(e))
            p->inv_mass = inv;
    }
}

// ============================================================================
void ofApp::spawnBall(int screenX, int screenY) {
    glm::vec3 camPos = cam.getGlobalPosition();

    // ofCamera::screenToWorld already flips Y internally (passes height−y to
    // glm::unProject), so we pass mouse coordinates as-is.
    glm::vec3 worldFar = cam.screenToWorld(glm::vec3(float(screenX), float(screenY), 1.f));
    glm::vec3 dir      = glm::normalize(worldFar - camPos);

    glm::vec3 spawnPos = camPos + dir * 2.f;
    float invMass = 1.f / std::max(ballMass, 0.01f);
    auto e = pbd::makeDynamicSphere(reg, spawnPos, ballRadius, invMass, dir * ballSpeed);
    if (auto* sc = reg.try_get<pbd::sphere_collider>(e)) {
        sc->friction    = 0.08f;
        sc->restitution = 0.55f;
    }
    balls.push_back(e);
}

// ============================================================================
// Rendering
// ============================================================================

void ofApp::drawScene() {
    drawGrid();
    if (wireframe) {
        ofxPBD::drawDebug(reg);
    } else {
        drawCloth();
        drawBalls();
    }
}

void ofApp::drawGrid() {
    // Subtle reference grid at y = 0 — no solid floor, just spatial cues.
    ofPushStyle();
    ofSetColor(44, 44, 60, 140);
    ofNoFill();
    ofSetLineWidth(0.5f);
    for (int i = -20; i <= 20; ++i) {
        float f = float(i) * 2.f;
        ofDrawLine(f,  0.f, -40.f, f,  0.f, 40.f);
        ofDrawLine(-40.f, 0.f, f,  40.f, 0.f, f);
    }
    ofPopStyle();
}

void ofApp::drawCloth() {
    if (clothMesh.getNumVertices() == 0) return;
    ofEnableLighting();
    keyLight.enable();
    fillLight.enable();
    matCloth.begin();
    ofFill();
    // Two-sided: disable face culling so both front and back are lit.
    glDisable(GL_CULL_FACE);
    // Polygon offset pushes cloth's depth values slightly back so balls always
    // win the depth test at contact zones, preventing cloth Z-fighting through balls.
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(1.5f, 1.5f);
    clothMesh.draw();
    glDisable(GL_POLYGON_OFFSET_FILL);
    glEnable(GL_CULL_FACE);
    matCloth.end();
    keyLight.disable();
    fillLight.disable();
    ofDisableLighting();
}

void ofApp::drawBalls() {
    ofEnableLighting();
    keyLight.enable();
    fillLight.enable();
    matBall.begin();
    for (auto e : balls) {
        if (!reg.valid(e)) continue;
        if (auto* p = reg.try_get<pbd::particle>(e)) {
            auto* sc = reg.try_get<pbd::sphere_collider>(e);
            ofDrawSphere(p->position, sc ? sc->radius : ballRadius);
        }
    }
    matBall.end();
    keyLight.disable();
    fillLight.disable();
    ofDisableLighting();
}

// ============================================================================
// UI
// ============================================================================

void ofApp::drawUI() {
    drawDockspace();
    drawControlPanel();
}

void ofApp::drawDockspace() {
    ImGuiViewport* vp = ImGui::GetMainViewport();
    ImGui::SetNextWindowPos(vp->WorkPos);
    ImGui::SetNextWindowSize(vp->WorkSize);
    ImGui::SetNextWindowViewport(vp->ID);

    ImGuiWindowFlags flags = ofxPBDExample::dockHostWindowFlags();

    ImGui::PushStyleVar(ImGuiStyleVar_WindowRounding,   0.f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowBorderSize, 0.f);
    ImGui::PushStyleVar(ImGuiStyleVar_WindowPadding,    ImVec2(0,0));
    ImGui::Begin("##pbd_dock", nullptr, flags);
    ImGui::PopStyleVar(3);

    ImGuiID id = ImGui::GetID("##pbd_dock");
    ImGui::DockSpace(id, ImVec2(0,0), ImGuiDockNodeFlags_PassthruCentralNode);

    if (!dockLayoutBuilt) {
        ImGui::DockBuilderRemoveNode(id);
        ImGui::DockBuilderAddNode(id, ImGuiDockNodeFlags_DockSpace | ImGuiDockNodeFlags_PassthruCentralNode);
        ImGui::DockBuilderSetNodeSize(id, vp->WorkSize);
        ImGuiID left, center;
        ImGui::DockBuilderSplitNode(id, ImGuiDir_Left, 0.30f, &left, &center);
        ImGui::DockBuilderDockWindow(ICON_FA_WIND " Cloth Cannon", left);
        ImGui::DockBuilderFinish(id);
        dockLayoutBuilt = true;
    }
    ImGui::End();
}

void ofApp::drawControlPanel() {
    if (!ImGui::Begin(ICON_FA_WIND " Cloth Cannon")) { ImGui::End(); return; }

    ImGui::SeparatorText("Stats");
    ImGui::Text("FPS       %d", (int)ofGetFrameRate());
    ImGui::Text("Balls     %d", (int)balls.size());
    int nParticles = (int)reg.view<pbd::particle>().size();
    ImGui::Text("Particles %d", nParticles);

    ImGui::SeparatorText("Simulation");
    int sub = physics.getSubsteps();
    if (ImGui::SliderInt("Substeps", &sub, 1, 30))
        physics.setSubsteps(sub);
    if (physics.isPaused()) {
        if (ImGui::Button(ICON_FA_PLAY " Resume", ImVec2(-1,0)))   physics.setPaused(false);
        if (ImGui::Button(ICON_FA_STEP_FORWARD " Step", ImVec2(-1,0)))
            physics.step(reg, 1.f/60.f);
    } else {
        if (ImGui::Button(ICON_FA_PAUSE " Pause", ImVec2(-1,0)))    physics.setPaused(true);
    }

    ImGui::SeparatorText("Cloth Size");
    {
        bool rebuild = false;
        ImGui::SliderInt("Columns",    &clothCols,    4, 60);
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SliderInt("Rows",       &clothRows,    4, 50);
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SliderFloat("Step Size",&clothSpacing, 0.10f, 1.0f, "%.2f");
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::TextDisabled("  width  ~%.1f  height ~%.1f",
            float(clothCols - 1) * clothSpacing,
            float(clothRows - 1) * clothSpacing);
        if (rebuild) resetScene();
    }

    ImGui::SeparatorText("Cloth");
    bool changed = false;
    changed |= ImGui::SliderFloat("Stretch",          &stretch,        0.f, 3.f, "%.2f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("0 = stiff — edges keep rest length (pinned corners fixed).\n"
                          "Raise to let the sheet elongate and droop under gravity.");
    changed |= ImGui::SliderFloat("Bend Resist",    &bendCompliance, 0.f, 1e-1f, "%.4f");
    if (ImGui::IsItemHovered())
        ImGui::SetTooltip("Skip-1 bend links — lower = stiffer, higher = easier folding");
    if (changed) {
        // Live-update constraint compliances on the existing cloth
        if (reg.valid(clothBody)) {
            const auto& cb = reg.get<pbd::cloth_body>(clothBody);
            for (auto ce : cb.constraints) {
                if (auto* dc = reg.try_get<pbd::distance_constraint>(ce)) {
                    bool isBend = dc->rest_len > clothSpacing * 1.5f;
                    dc->compliance = isBend ? bendCompliance : edgeCompliance();
                }
            }
        }
    }
    if (ImGui::Button(ICON_FA_REDO " Reset Cloth", ImVec2(-1,0))) resetScene();

    ImGui::SeparatorText("Cannon");
    ImGui::SliderFloat("Ball Radius", &ballRadius, 0.05f, 1.5f);
    if (ImGui::SliderFloat("Ball Mass", &ballMass, 0.1f, 50.f))
        syncBallMasses();
    ImGui::SliderFloat("Speed",       &ballSpeed,  2.f,  80.f);
    if (ImGui::Button(ICON_FA_CIRCLE " Clear Balls", ImVec2(-1,0))) clearBalls();

    ImGui::SeparatorText("Render");
    ImGui::Checkbox("Wireframe  (W)", &wireframe);

    ImGui::SeparatorText("Help");
    ImGui::TextDisabled("Mass affects all balls in flight");
    ImGui::TextDisabled("Left-click  →  fire");
    ImGui::TextDisabled("Right-drag  →  orbit   Middle-drag  →  pan");
    ImGui::TextDisabled("R  →  reset cloth");
    ImGui::TextDisabled("C  →  clear balls");
    ImGui::TextDisabled("W  →  wireframe toggle");
    ImGui::TextDisabled("Space  →  pause");

    ImGui::End();
}

// ============================================================================
// Input
// ============================================================================

void ofApp::keyPressed(int key) {
    keysHeld.insert(key);
    if (ImGui::GetIO().WantCaptureKeyboard) return;
    switch (key) {
        case 'r': case 'R': resetScene();           break;
        case 'c': case 'C': clearBalls();            break;
        case 'w': case 'W': wireframe = !wireframe;  break;
        case ' ':           physics.togglePaused();  break;
    }
}

void ofApp::keyReleased(int key) { keysHeld.erase(key); }

void ofApp::mousePressed(int x, int y, int button) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    if (button == OF_MOUSE_BUTTON_LEFT)
        pendingFires.push_back({ x, y });
}

void ofApp::windowResized(int w, int h) {
    dockLayoutBuilt = false;
}
