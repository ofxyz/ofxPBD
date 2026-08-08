#include "ofApp.h"

static const ofColor kPalette[] = {
    { 220, 80,  50 }, { 60, 180, 220 }, { 80, 200, 100 },
    { 220,180,  40 }, {180,  60, 220 }, { 40, 200, 180 },
};
static const int kPaletteSize = 6;

void ofApp::setup() {
    ofSetWindowTitle("ofxPBD — Soft Bodies (Jelly Drop)");
    ofBackground(12, 12, 20);
    ofSetFrameRate(0);
    ofEnableDepthTest();
    ofSetSphereResolution(96);
    ofSetCircleResolution(96);

    cam.setAutoDistance(false);
    cam.setDistance(22.f);
    cam.setTarget(glm::vec3(0.f, 4.f, 0.f));
    cam.setNearClip(0.1f);
    cam.setFarClip(500.f);
    ofxPBDExample::setupViewCam(cam);

    keyLight.setPointLight();
    keyLight.setPosition(10.f, 20.f, 14.f);
    keyLight.setDiffuseColor(ofColor(255, 245, 220));
    keyLight.setSpecularColor(ofColor(255, 255, 255));
    keyLight.setAmbientColor(ofColor(18, 18, 30));

    fillLight.setPointLight();
    fillLight.setPosition(-8.f, 12.f, -10.f);
    fillLight.setDiffuseColor(ofColor(60, 80, 180));
    fillLight.setSpecularColor(ofColor(0, 0, 0));
    fillLight.setAmbientColor(ofColor(0, 0, 0));

    ImGuiConfigFlags flags = ImGuiConfigFlags_DockingEnable;
#ifndef TARGET_OPENGLES
    flags |= ImGuiConfigFlags_ViewportsEnable;
#endif
    gui.setup(nullptr, false, flags, true);
    if (ImFont* f = ImFonts::LoadDefaultFonts(ImGui::GetIO().Fonts, 15.f))
        gui.setDefaultFont(f);
    gui.rebuildFontsTexture();
    ImTheme::Setup("MicrosoftStyle", 0.f);

    pbd::SolverConfig cfg;
    cfg.substeps = 24;
    cfg.damping  = 0.999f;
    physics.setup(cfg);

    // Walled pit — soft bodies fall in and pile up.
    pbd::makeStaticPlane(reg, { 0.f, 1.f, 0.f }, 0.f, 0.55f, 0.15f);
    pbd::makeStaticPlane(reg, { 1.f, 0.f, 0.f }, -7.f, 0.4f, 0.2f);
    pbd::makeStaticPlane(reg, {-1.f, 0.f, 0.f }, -7.f, 0.4f, 0.2f);
    pbd::makeStaticPlane(reg, { 0.f, 0.f, 1.f }, -5.f, 0.4f, 0.2f);
    pbd::makeStaticPlane(reg, { 0.f, 0.f,-1.f }, -5.f, 0.4f, 0.2f);

    spawnWave();
}

void ofApp::update() {
    ofxPBDExample::updateViewCamInput(cam, ImGui::GetIO().WantCaptureMouse);
    physics.update(reg, ofGetLastFrameTime());
}

void ofApp::draw() {
    cam.begin();
    drawScene();
    cam.end();

    gui.begin();
    drawUI();
    gui.end();
    gui.draw();
}

void ofApp::spawnSoftSphere() {
    if ((int)softBodies.size() >= maxBodies) return;
    float x = ofRandom(-3.5f, 3.5f);
    float z = ofRandom(-2.f, 2.f);
    glm::vec3 pos = { x, spawnHeight + ofRandom(0.f, 2.5f), z };
    ofColor col = kPalette[softBodies.size() % kPaletteSize];
    auto body = pbd::makeSoftSphere(reg, pos, spawnRadius, volCompliance, distCompliance);
    softBodies.push_back({ body, spawnRadius, col, SoftShape::Sphere });
}

void ofApp::spawnSoftTetra() {
    if ((int)softBodies.size() >= maxBodies) return;
    float x = ofRandom(-3.5f, 3.5f);
    float z = ofRandom(-2.f, 2.f);
    glm::vec3 pos = { x, spawnHeight + ofRandom(0.f, 2.5f), z };
    ofColor col = kPalette[softBodies.size() % kPaletteSize];
    auto body = pbd::makeSoftTetra(reg, pos, spawnRadius, volCompliance, distCompliance);
    softBodies.push_back({ body, spawnRadius, col, SoftShape::Tetra });
}

void ofApp::spawnWave() {
    softBodies.clear();
    // Clear only soft bodies; keep walls.
    std::vector<entt::entity> toKill;
    for (auto e : reg.view<pbd::soft_body>())
        toKill.push_back(e);
    for (auto e : toKill)
        pbd::destroyBody(reg, e);

    const int count = 6;
    for (int i = 0; i < count; ++i) {
        if (shapeChoice == 2) spawnSoftTetra();
        else if (shapeChoice == 0 && (i % 2 == 1)) spawnSoftTetra();
        else spawnSoftSphere();
    }
}

void ofApp::resetScene() {
    spawnWave();
}

void ofApp::applyLiveCompliance() {
    for (const auto& entry : softBodies) {
        if (!reg.valid(entry.body)) continue;
        const auto& body = reg.get<pbd::soft_body>(entry.body);
        for (auto ce : body.constraints) {
            if (auto* vc = reg.try_get<pbd::volume_constraint>(ce))
                vc->compliance = volCompliance;
            if (auto* dc = reg.try_get<pbd::distance_constraint>(ce))
                dc->compliance = distCompliance;
        }
    }
}

void ofApp::drawScene() {
    drawGround();
    drawSoftBodies();
}

void ofApp::drawGround() {
    ofPushStyle();
    ofSetColor(28, 30, 42);
    ofFill();
    ofPushMatrix();
    ofRotateDeg(90, 1, 0, 0);
    ofDrawPlane(0, 0, 60, 60);
    ofPopMatrix();

    // Pit outline
    ofSetColor(70, 90, 140, 180);
    ofNoFill();
    ofSetLineWidth(2.f);
    ofDrawBox(0.f, 2.5f, 0.f, 14.f, 5.f, 10.f);
    ofSetLineWidth(1.f);

    ofSetColor(48, 50, 68);
    ofNoFill();
    ofSetLineWidth(0.5f);
    for (int i = -15; i <= 15; ++i) {
        float f = float(i) * 2.f;
        ofDrawLine(f, 0, -30, f, 0, 30);
        ofDrawLine(-30, 0, f, 30, 0, f);
    }
    ofPopStyle();
}

void ofApp::drawSoftBodies() {
    if (wireframe) {
        ofxPBD::drawDebug(reg);
        return;
    }

    ofEnableLighting();
    keyLight.enable();
    fillLight.enable();
    glDisable(GL_CULL_FACE);
    ofFill();

    for (auto& sb : softBodies) {
        if (!reg.valid(sb.body)) continue;
        const auto& body = reg.get<pbd::soft_body>(sb.body);
        if (body.particles.empty()) continue;

        ofMaterial mat;
        mat.setDiffuseColor(sb.color);
        mat.setAmbientColor(ofColor(sb.color.r/4, sb.color.g/4, sb.color.b/4));
        mat.setSpecularColor(ofColor(230, 230, 230));
        mat.setShininess(48.f);
        ofSetColor(sb.color);

        if (sb.shape == SoftShape::Tetra && body.particles.size() == 4) {
            glm::vec3 v[4];
            bool valid = true;
            for (int i = 0; i < 4; ++i) {
                v[i] = reg.get<pbd::particle>(body.particles[i]).position;
                if (!std::isfinite(v[i].x)) { valid = false; break; }
            }
            if (!valid) continue;

            ofMesh m;
            m.setMode(OF_PRIMITIVE_TRIANGLES);
            auto addFace = [&](int ia, int ib, int ic, int id) {
                glm::vec3 n = glm::normalize(glm::cross(v[ib]-v[ia], v[ic]-v[ia]));
                bool flip = glm::dot(n, v[id]-v[ia]) > 0.f;
                if (flip) n = -n;
                m.addNormal(n); m.addVertex(v[ia]);
                m.addNormal(n); m.addVertex(flip ? v[ic] : v[ib]);
                m.addNormal(n); m.addVertex(flip ? v[ib] : v[ic]);
            };
            addFace(0,1,2,3); addFace(0,1,3,2);
            addFace(0,2,3,1); addFace(1,2,3,0);

            mat.begin();
            m.draw();
            mat.end();
            continue;
        }

        if (body.particles.size() < 7) continue;

        glm::vec3 pc = reg.get<pbd::particle>(body.particles[0]).position;
        if (!std::isfinite(pc.x)) continue;

        auto getR = [&](int idx) -> float {
            const auto& pp = reg.get<pbd::particle>(body.particles[idx]).position;
            if (!std::isfinite(pp.x)) return sb.radius;
            return glm::distance(pp, pc);
        };
        float rx = std::max((getR(1) + getR(2)) * 0.5f, 0.05f);
        float ry = std::max((getR(3) + getR(4)) * 0.5f, 0.05f);
        float rz = std::max((getR(5) + getR(6)) * 0.5f, 0.05f);

        glEnable(GL_NORMALIZE);
        ofPushMatrix();
        ofTranslate(pc);
        ofScale(rx, ry, rz);
        mat.begin();
        ofDrawSphere(0, 0, 0, 1.f);
        mat.end();
        ofPopMatrix();
        glDisable(GL_NORMALIZE);
    }

    glEnable(GL_CULL_FACE);
    keyLight.disable();
    fillLight.disable();
    ofDisableLighting();
}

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
        ImGui::DockBuilderSplitNode(id, ImGuiDir_Left, 0.32f, &left, &center);
        ImGui::DockBuilderDockWindow(ICON_FA_CIRCLE " Soft Bodies", left);
        ImGui::DockBuilderFinish(id);
        dockLayoutBuilt = true;
    }
    ImGui::End();
}

void ofApp::drawControlPanel() {
    if (!ImGui::Begin(ICON_FA_CIRCLE " Soft Bodies")) { ImGui::End(); return; }

    ImGui::TextWrapped(
        "Jelly Drop — XPBD soft volumes. Particles + distance springs hold the "
        "skin; a volume constraint keeps them from collapsing. Drop them in the "
        "pit and crank Squish to watch them pancake.");

    ImGui::SeparatorText("Stats");
    ImGui::Text("FPS     %d", (int)ofGetFrameRate());
    ImGui::Text("Bodies  %d / %d", (int)softBodies.size(), maxBodies);

    ImGui::SeparatorText("Simulation");
    int sub = physics.getSubsteps();
    if (ImGui::SliderInt("Substeps", &sub, 1, 40))
        physics.setSubsteps(sub);
    if (physics.isPaused()) {
        if (ImGui::Button(ICON_FA_PLAY " Resume", ImVec2(-1,0)))       physics.setPaused(false);
        if (ImGui::Button(ICON_FA_STEP_FORWARD " Step", ImVec2(-1,0))) physics.step(reg, 1.f/60.f);
    } else {
        if (ImGui::Button(ICON_FA_PAUSE " Pause", ImVec2(-1,0)))       physics.setPaused(true);
    }

    ImGui::SeparatorText("Jelly feel");
    ImGui::SliderFloat("Size", &spawnRadius, 0.3f, 1.5f);
    if (ImGui::SliderFloat("Squish (volume)", &volCompliance, 0.f, 2e-2f, "%.5f"))
        applyLiveCompliance();
    ImGui::TextDisabled("Higher = more pancake on impact (XPBD compliance)");
    if (ImGui::SliderFloat("Skin stretch", &distCompliance, 0.f, 5e-3f, "%.5f"))
        applyLiveCompliance();
    ImGui::TextDisabled("Higher = looser surface / more wobble");
    ImGui::SliderFloat("Drop height", &spawnHeight, 4.f, 22.f);
    ImGui::SliderInt("Max Bodies", &maxBodies, 1, 24);

    ImGui::SeparatorText("Shape");
    ImGui::RadioButton("Jelly balls", &shapeChoice, 1); ImGui::SameLine();
    ImGui::RadioButton("Crystals",    &shapeChoice, 2); ImGui::SameLine();
    ImGui::RadioButton("Mix",         &shapeChoice, 0);
    ImGui::TextDisabled("Balls = soft spheres. Crystals = soft tetrahedra.");
    ImGui::Spacing();

    if (ImGui::Button(ICON_FA_PLUS " Drop one (Space)", ImVec2(-1,0))) {
        if (shapeChoice == 2) spawnSoftTetra();
        else if (shapeChoice == 0 && (softBodies.size() % 2 == 1)) spawnSoftTetra();
        else spawnSoftSphere();
    }
    if (ImGui::Button(ICON_FA_REDO " Reset pile (R)", ImVec2(-1,0)))
        resetScene();

    ImGui::SeparatorText("Render");
    ImGui::Checkbox("Wireframe particles (W)", &wireframe);
    ImGui::Checkbox("Show help", &showHelp);

    if (showHelp) {
        ImGui::SeparatorText("Help");
        ImGui::TextDisabled("Orbit / pan / zoom the camera, then drop jelly.");
        ImGui::TextDisabled("Space spawn   R reset   W wireframe");
    }

    ImGui::End();
}

void ofApp::keyPressed(int key) {
    if (ImGui::GetIO().WantCaptureKeyboard) return;
    switch (key) {
        case ' ': {
            if (shapeChoice == 2) spawnSoftTetra();
            else if (shapeChoice == 0 && (softBodies.size() % 2 == 1)) spawnSoftTetra();
            else spawnSoftSphere();
            break;
        }
        case 'r': case 'R': resetScene();               break;
        case 'w': case 'W': wireframe = !wireframe;     break;
    }
}

void ofApp::windowResized(int w, int h) { dockLayoutBuilt = false; }
