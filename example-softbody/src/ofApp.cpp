#include "ofApp.h"

static const ofColor kPalette[] = {
    { 220, 80,  50 }, { 60, 180, 220 }, { 80, 200, 100 },
    { 220,180,  40 }, {180,  60, 220 }, { 40, 200, 180 },
};
static const int kPaletteSize = 6;

// ============================================================================
void ofApp::setup() {
    ofSetWindowTitle("ofxPBD — Soft Bodies");
    ofBackground(12, 12, 20);
    ofSetFrameRate(0);
    ofEnableDepthTest();
    // 128 segments gives smooth silhouettes even on large spheres.
    ofSetSphereResolution(128);
    ofSetCircleResolution(128);

    // Camera: target at mid-bounce height so the full fall + squish is in frame.
    cam.setAutoDistance(false);
    cam.setDistance(22.f);
    cam.setTarget(glm::vec3(0.f, 5.f, 0.f));
    // Sensible near/far ratio (~1:500) preserves 24-bit depth precision.
    // Near=0.01 + far=100000 would give a 10,000,000:1 ratio that destroys
    // depth buffer accuracy and causes lighting artefacts on curved surfaces.
    cam.setNearClip(0.1f);
    cam.setFarClip(500.f);
    ofxPBDExample::setupViewCam(cam);

    // Point lights give consistent, predictable illumination from all angles.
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
    cfg.substeps = 20;   // more substeps → stable volume constraints
    physics.setup(cfg);

    // Ground
    pbd::makeStaticPlane(reg, { 0.f, 1.f, 0.f }, 0.f);
    // Walls
    pbd::makeStaticPlane(reg, { 1.f, 0.f, 0.f }, -8.f);
    pbd::makeStaticPlane(reg, {-1.f, 0.f, 0.f }, -8.f);
    pbd::makeStaticPlane(reg, { 0.f, 0.f, 1.f }, -5.f);
    pbd::makeStaticPlane(reg, { 0.f, 0.f,-1.f }, -5.f);

    // Mix spheres and tetras for visual variety on first launch
    for (int i = 0; i < 6; ++i) {
        if (i % 2 == 1) spawnSoftTetra(); else spawnSoftSphere();
    }
}

// ============================================================================
void ofApp::update() {
    ofxPBDExample::updateViewCamInput(cam, ImGui::GetIO().WantCaptureMouse);

    physics.update(reg, ofGetLastFrameTime());
}

// ============================================================================
void ofApp::draw() {
    cam.begin();
    drawScene();
    cam.end();

    gui.begin();
    drawUI();
    gui.end();
    gui.draw();
}

// ============================================================================
void ofApp::spawnSoftSphere() {
    if ((int)softBodies.size() >= maxBodies) return;
    float x = ofRandom(-4.f, 4.f);
    float z = ofRandom(-2.f, 2.f);
    glm::vec3 pos = { x, spawnHeight + ofRandom(0.f, 3.f), z };
    ofColor col = kPalette[softBodies.size() % kPaletteSize];
    auto body = pbd::makeSoftSphere(reg, pos, spawnRadius, volCompliance, distCompliance);
    softBodies.push_back({ body, spawnRadius, col, SoftShape::Sphere });
}

// ============================================================================
void ofApp::spawnSoftTetra() {
    if ((int)softBodies.size() >= maxBodies) return;
    float x = ofRandom(-4.f, 4.f);
    float z = ofRandom(-2.f, 2.f);
    glm::vec3 pos = { x, spawnHeight + ofRandom(0.f, 3.f), z };
    ofColor col = kPalette[softBodies.size() % kPaletteSize];
    auto body = pbd::makeSoftTetra(reg, pos, spawnRadius, volCompliance, distCompliance);
    softBodies.push_back({ body, spawnRadius, col, SoftShape::Tetra });
}

// ============================================================================
void ofApp::resetScene() {
    for (auto& sb : softBodies)
        pbd::destroyBody(reg, sb.body);
    softBodies.clear();
    for (int i = 0; i < 6; ++i) {
        bool spawnTetra = (shapeChoice == 2) || (shapeChoice == 0 && i % 2 == 1);
        if (spawnTetra) spawnSoftTetra(); else spawnSoftSphere();
    }
}

// ============================================================================
void ofApp::drawScene() {
    drawGround();
    drawSoftBodies();
}

void ofApp::drawGround() {
    ofPushStyle();
    ofSetColor(35, 35, 48);
    ofFill();
    ofPushMatrix();
    ofRotateDeg(90, 1, 0, 0);
    ofDrawPlane(0, 0, 60, 60);
    ofPopMatrix();

    ofSetColor(52, 52, 68);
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
    glDisable(GL_CULL_FACE);   // show both sides of tetra faces
    ofFill();

    for (auto& sb : softBodies) {
        if (!reg.valid(sb.body)) continue;
        const auto& body = reg.get<pbd::soft_body>(sb.body);
        if (body.particles.empty()) continue;

        ofMaterial mat;
        mat.setDiffuseColor(sb.color);
        mat.setAmbientColor(ofColor(sb.color.r/4, sb.color.g/4, sb.color.b/4));
        mat.setSpecularColor(ofColor(220, 220, 220));
        mat.setShininess(60.f);
        ofSetColor(sb.color);

        // ---- Tetrahedron: draw the 4 actual triangular faces ---------------
        if (sb.shape == SoftShape::Tetra && body.particles.size() == 4) {
            glm::vec3 v[4];
            bool valid = true;
            for (int i = 0; i < 4; ++i) {
                v[i] = reg.get<pbd::particle>(body.particles[i]).position;
                if (!std::isfinite(v[i].x)) { valid = false; break; }
            }
            if (!valid) continue;

            // Build a flat-shaded mesh; outward normal points away from 4th vertex.
            ofMesh m;
            m.setMode(OF_PRIMITIVE_TRIANGLES);
            auto addFace = [&](int ia, int ib, int ic, int id) {
                glm::vec3 n = glm::normalize(glm::cross(v[ib]-v[ia], v[ic]-v[ia]));
                // Flip winding if normal points toward the opposite vertex.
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

        // ---- Sphere: oblate/prolate spheroid from actual particle extents --
        // particles layout: [0]=centre, [1]=+x, [2]=-x, [3]=+y, [4]=-y, [5]=+z, [6]=-z
        if (body.particles.size() < 7) continue;

        glm::vec3 pc = reg.get<pbd::particle>(body.particles[0]).position;
        if (!std::isfinite(pc.x)) continue;

        // Axis extents: distance from centre to each surface particle.
        auto getR = [&](int idx) -> float {
            const auto& pp = reg.get<pbd::particle>(body.particles[idx]).position;
            if (!std::isfinite(pp.x)) return sb.radius;
            return glm::distance(pp, pc);
        };
        float rx = (getR(1) + getR(2)) * 0.5f;
        float ry = (getR(3) + getR(4)) * 0.5f;
        float rz = (getR(5) + getR(6)) * 0.5f;

        // Clamp to avoid degenerate draws
        rx = std::max(rx, 0.05f);  ry = std::max(ry, 0.05f);  rz = std::max(rz, 0.05f);

        // GL_NORMALIZE re-normalises per-vertex normals after non-uniform
        // ofScale, so the fixed-function lighting remains physically correct.
        glEnable(GL_NORMALIZE);
        ofPushMatrix();
        ofTranslate(pc);
        ofScale(rx, ry, rz);
        mat.begin();
        ofDrawSphere(0, 0, 0, 1.f);   // unit sphere, scaled into an ellipsoid
        mat.end();
        ofPopMatrix();
        glDisable(GL_NORMALIZE);
    }

    glEnable(GL_CULL_FACE);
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
        ImGui::DockBuilderDockWindow(ICON_FA_CIRCLE " Soft Bodies", left);
        ImGui::DockBuilderFinish(id);
        dockLayoutBuilt = true;
    }
    ImGui::End();
}

void ofApp::drawControlPanel() {
    if (!ImGui::Begin(ICON_FA_CIRCLE " Soft Bodies")) { ImGui::End(); return; }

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

    ImGui::SeparatorText("Soft Body");
    ImGui::SliderFloat("Radius",        &spawnRadius,   0.3f, 1.5f);
    if (ImGui::SliderFloat("Volume k",  &volCompliance, 0.f, 5e-2f, "%.5f")) {}
    ImGui::TextDisabled("  0=rigid   higher=squishier");
    if (ImGui::SliderFloat("Spring k",  &distCompliance,0.f, 5e-2f, "%.5f")) {}
    ImGui::SliderFloat("Spawn Y",       &spawnHeight,   4.f, 22.f);
    ImGui::SliderInt("Max Bodies",      &maxBodies,     1, 24);

    ImGui::SeparatorText("Shape");
    ImGui::RadioButton("Mix",    &shapeChoice, 0); ImGui::SameLine();
    ImGui::RadioButton("Sphere", &shapeChoice, 1); ImGui::SameLine();
    ImGui::RadioButton("Tetra",  &shapeChoice, 2);
    ImGui::Spacing();

    // Spawn respects current shape choice
    if (ImGui::Button(ICON_FA_PLUS " Spawn (Space)", ImVec2(-1,0))) {
        bool doTetra = (shapeChoice == 2) ||
                       (shapeChoice == 0 && (softBodies.size() % 2 == 1));
        if (doTetra) spawnSoftTetra(); else spawnSoftSphere();
    }
    if (ImGui::Button(ICON_FA_REDO " Reset", ImVec2(-1,0)))  resetScene();

    ImGui::SeparatorText("Render");
    ImGui::Checkbox("Wireframe  (W)", &wireframe);

    ImGui::SeparatorText("Help");
    ImGui::TextDisabled("Left-drag  →  orbit   Middle-drag  →  pan");
    ImGui::TextDisabled("Scroll  →  zoom   Space  →  spawn");

    ImGui::End();
}

// ============================================================================
void ofApp::keyPressed(int key) {
    if (ImGui::GetIO().WantCaptureKeyboard) return;
    switch (key) {
        case ' ': {
            bool doTetra = (shapeChoice == 2) ||
                           (shapeChoice == 0 && (softBodies.size() % 2 == 1));
            if (doTetra) spawnSoftTetra(); else spawnSoftSphere();
            break;
        }
        case 'r': case 'R': resetScene();               break;
        case 'w': case 'W': wireframe = !wireframe;     break;
    }
}

void ofApp::windowResized(int w, int h) { dockLayoutBuilt = false; }
