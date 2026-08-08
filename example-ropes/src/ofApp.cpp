#include "ofApp.h"

// ============================================================================
void ofApp::setup() {
    ofSetWindowTitle("ofxPBD — Rope Bridge");
    ofBackground(10, 12, 22);
    ofSetFrameRate(0);
    ofEnableDepthTest();
    ofSetSphereResolution(64);
    ofSetCircleResolution(64);

    cam.setAutoDistance(false);
    // Bridge hangs at y≈3.5–6, spans x=-7..7.  setDistance places the camera
    // directly in front along +Z; target at y=4.5 centres the bridge in frame.
    // Never use setPosition+lookAt with ofEasyCam — it causes a 180° roll.
    cam.setDistance(26.f);
    cam.setTarget(glm::vec3(0.f, 4.5f, 0.f));
    cam.setNearClip(0.1f);
    cam.setFarClip(500.f);
    ofxPBDExample::setupViewCamReserveLeftClick(cam);

    // Point lights with explicit positions for accurate per-surface illumination.
    // Key: upper-right-front — main light, warm tone.
    keyLight.setPosition(10.f, 20.f, 14.f);
    keyLight.setDiffuseColor(ofColor(255, 248, 220));
    keyLight.setSpecularColor(ofColor(255, 255, 255));
    keyLight.setAmbientColor(ofColor(40, 38, 50));

    // Fill: opposite diagonal — cool, low intensity.
    fillLight.setPosition(-8.f, 12.f, -10.f);
    fillLight.setDiffuseColor(ofColor(60, 80, 170));
    fillLight.setSpecularColor(ofColor(0, 0, 0));
    fillLight.setAmbientColor(ofColor(15, 14, 22));

    matRope.setDiffuseColor(ofColor(185, 145, 90));
    matRope.setAmbientColor(ofColor(90, 70, 42));    // generous ambient so ropes aren't black
    matRope.setSpecularColor(ofColor(230, 200, 150));
    matRope.setShininess(20.f);

    matWalker.setDiffuseColor(ofColor(80, 160, 220));
    matWalker.setAmbientColor(ofColor(25, 55, 85));
    matWalker.setSpecularColor(ofColor(200, 230, 255));
    matWalker.setShininess(80.f);

    matPlank.setDiffuseColor(ofColor(145, 105, 62));
    matPlank.setAmbientColor(ofColor(70, 50, 28));
    matPlank.setSpecularColor(ofColor(190, 160, 110));
    matPlank.setShininess(10.f);

    matBall.setDiffuseColor(ofColor(220, 80, 50));
    matBall.setAmbientColor(ofColor(70, 22, 12));
    matBall.setSpecularColor(ofColor(255, 180, 150));
    matBall.setShininess(90.f);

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
    cfg.substeps = 18;
    physics.setup(cfg);

    buildBridge();
}

// ============================================================================
void ofApp::buildBridge() {
    groundPlane = pbd::makeStaticPlane(reg, {0.f, 1.f, 0.f}, 0.f);

    windEntity = reg.create();
    auto& wf   = reg.emplace<pbd::wind_force>(windEntity);
    wf.direction = { 0.f, 0.f, 1.f };
    wf.strength  = windStrength;

    float halfSpan = bridgeSpan * 0.5f;
    float hw       = bridgeWidth * 0.5f;
    int   n        = bridgeSegments;

    // Parabolic catenary points shared by both rails and the deck
    auto railPts = [&](float z) {
        std::vector<glm::vec3> pts;
        pts.reserve(n + 1);
        for (int i = 0; i <= n; ++i) {
            float t   = float(i) / float(n);
            float x   = -halfSpan + t * bridgeSpan;
            float sag = 4.f * t * (1.f - t) * 2.5f;
            float y   = bridgeHeight - sag;
            pts.push_back({ x, y, z });
        }
        return pts;
    };

    // Left and right handrail ropes (pinned at both ends via inv_mass=0)
    ropeL = pbd::makeRope(reg, railPts(-hw), bridgeCompliance, 1.f, 0.f);
    ropeR = pbd::makeRope(reg, railPts(+hw), bridgeCompliance, 1.f, 0.f);
    const auto& rbl = reg.get<pbd::rope_body>(ropeL);
    const auto& rbr = reg.get<pbd::rope_body>(ropeR);
    reg.get<pbd::particle>(rbl.particles.back()).inv_mass = 0.f;
    reg.get<pbd::particle>(rbr.particles.back()).inv_mass = 0.f;

    // ── Center deck particles at z=0 ──────────────────────────────────────
    // These are the physical walkway: the walker sphere rests on them.
    // Each deck particle is connected to the matching left and right rail
    // particle by a rigid strut (distance constraint), so the deck hangs
    // like a classic rope bridge floor.
    deckParticles.clear();
    auto deckPts = railPts(0.f);   // same catenary, middle z
    for (int i = 0; i <= n; ++i) {
        auto e  = reg.create();
        auto& p = reg.emplace<pbd::particle>(e);
        p.position = p.prev_position = deckPts[i];
        p.velocity = {};
        p.inv_mass = (i == 0 || i == n) ? 0.f : 1.f;  // pin both ends
        p.body_id  = -1;   // collides with everything
        deckParticles.push_back(e);
    }

    // Deck longitudinal rope
    for (int i = 0; i < n; ++i) {
        auto ce  = reg.create();
        auto& dc = reg.emplace<pbd::distance_constraint>(ce);
        dc.a         = deckParticles[i];
        dc.b         = deckParticles[i + 1];
        dc.rest_len  = glm::distance(deckPts[i], deckPts[i + 1]);
        dc.compliance = bridgeCompliance;
        crossConstraints.push_back(ce);
    }

    // Struts: deck → left rail and deck → right rail (maintain bridge width)
    for (int i = 0; i <= n; ++i) {
        auto addStrut = [&](entt::entity a, entt::entity b) {
            auto ce  = reg.create();
            auto& dc = reg.emplace<pbd::distance_constraint>(ce);
            const auto& pa = reg.get<pbd::particle>(a);
            const auto& pb = reg.get<pbd::particle>(b);
            dc.a = a;  dc.b = b;
            dc.rest_len  = glm::distance(pa.position, pb.position);
            dc.compliance = 0.f;
            crossConstraints.push_back(ce);
        };
        addStrut(deckParticles[i], rbl.particles[i]);
        addStrut(deckParticles[i], rbr.particles[i]);
    }

    // Rail-to-rail handrail cross-links (visual planks / stiffness)
    for (int i = 0; i <= n; ++i) {
        auto ce  = reg.create();
        auto& dc = reg.emplace<pbd::distance_constraint>(ce);
        dc.a         = rbl.particles[i];
        dc.b         = rbr.particles[i];
        dc.rest_len  = bridgeWidth;
        dc.compliance = 0.f;
        crossConstraints.push_back(ce);
    }

    // Walker — placed just above deck particle[1] (left side, not pinned)
    const auto& dp1 = reg.get<pbd::particle>(deckParticles[1]);
    walker = pbd::makeDynamicSphere(reg,
        glm::vec3(dp1.position.x, dp1.position.y + walkerRadius * 0.4f, 0.f),
        walkerRadius, 0.3f);
    walkerTargetX = 0.f;   // walk to bridge center
}

// ============================================================================
void ofApp::resetBridge() {
    if (reg.valid(ropeL)) pbd::destroyBody(reg, ropeL);
    if (reg.valid(ropeR)) pbd::destroyBody(reg, ropeR);
    for (auto e : crossConstraints) if (reg.valid(e)) reg.destroy(e);
    crossConstraints.clear();
    for (auto e : deckParticles)    if (reg.valid(e)) reg.destroy(e);
    deckParticles.clear();
    if (reg.valid(walker))      reg.destroy(walker);
    if (reg.valid(groundPlane)) reg.destroy(groundPlane);
    if (reg.valid(windEntity))  reg.destroy(windEntity);
    ropeL = ropeR = walker = groundPlane = windEntity = entt::null;
    clearBalls();
    buildBridge();
}

// ============================================================================
void ofApp::update() {
    ofxPBDExample::updateViewCamInput(cam, ImGui::GetIO().WantCaptureMouse);

    // Walker keyboard control
    float dt = ofGetLastFrameTime();
    float halfSpan = bridgeSpan * 0.5f;
    if (!ImGui::GetIO().WantCaptureKeyboard) {
        if (keysHeld.count(OF_KEY_LEFT)  || keysHeld.count('a') || keysHeld.count('A'))
            walkerTargetX -= walkerSpeed * dt;
        if (keysHeld.count(OF_KEY_RIGHT) || keysHeld.count('d') || keysHeld.count('D'))
            walkerTargetX += walkerSpeed * dt;
        walkerTargetX = glm::clamp(walkerTargetX, -halfSpan + 0.1f, halfSpan - 0.1f);
    }

    // Drive walker by adjusting velocity toward target X
    if (reg.valid(walker)) {
        auto& wp    = reg.get<pbd::particle>(walker);
        float dx    = walkerTargetX - wp.position.x;
        wp.velocity.x = dx * 6.f;
        // Clamp horizontal speed
        wp.velocity.x = glm::clamp(wp.velocity.x, -walkerSpeed * 2.f, walkerSpeed * 2.f);
        // Keep walker centred in z
        wp.velocity.z = -wp.position.z * 4.f;
    }

    // Cull balls that have fallen or flown far away
    static const glm::vec3 bridgeCenter { 0.f, 5.f, 0.f };
    balls.erase(std::remove_if(balls.begin(), balls.end(), [&](entt::entity e) {
        if (!reg.valid(e)) return true;
        auto* p = reg.try_get<pbd::particle>(e);
        if (p && glm::distance(p->position, bridgeCenter) > 60.f) {
            reg.destroy(e); return true;
        }
        return false;
    }), balls.end());

    // Turbulent wind: layered sine waves for a natural gust feel
    float t = ofGetElapsedTimef();
    float gust = 0.6f
               + 0.25f * std::sin(t * 1.2f)
               + 0.15f * std::sin(t * 3.1f + 0.9f);
    if (reg.valid(windEntity))
        reg.get<pbd::wind_force>(windEntity).strength = windStrength * gust;

    physics.update(reg, dt);
}

// ============================================================================
void ofApp::draw() {
    cam.begin();
    for (auto& req : pendingFires) fireBall(req.x, req.y);
    pendingFires.clear();
    drawScene();
    cam.end();

    gui.begin();
    drawUI();
    gui.end();
    gui.draw();
}

// ============================================================================
void ofApp::drawScene() {
    drawGround();
    if (wireframe) {
        ofxPBD::drawDebug(reg);
    } else {
        drawBridge();
        drawWalker();
        drawBalls();
    }
}

void ofApp::drawGround() {
    ofPushStyle();
    ofSetColor(32, 34, 48);
    ofFill();
    ofPushMatrix();
    ofRotateDeg(90, 1, 0, 0);
    ofDrawPlane(0, 0, 80, 80);
    ofPopMatrix();

    ofSetColor(48, 50, 68);
    ofNoFill();
    ofSetLineWidth(0.5f);
    for (int i = -20; i <= 20; ++i) {
        float f = float(i) * 2.f;
        ofDrawLine(f, 0, -40, f, 0, 40);
        ofDrawLine(-40, 0, f, 40, 0, f);
    }
    ofPopStyle();
}

// Helper: draw a 3D cylinder segment between two world-space points.
// ofDrawCylinder extends along local Y, so we put 'axis' in column 1 (Y).
static void drawSegment(const glm::vec3& a, const glm::vec3& b, float radius) {
    glm::vec3 diff = b - a;
    float len = glm::length(diff);
    if (len < 1e-5f) return;
    glm::vec3 axis  = diff / len;                       // desired local Y
    glm::vec3 ref   = (std::abs(axis.y) < 0.9f) ? glm::vec3(0,1,0) : glm::vec3(1,0,0);
    glm::vec3 perp  = glm::normalize(glm::cross(axis, ref));   // local X
    glm::vec3 binorm= glm::cross(axis, perp);                   // local Z

    // Column-major: col0=X, col1=Y(=axis), col2=Z, col3=translation
    glm::mat4 m(1.f);
    m[0] = glm::vec4(perp,            0.f);
    m[1] = glm::vec4(axis,            0.f);   // ← cylinder axis along rope direction
    m[2] = glm::vec4(binorm,          0.f);
    m[3] = glm::vec4((a + b) * 0.5f, 1.f);

    ofPushMatrix();
    ofMultMatrix(m);
    ofDrawCylinder(0, 0, 0, radius, len);
    ofPopMatrix();
}

void ofApp::drawBridge() {
    if (!reg.valid(ropeL) || !reg.valid(ropeR)) return;
    if (deckParticles.empty()) return;

    ofEnableLighting();
    keyLight.enable();
    fillLight.enable();

    const auto& rbl = reg.get<pbd::rope_body>(ropeL);
    const auto& rbr = reg.get<pbd::rope_body>(ropeR);
    int n = int(rbl.particles.size());

    const float ropeR_vis   = 0.04f;   // rope tube radius
    const float jointR      = 0.07f;   // sphere at each node
    const float strutR      = 0.025f;  // thin vertical struts

    // ── Handrail ropes (left & right) ──────────────────────────────────
    matRope.begin();
    for (int i = 0; i + 1 < n; ++i) {
        const auto& pL  = reg.get<pbd::particle>(rbl.particles[i]);
        const auto& pLN = reg.get<pbd::particle>(rbl.particles[i + 1]);
        const auto& pR  = reg.get<pbd::particle>(rbr.particles[i]);
        const auto& pRN = reg.get<pbd::particle>(rbr.particles[i + 1]);
        drawSegment(pL.position, pLN.position, ropeR_vis);
        drawSegment(pR.position, pRN.position, ropeR_vis);
    }
    // Joint spheres at each node
    for (int i = 0; i < n; ++i) {
        ofDrawSphere(reg.get<pbd::particle>(rbl.particles[i]).position, jointR);
        ofDrawSphere(reg.get<pbd::particle>(rbr.particles[i]).position, jointR);
    }
    matRope.end();

    // ── Deck rope (center) ──────────────────────────────────────────────
    int nd = int(deckParticles.size());
    matRope.begin();
    for (int i = 0; i + 1 < nd; ++i) {
        const auto& dA = reg.get<pbd::particle>(deckParticles[i]);
        const auto& dB = reg.get<pbd::particle>(deckParticles[i + 1]);
        drawSegment(dA.position, dB.position, ropeR_vis);
    }
    matRope.end();

    // ── Struts: deck → each rail ────────────────────────────────────────
    matRope.begin();
    for (int i = 0; i < nd && i < n; ++i) {
        const auto& dP  = reg.get<pbd::particle>(deckParticles[i]);
        const auto& pL  = reg.get<pbd::particle>(rbl.particles[i]);
        const auto& pR  = reg.get<pbd::particle>(rbr.particles[i]);
        drawSegment(dP.position, pL.position, strutR);
        drawSegment(dP.position, pR.position, strutR);
    }
    matRope.end();

    // ── Planks every 2 segments ─────────────────────────────────────────
    matPlank.begin();
    for (int i = 0; i < nd && i < n; i += 2) {
        const auto& pL = reg.get<pbd::particle>(rbl.particles[i]);
        const auto& pR = reg.get<pbd::particle>(rbr.particles[i]);
        glm::vec3 mid  = (pL.position + pR.position) * 0.5f;
        glm::vec3 side = pR.position - pL.position;
        float     len  = glm::length(side);
        if (len < 1e-4f) continue;

        glm::vec3 s = glm::normalize(side);
        // Angle between s and +X axis, around Y
        float ang = glm::degrees(std::acos(glm::clamp(glm::dot(s, glm::vec3(1,0,0)), -1.f, 1.f)));
        if (glm::cross(s, glm::vec3(1,0,0)).y < 0.f) ang = -ang;

        ofPushMatrix();
        ofTranslate(mid);
        ofRotateDeg(ang, 0, 1, 0);
        ofDrawBox(0, 0, 0, len, 0.06f, 0.28f);
        ofPopMatrix();
    }
    matPlank.end();

    keyLight.disable();
    fillLight.disable();
    ofDisableLighting();
}

void ofApp::drawWalker() {
    if (!reg.valid(walker)) return;
    const auto& p = reg.get<pbd::particle>(walker);
    ofEnableLighting();
    keyLight.enable(); fillLight.enable();
    matWalker.begin();
    ofDrawSphere(p.position, walkerRadius);
    matWalker.end();
    keyLight.disable(); fillLight.disable();
    ofDisableLighting();
}

// ============================================================================
void ofApp::fireBall(int screenX, int screenY) {
    glm::vec3 camPos   = cam.getGlobalPosition();
    // ofCamera::screenToWorld already handles the Y-flip internally.
    glm::vec3 worldFar = cam.screenToWorld(glm::vec3(float(screenX), float(screenY), 1.f));
    glm::vec3 dir      = glm::normalize(worldFar - camPos);
    glm::vec3 spawnPos = camPos + dir * 2.f;
    float invMass      = 1.f / std::max(ballMass, 0.01f);
    auto e = pbd::makeDynamicSphere(reg, spawnPos, ballRadius, invMass, dir * ballSpeed);
    balls.push_back(e);
}

void ofApp::clearBalls() {
    for (auto e : balls) if (reg.valid(e)) reg.destroy(e);
    balls.clear();
}

void ofApp::drawBalls() {
    ofEnableLighting();
    keyLight.enable(); fillLight.enable();
    matBall.begin();
    for (auto e : balls) {
        if (!reg.valid(e)) continue;
        if (auto* p = reg.try_get<pbd::particle>(e)) {
            auto* sc = reg.try_get<pbd::sphere_collider>(e);
            ofDrawSphere(p->position, sc ? sc->radius : ballRadius);
        }
    }
    matBall.end();
    keyLight.disable(); fillLight.disable();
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
        ImGui::DockBuilderDockWindow(ICON_FA_ANCHOR " Rope Bridge", left);
        ImGui::DockBuilderFinish(id);
        dockLayoutBuilt = true;
    }
    ImGui::End();
}

void ofApp::drawControlPanel() {
    if (!ImGui::Begin(ICON_FA_ANCHOR " Rope Bridge")) { ImGui::End(); return; }

    ImGui::SeparatorText("Stats");
    ImGui::Text("FPS %d", (int)ofGetFrameRate());
    if (reg.valid(walker)) {
        const auto& p = reg.get<pbd::particle>(walker);
        ImGui::Text("Walker X  %.2f", p.position.x);
        ImGui::Text("Walker Y  %.2f", p.position.y);
    }

    ImGui::SeparatorText("Simulation");
    int sub = physics.getSubsteps();
    if (ImGui::SliderInt("Substeps", &sub, 1, 30)) physics.setSubsteps(sub);
    if (physics.isPaused()) {
        if (ImGui::Button(ICON_FA_PLAY " Resume", ImVec2(-1,0)))       physics.setPaused(false);
        if (ImGui::Button(ICON_FA_STEP_FORWARD " Step", ImVec2(-1,0))) physics.step(reg, 1.f/60.f);
    } else {
        if (ImGui::Button(ICON_FA_PAUSE " Pause", ImVec2(-1,0)))       physics.setPaused(true);
    }

    ImGui::SeparatorText("Bridge Geometry");
    {
        bool rebuild = false;
        ImGui::SliderInt  ("Segments",   &bridgeSegments, 4,   60);
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SliderFloat("Span",       &bridgeSpan,     4.f, 30.f, "%.1f");
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SliderFloat("Height",     &bridgeHeight,   1.f, 14.f, "%.1f");
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SliderFloat("Rail Width", &bridgeWidth,    0.3f, 5.f, "%.2f");
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SliderFloat("Compliance", &bridgeCompliance, 0.f, 0.02f, "%.5f");
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SetItemTooltip("XPBD stretch compliance: 0 is rigid; higher values make the bridge springier.");
        if (rebuild) resetBridge();
    }

    ImGui::SeparatorText("Bridge");
    ImGui::SliderFloat("Wind",       &windStrength, 0.f, 15.f);
    ImGui::TextDisabled("  0 = calm   15 = gale");
    if (ImGui::Button(ICON_FA_REDO " Reset Bridge", ImVec2(-1,0))) resetBridge();

    ImGui::SeparatorText("Walker");
    ImGui::PushID("Walker");
    ImGui::SliderFloat("Speed", &walkerSpeed, 0.5f, 8.f);
    ImGui::PopID();
    ImGui::TextDisabled("Arrow keys / A,D to move");

    ImGui::SeparatorText("Cannon");
    ImGui::PushID("Cannon");
    ImGui::SliderFloat("Ball Radius", &ballRadius, 0.05f, 1.5f);
    ImGui::SliderFloat("Ball Mass",   &ballMass,   0.1f,  50.f);
    ImGui::SliderFloat("Speed",       &ballSpeed,  2.f,   80.f);
    ImGui::PopID();
    if (ImGui::Button(ICON_FA_CIRCLE " Clear Balls", ImVec2(-1,0))) clearBalls();

    ImGui::SeparatorText("Render");
    ImGui::Checkbox("Wireframe  (W)", &wireframe);

    ImGui::SeparatorText("Help");
    ImGui::TextDisabled("Left-click  →  fire cannon");
    ImGui::TextDisabled("Right-drag  →  orbit   Middle-drag  →  pan");
    ImGui::TextDisabled("← → / A D  →  move walker");
    ImGui::TextDisabled("C           →  clear balls");
    ImGui::TextDisabled("W           →  wireframe");
    ImGui::TextDisabled("R           →  reset");
    ImGui::TextDisabled("Space       →  pause");

    ImGui::End();
}

// ============================================================================
void ofApp::keyPressed(int key) {
    keysHeld.insert(key);
    if (ImGui::GetIO().WantCaptureKeyboard) return;
    switch (key) {
        case 'r': case 'R': resetBridge();           break;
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

void ofApp::windowResized(int w, int h) { dockLayoutBuilt = false; }
