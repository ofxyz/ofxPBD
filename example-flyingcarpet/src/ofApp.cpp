#include "ofApp.h"

#include <algorithm>
#include <cmath>

namespace {
bool held(const std::set<int>& keys, int lower, int upper = -1) {
    return keys.count(lower) != 0 || (upper >= 0 && keys.count(upper) != 0);
}
}

void ofApp::setup() {
    ofSetWindowTitle("ofxPBD — Flying Carpet");
    ofBackground(6, 8, 22);
    ofSetFrameRate(60);
    ofEnableDepthTest();
    ofSetVerticalSync(true);

    pbd::SolverConfig cfg;
    cfg.substeps = 20;
    cfg.damping = 0.998f;
    cfg.enable_cloth_self_collision = true;
    cfg.cloth_self_collision_scale = 0.28f;
    physics.setup(cfg);

    cam.setAutoDistance(false);
    cam.setNearClip(0.1f);
    cam.setFarClip(800.f);
    cam.setPosition(0.f, 11.f, -15.f);
    cam.lookAt(flightPosition);
    cam.disableMouseInput();

    gui.setup();
    rebuildStars();
    resetScene();
}

void ofApp::rebuildStars() {
    stars.clear();
    ofSeedRandom(42);
    stars.reserve(420);
    for (int i = 0; i < 420; ++i) {
        Star s;
        // Uniform-ish directions on a hemisphere above the horizon
        const float yaw = ofRandom(0.f, glm::two_pi<float>());
        const float pitch = ofRandom(0.08f, glm::half_pi<float>() * 0.95f);
        s.dir = {
            std::cos(pitch) * std::sin(yaw),
            std::sin(pitch),
            std::cos(pitch) * std::cos(yaw)
        };
        s.brightness = ofRandom(0.35f, 1.f);
        s.twinkle = ofRandom(0.6f, 2.8f);
        stars.push_back(s);
    }
}

void ofApp::applyClothCompliance() {
    if (!reg.valid(carpetBody)) return;
    const auto& cloth = reg.get<pbd::cloth_body>(carpetBody);
    for (auto ce : cloth.constraints) {
        auto* dc = reg.try_get<pbd::distance_constraint>(ce);
        if (!dc) continue;
        dc->compliance = dc->rest_len > spacing * 1.5f
            ? bendCompliance
            : stretchCompliance;
    }
}

void ofApp::resetScene() {
    reg.clear();
    tasselBodies.clear();
    tasselWelds.clear();
    flightPosition = { 0.f, 7.f, 0.f };
    heading = forwardSpeed = verticalSpeed = bank = pitch = roll = flightTime = 0.f;

    const float halfW = float(cols - 1) * spacing * 0.5f;
    const float halfD = float(rows - 1) * spacing * 0.5f;
    const glm::vec3 origin = flightPosition + glm::vec3(-halfW, 0.f, -halfD);
    carpetBody = pbd_kit::makePhysicsCloth(
        reg, carpetMesh, cols, rows, spacing, origin,
        { 1.f, 0.f, 0.f }, { 0.f, 0.f, 1.f }, clothInvMass,
        pbd::ClothPinMode::NONE);

    auto& cloth = reg.get<pbd::cloth_body>(carpetBody);
    handles = {
        cloth.particles.front(),
        cloth.particles[std::size_t(cols - 1)],
        cloth.particles[std::size_t((rows - 1) * cols)],
        cloth.particles.back()
    };
    for (auto e : handles) {
        auto& p = reg.get<pbd::particle>(e);
        p.inv_mass = 0.f;
        reg.emplace_or_replace<pbd::kinematic_tag>(e);
    }

    applyClothCompliance();

    carpetMesh.clearColors();
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            const bool tile = ((r / 2) + (c / 2)) % 2 == 0;
            carpetMesh.addColor(tile
                ? ofFloatColor(0.78f, 0.12f, 0.18f)
                : ofFloatColor(0.92f, 0.72f, 0.18f));
        }
    }

    // Dense multi-thread fringe on both short ends — each strand is an independent rope.
    for (int edge : { 0, rows - 1 }) {
        for (int i = 0; i < tasselsPerEdge; ++i) {
            const float t = tasselsPerEdge == 1 ? 0.5f
                : float(i) / float(tasselsPerEdge - 1);
            const int c = int(std::round(t * float(cols - 1)));
            const entt::entity edgeParticle = cloth.particles[edge * cols + c];
            const glm::vec3 root = reg.get<pbd::particle>(edgeParticle).position;

            // Slight lateral jitter so threads aren't a flat curtain.
            const float sideJitter = (t - 0.5f) * 0.08f;
            std::vector<glm::vec3> points;
            for (int k = 0; k <= tasselSegments; ++k) {
                const float u = float(k) / float(tasselSegments);
                points.push_back(root + glm::vec3(
                    sideJitter * u,
                    -tasselLength * u,
                    (edge == 0 ? -1.f : 1.f) * 0.10f * u));
            }
            auto rope = pbd::makeRope(reg, points, tasselCompliance, 1.35f, 1.35f);
            auto& rb = reg.get<pbd::rope_body>(rope);
            auto weld = pbd::makeFixedConstraint(reg, edgeParticle, rb.particles.front(), {}, 1e-7f);
            tasselBodies.push_back(rope);
            tasselWelds.push_back(weld);
        }
    }

    windEntity = reg.create();
    auto& wind = reg.emplace<pbd::wind_force>(windEntity);
    wind.direction = { std::cos(windWorldAngle), 0.12f, std::sin(windWorldAngle) };
    wind.strength = windStrength;
    pbd::makeStaticPlane(reg, { 0.f, 1.f, 0.f }, 0.f, 0.55f, 0.1f);
    pbd::makeStaticBox(reg, { -7.f, 1.5f, 8.f }, { 2.5f, 1.5f, 2.5f });
    pbd::makeStaticBox(reg, { 7.f, 2.5f, 13.f }, { 2.f, 2.5f, 3.f });
    pbd::makeStaticBox(reg, { 0.f, 1.f, 22.f }, { 3.5f, 1.f, 2.f });
}

void ofApp::updateFlight(float dt) {
    flightTime += dt;
    const float throttle = (held(keysHeld, 'w', 'W') || keysHeld.count(OF_KEY_UP) ? 1.f : 0.f)
                         - (held(keysHeld, 's', 'S') || keysHeld.count(OF_KEY_DOWN) ? 1.f : 0.f);
    const float steer = (held(keysHeld, 'd', 'D') || keysHeld.count(OF_KEY_RIGHT) ? 1.f : 0.f)
                     - (held(keysHeld, 'a', 'A') || keysHeld.count(OF_KEY_LEFT) ? 1.f : 0.f);
    const float lift = (keysHeld.count(' ') ? 1.f : 0.f)
                     - (keysHeld.count(OF_KEY_SHIFT) ? 1.f : 0.f);

    forwardSpeed += throttle * throttleAccel * dt;
    forwardSpeed *= std::pow(speedDrag, dt);
    forwardSpeed = glm::clamp(forwardSpeed, -maxReverseSpeed, maxForwardSpeed);
    heading += steer * (steerRate + std::abs(forwardSpeed) * 0.035f) * dt;
    verticalSpeed += lift * liftAccel * dt;
    verticalSpeed *= std::pow(0.42f, dt);
    verticalSpeed = glm::clamp(verticalSpeed, -maxLiftSpeed, maxLiftSpeed);

    const glm::vec3 forward(std::sin(heading), 0.f, std::cos(heading));
    const glm::vec3 right(std::cos(heading), 0.f, -std::sin(heading));

    const float gust = 1.f + windGust * 0.5f * (std::sin(flightTime * 1.7f)
        + 0.55f * std::sin(flightTime * 3.3f + 1.2f));
    const float windNow = windStrength * gust;
    glm::vec3 windDir(std::cos(windWorldAngle), 0.15f, std::sin(windWorldAngle));
    windDir = glm::normalize(windDir);
    const float cross = glm::dot(windDir, right);
    const float headOn = glm::dot(windDir, forward);

    const float steerBankTarget = -steer * bankFromSteer;
    const float windBankTarget = -cross * windRollAmount * glm::clamp(windNow * 0.35f, 0.f, 2.f);
    bank = glm::mix(bank, steerBankTarget + windBankTarget, 1.f - std::exp(-4.5f * dt));
    roll = bank + 0.14f * windRollAmount * windNow * std::sin(flightTime * 2.1f) * cross;
    pitch = glm::mix(pitch, throttle * pitchFromThrottle - headOn * 0.08f * windNow,
        1.f - std::exp(-4.f * dt));

    flightPosition += forward * forwardSpeed * dt;
    flightPosition += right * (cross * windDrift * windNow * 0.35f * dt);
    flightPosition.y = std::max(2.2f, flightPosition.y + verticalSpeed * dt);

    const float halfW = float(cols - 1) * spacing * 0.5f;
    const float halfD = float(rows - 1) * spacing * 0.5f;
    const std::array<glm::vec2, 4> local = {
        glm::vec2(-halfW, -halfD), glm::vec2(halfW, -halfD),
        glm::vec2(-halfW, halfD),  glm::vec2(halfW, halfD)
    };
    for (std::size_t i = 0; i < handles.size(); ++i) {
        auto& p = reg.get<pbd::particle>(handles[i]);
        const float x = local[i].x;
        const float z = local[i].y;
        const float ripple = rippleAmount * std::sin(flightTime * rippleSpeed + z * 0.8f + x * 0.35f);
        const float twist = 0.10f * windNow * cross * z;
        const glm::vec3 target = flightPosition + right * x + forward * z
            + glm::vec3(0.f, roll * x + pitch * z + twist + ripple, 0.f);
        p.prev_position = p.position;
        p.position = target;
        p.velocity = dt > 1e-6f ? (p.position - p.prev_position) / dt : glm::vec3(0.f);
    }

    if (auto* wind = reg.try_get<pbd::wind_force>(windEntity)) {
        wind->direction = windDir;
        wind->strength = windNow;
    }
}

void ofApp::updateCamera(float dt) {
    if (!chaseCamera) return;
    const glm::vec3 forward(std::sin(heading), 0.f, std::cos(heading));
    const glm::vec3 desired = flightPosition - forward * 11.f + glm::vec3(0.f, 6.5f, 0.f);
    const glm::vec3 smoothed = glm::mix(cam.getGlobalPosition(), desired,
        1.f - std::exp(-4.f * dt));
    cam.setPosition(smoothed);
    cam.lookAt(flightPosition + forward * 4.f);
}

void ofApp::syncMesh() {
    if (reg.valid(carpetBody))
        pbd_kit::syncClothMesh(reg, carpetBody, carpetMesh);
}

void ofApp::update() {
    const float dt = std::min(float(ofGetLastFrameTime()), 1.f / 20.f);
    if (!paused) {
        updateFlight(dt);
        physics.update(reg, dt);
    }
    syncMesh();
    updateCamera(dt);
}

void ofApp::drawNightSky() {
    ofPushStyle();
    ofFill();
    ofDisableLighting();
    // Depth-write off so stars never fight the scene; still depth-tested behind rooftops.
    glDepthMask(GL_FALSE);

    const glm::vec3 eye = cam.getGlobalPosition();
    const float t = flightTime;
    ofSetSphereResolution(4);
    for (const auto& s : stars) {
        const float tw = 0.55f + 0.45f * std::sin(t * s.twinkle + s.brightness * 12.f);
        const float a = s.brightness * tw;
        ofSetColor(int(220 * a), int(225 * a), int(255 * a));
        ofDrawSphere(eye + s.dir * 220.f, 0.45f + 0.65f * s.brightness);
    }

    const glm::vec3 moonDir = glm::normalize(glm::vec3(-0.35f, 0.72f, 0.45f));
    ofSetColor(255, 245, 210);
    ofDrawSphere(eye + moonDir * 200.f, 5.5f);
    ofSetColor(255, 245, 210, 50);
    ofDrawSphere(eye + moonDir * 200.f, 10.f);

    glDepthMask(GL_TRUE);
    ofPopStyle();
}

void ofApp::drawWorld() {
    ofPushStyle();
    // Rooftops — warm lantern colours against the night
    ofSetColor(38, 28, 48);
    ofDrawGridPlane(5.f, 12, false);
    ofSetColor(92, 48, 58);
    ofDrawBox({ -7.f, 1.5f, 8.f }, 5.f, 3.f, 5.f);
    ofSetColor(70, 55, 78);
    ofDrawBox({ 7.f, 2.5f, 13.f }, 4.f, 5.f, 6.f);
    ofSetColor(86, 50, 44);
    ofDrawBox({ 0.f, 1.f, 22.f }, 7.f, 2.f, 4.f);

    ofSetColor(160, 210, 255, 170);
    ofSetLineWidth(2.f);
    const glm::vec3 tip = flightPosition + glm::vec3(0.f, 1.2f, 0.f);
    const glm::vec3 wdir(std::cos(windWorldAngle), 0.f, std::sin(windWorldAngle));
    ofDrawArrow(tip, tip + wdir * (1.5f + 0.4f * windStrength), 0.12f);
    ofPopStyle();
}

void ofApp::drawCarpet() {
    if (wireframe) {
        ofxPBD::drawDebug(reg);
        return;
    }
    ofPushStyle();
    ofSetColor(255);
    glDisable(GL_CULL_FACE);
    carpetMesh.draw();
    glEnable(GL_CULL_FACE);
    ofPopStyle();
}

void ofApp::drawTassels() {
    if (wireframe) return;
    ofPushStyle();
    ofSetLineWidth(2.2f);
    for (std::size_t i = 0; i < tasselBodies.size(); ++i) {
        if (!reg.valid(tasselBodies[i])) continue;
        const auto& rope = reg.get<pbd::rope_body>(tasselBodies[i]);
        ofSetColor(i % 3 == 0 ? ofColor(255, 205, 70)
                 : i % 3 == 1 ? ofColor(210, 40, 55)
                               : ofColor(240, 170, 40));
        for (std::size_t k = 1; k < rope.particles.size(); ++k) {
            const auto& a = reg.get<pbd::particle>(rope.particles[k - 1]);
            const auto& b = reg.get<pbd::particle>(rope.particles[k]);
            ofDrawLine(a.position, b.position);
        }
    }
    ofPopStyle();
}

void ofApp::drawUI() {
    gui.begin();
    ImGui::SetNextWindowPos(ImVec2(18, 18), ImGuiCond_Once);
    ImGui::SetNextWindowSize(ImVec2(360, 0), ImGuiCond_Once);
    if (ImGui::Begin("Flying Carpet")) {
        ImGui::Text("FPS %d  |  Particles %d", int(ofGetFrameRate()),
            int(reg.view<pbd::particle>().size()));
        ImGui::Text("Speed %.1f  Roll %.2f  Wind %.1f",
            forwardSpeed, roll, windStrength);
        ImGui::Separator();

        int substeps = physics.getSubsteps();
        if (ImGui::SliderInt("Substeps", &substeps, 4, 36))
            physics.setSubsteps(substeps);

        if (ImGui::CollapsingHeader("Flight response", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::SliderFloat("Throttle accel", &throttleAccel, 2.f, 20.f);
            ImGui::SliderFloat("Max forward", &maxForwardSpeed, 2.f, 25.f);
            ImGui::SliderFloat("Max reverse", &maxReverseSpeed, 0.f, 10.f);
            ImGui::SliderFloat("Speed drag", &speedDrag, 0.2f, 0.95f);
            ImGui::SliderFloat("Steer rate", &steerRate, 0.1f, 2.f);
            ImGui::SliderFloat("Lift accel", &liftAccel, 1.f, 16.f);
            ImGui::SliderFloat("Bank from steer", &bankFromSteer, 0.f, 1.f);
            ImGui::SliderFloat("Pitch from throttle", &pitchFromThrottle, 0.f, 0.5f);
        }

        if (ImGui::CollapsingHeader("Wind & roll", ImGuiTreeNodeFlags_DefaultOpen)) {
            ImGui::SliderFloat("Wind strength", &windStrength, 0.f, 8.f);
            ImGui::SliderFloat("Wind angle", &windWorldAngle, -3.14f, 3.14f);
            ImGui::SliderFloat("Gust amount", &windGust, 0.f, 3.f);
            ImGui::SliderFloat("Wind roll", &windRollAmount, 0.f, 1.5f);
            ImGui::SliderFloat("Wind drift", &windDrift, 0.f, 6.f);
            ImGui::SliderFloat("Ripple amount", &rippleAmount, 0.f, 0.8f);
            ImGui::SliderFloat("Ripple speed", &rippleSpeed, 0.5f, 6.f);
            ImGui::TextDisabled("Crosswind banks + drifts; cloth billows with gusts.");
        }

        if (ImGui::CollapsingHeader("Cloth feel", ImGuiTreeNodeFlags_DefaultOpen)) {
            bool clothChanged = false;
            clothChanged |= ImGui::SliderFloat("Stretch (soft)", &stretchCompliance, 0.f, 5e-3f, "%.6f");
            clothChanged |= ImGui::SliderFloat("Bend (drape)", &bendCompliance, 0.f, 8e-2f, "%.5f");
            if (clothChanged) applyClothCompliance();
            ImGui::TextDisabled("Higher = softer / more Aladdin billow. Reset for mass / fringe.");
            ImGui::SliderFloat("Cloth inv mass", &clothInvMass, 0.2f, 2.f);
            ImGui::SliderInt("Tassels / edge", &tasselsPerEdge, 6, 28);
            ImGui::SliderInt("Tassel segments", &tasselSegments, 4, 14);
            ImGui::SliderFloat("Tassel length", &tasselLength, 0.4f, 2.f);
            ImGui::SliderFloat("Tassel soft", &tasselCompliance, 1e-5f, 2e-3f, "%.5f");
        }

        ImGui::Checkbox("Chase camera", &chaseCamera);
        ImGui::Checkbox("Wireframe", &wireframe);
        if (ImGui::Button(paused ? "Resume" : "Pause", ImVec2(-1, 0)))
            paused = !paused;
        if (ImGui::Button("Reset carpet", ImVec2(-1, 0)))
            resetScene();

        ImGui::SeparatorText("Controls");
        ImGui::TextDisabled("W/S or Up/Down: speed");
        ImGui::TextDisabled("A/D or Left/Right: steer");
        ImGui::TextDisabled("Space / Shift: rise / descend");
        ImGui::TextDisabled("R: reset   P: pause   V: wireframe");
    }
    ImGui::End();
    gui.end();
    gui.draw();
}

void ofApp::draw() {
    ofBackground(6, 8, 22);
    cam.begin();
    drawNightSky();
    drawWorld();
    drawCarpet();
    drawTassels();
    cam.end();
    ofDisableDepthTest();
    drawUI();
    ofEnableDepthTest();
}

void ofApp::keyPressed(int key) {
    if (ImGui::GetIO().WantCaptureKeyboard) return;
    keysHeld.insert(key);
    if (key == 'r' || key == 'R') resetScene();
    if (key == 'p' || key == 'P') paused = !paused;
    if (key == 'v' || key == 'V') wireframe = !wireframe;
}

void ofApp::keyReleased(int key) {
    keysHeld.erase(key);
}
