#include "ofApp.h"

#include <glm/gtc/constants.hpp>
#include <algorithm>
#include <cmath>
#include <cstdio>

// ── ImGui helpers ────────────────────────────────────────────────────────────

namespace {

constexpr float kSliderValueCol = 58.f;

constexpr uint16_t kWorldCollisionMask =
    pbd::collision::kProjectile | pbd::collision::kDeformable |
    pbd::collision::kWorld | pbd::collision::kDefault;
constexpr uint16_t kBallCollisionMask = kWorldCollisionMask;
constexpr uint16_t kNetCollisionMask =
    pbd::collision::kProjectile | pbd::collision::kWorld | pbd::collision::kDefault;

static void tagCollisionFilter(entt::registry& reg, entt::entity e,
                               uint16_t layer, uint16_t mask)
{
    if (reg.valid(e))
        reg.emplace_or_replace<pbd::collision_filter>(e, pbd::collision_filter{ layer, mask });
}

static void tagNetParticles(entt::registry& reg, entt::entity ropeBodyEnt)
{
    if (!reg.valid(ropeBodyEnt) || !reg.all_of<pbd::rope_body>(ropeBodyEnt)) return;
    for (auto pe : reg.get<pbd::rope_body>(ropeBodyEnt).particles)
        tagCollisionFilter(reg, pe, pbd::collision::kDeformable, kNetCollisionMask);
}

// Compact scientific text that fits a narrow column (e.g. "1e-8" not "1.00e+01").
static void textCompactExp(float v)
{
    if (v <= 0.f) {
        ImGui::TextUnformatted("0");
        return;
    }
    const int exp = int(std::round(std::log10(v)));
    if (exp >= -2 && exp <= 2) {
        ImGui::Text("%.3g", v);
        return;
    }
    ImGui::Text("1e%d", exp);
}

// Label on its own row; slider + compact value column (avoids truncated labels).
static bool logComplianceSlider(const char* label, float* v, float vmin, float vmax,
                                 const char* tooltip = nullptr)
{
    ImGui::PushID(label);
    ImGui::TextUnformatted(label);
    if (tooltip) ImGui::SetItemTooltip("%s", tooltip);

    const float avail = ImGui::GetContentRegionAvail().x;
    ImGui::SetNextItemWidth(std::max(48.f, avail - kSliderValueCol));
    ImGui::SliderFloat("##slider", v, vmin, vmax, "", ImGuiSliderFlags_Logarithmic);
    const bool deactivated = ImGui::IsItemDeactivatedAfterEdit();
    ImGui::SameLine(0.f, 6.f);
    textCompactExp(*v);
    ImGui::PopID();
    return deactivated;
}

static bool labeledFloatSlider(const char* label, float* v, float vmin, float vmax,
                                const char* valueFmt, const char* tooltip = nullptr)
{
    ImGui::PushID(label);
    ImGui::TextUnformatted(label);
    if (tooltip) ImGui::SetItemTooltip("%s", tooltip);

    const float avail = ImGui::GetContentRegionAvail().x;
    ImGui::SetNextItemWidth(std::max(48.f, avail - kSliderValueCol));
    ImGui::SliderFloat("##slider", v, vmin, vmax, "");
    const bool deactivated = ImGui::IsItemDeactivatedAfterEdit();
    ImGui::SameLine(0.f, 6.f);
    char buf[32];
    std::snprintf(buf, sizeof buf, valueFmt, *v);
    ImGui::TextUnformatted(buf);
    ImGui::PopID();
    return deactivated;
}

} // namespace

// ── Helpers ──────────────────────────────────────────────────────────────────

// Draw a smooth torus (ring) lying flat in the XZ plane at `center`.
// majorR = distance from ring centre to tube centre-line (the rim radius).
// minorR = tube cross-section radius.
static void drawTorus(const glm::vec3& center, float majorR, float minorR,
                       int majorSegs = 48, int minorSegs = 12)
{
    ofMesh mesh;
    mesh.setMode(OF_PRIMITIVE_TRIANGLES);
    const float twoPi = glm::two_pi<float>();

    for (int i = 0; i <= majorSegs; ++i) {
        float theta = float(i) / float(majorSegs) * twoPi;
        float cosT  = std::cos(theta), sinT = std::sin(theta);
        for (int j = 0; j <= minorSegs; ++j) {
            float phi  = float(j) / float(minorSegs) * twoPi;
            float cosP = std::cos(phi),  sinP = std::sin(phi);
            // Ring lies in XZ plane — Y is the "up" axis of the tube
            mesh.addVertex({
                center.x + (majorR + minorR * cosP) * cosT,
                center.y + minorR * sinP,
                center.z + (majorR + minorR * cosP) * sinT
            });
            mesh.addNormal({ cosP * cosT, sinP, cosP * sinT });
        }
    }
    for (int i = 0; i < majorSegs; ++i) {
        for (int j = 0; j < minorSegs; ++j) {
            int a = i * (minorSegs + 1) + j,  b = a + 1;
            int c = (i + 1) * (minorSegs + 1) + j, d = c + 1;
            mesh.addIndex(a); mesh.addIndex(b); mesh.addIndex(c);
            mesh.addIndex(b); mesh.addIndex(d); mesh.addIndex(c);
        }
    }
    mesh.draw();
}

// Draw a 3D cylinder segment between world-space points a and b.
static void drawSegment(const glm::vec3& a, const glm::vec3& b, float radius) {
    glm::vec3 diff = b - a;
    float len = glm::length(diff);
    if (len < 1e-5f) return;
    glm::vec3 axis  = diff / len;
    glm::vec3 ref   = (std::abs(axis.y) < 0.9f) ? glm::vec3(0,1,0) : glm::vec3(1,0,0);
    glm::vec3 perp  = glm::normalize(glm::cross(axis, ref));
    glm::vec3 binorm= glm::cross(axis, perp);
    glm::mat4 m(1.f);
    m[0] = glm::vec4(perp,           0.f);
    m[1] = glm::vec4(axis,           0.f);
    m[2] = glm::vec4(binorm,         0.f);
    m[3] = glm::vec4((a + b) * 0.5f, 1.f);
    ofPushMatrix();
    ofMultMatrix(m);
    ofDrawCylinder(0, 0, 0, radius, len);
    ofPopMatrix();
}

// ============================================================================
void ofApp::setup() {
    ofSetWindowTitle("ofxPBD — Hoop Dreams");
    ofBackground(12, 14, 22);
    ofSetFrameRate(0);
    ofEnableDepthTest();
    ofSetSphereResolution(32);
    ofSetCircleResolution(64);

    // Camera — shooter's eye view from free-throw range
    cam.setAutoDistance(false);
    cam.setDistance(16.f);
    cam.setTarget(glm::vec3(0.f, 5.5f, -0.5f));
    cam.setNearClip(0.1f);
    cam.setFarClip(300.f);
    ofxPBDExample::setupViewCamReserveLeftClick(cam);

    // Key light — front-upper-right, warm
    keyLight.setPosition(10.f, 20.f, 14.f);
    keyLight.setDiffuseColor(ofColor(255, 248, 220));
    keyLight.setSpecularColor(ofColor(255, 255, 255));
    keyLight.setAmbientColor(ofColor(40, 38, 50));

    // Fill light — cool, from behind
    fillLight.setPosition(-8.f, 14.f, -10.f);
    fillLight.setDiffuseColor(ofColor(70, 100, 200));
    fillLight.setSpecularColor(ofColor(0,0,0));
    fillLight.setAmbientColor(ofColor(20, 18, 30));

    // Ball — standard orange
    matBall.setDiffuseColor(ofColor(220, 100, 30));
    matBall.setAmbientColor(ofColor(90, 40, 10));
    matBall.setSpecularColor(ofColor(255, 180, 120));
    matBall.setShininess(40.f);

    // Rim — bright steel orange
    matRim.setDiffuseColor(ofColor(240, 80, 20));
    matRim.setAmbientColor(ofColor(100, 32, 8));
    matRim.setSpecularColor(ofColor(255, 200, 150));
    matRim.setShininess(60.f);

    // Backboard — white fibreglass
    matBoard.setDiffuseColor(ofColor(230, 230, 225));
    matBoard.setAmbientColor(ofColor(100, 100, 95));
    matBoard.setSpecularColor(ofColor(200, 200, 200));
    matBoard.setShininess(12.f);

    // Orange target square on the backboard
    matBoardTarget.setDiffuseColor(ofColor(240, 90, 20));
    matBoardTarget.setAmbientColor(ofColor(100, 36, 8));
    matBoardTarget.setSpecularColor(ofColor(255, 180, 120));
    matBoardTarget.setShininess(10.f);

    // Pole — brighter steel so it reads against the court (was nearly invisible)
    matPole.setDiffuseColor(ofColor(130, 135, 150));
    matPole.setAmbientColor(ofColor(55, 58, 70));
    matPole.setSpecularColor(ofColor(220, 225, 240));
    matPole.setShininess(90.f);

    // Rim mount plate + extension arm (same steel family as rim)
    matMount.setDiffuseColor(ofColor(200, 70, 18));
    matMount.setAmbientColor(ofColor(85, 28, 6));
    matMount.setSpecularColor(ofColor(255, 190, 140));
    matMount.setShininess(55.f);

    // Court — hardwood
    matCourt.setDiffuseColor(ofColor(160, 110, 55));
    matCourt.setAmbientColor(ofColor(70, 48, 22));
    matCourt.setSpecularColor(ofColor(200, 180, 130));
    matCourt.setShininess(20.f);

    // Net — cream rope
    matNet.setDiffuseColor(ofColor(215, 210, 195));
    matNet.setAmbientColor(ofColor(100, 96, 85));
    matNet.setSpecularColor(ofColor(230, 225, 210));
    matNet.setShininess(6.f);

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
    cfg.substeps         = 24;
    cfg.enable_ccd       = true;
    cfg.ccd_point_radius = 0.04f;
    cfg.gravity          = { 0.f, gravityY, 0.f };
    physics.setup(cfg);

    // Init Bullet after the court exists, but keep hybrid OFF by default so a
    // Bullet/world failure cannot take down the whole example on load.
    setupBullet();
    applyPreset(0);
}

// ============================================================================
void ofApp::setupBullet() {
    if (bulletReady) return;
    try {
        bulletWorld.setup();
        bulletWorld.setGravity({ 0.f, gravityY, 0.f });
        bullet_ecs::setupFloorPlane(bulletFloor, bulletWorld, 0.4f, 0.4f);
        bulletReady = true;
    } catch (const std::exception& e) {
        ofLogError("example-basketball") << "Bullet init failed: " << e.what()
            << " — continuing with PBD-only balls.";
        bulletReady = false;
        useBulletBall = false;
    } catch (...) {
        ofLogError("example-basketball") << "Bullet init failed — continuing with PBD-only balls.";
        bulletReady = false;
        useBulletBall = false;
    }
}

void ofApp::syncFloorCollisionForHybrid() {
    if (!reg.valid(groundPlane)) return;
    if (useBulletBall) {
        // Floor bounce is handled in Bullet; PBD mirror still hits rim (world) + net.
        tagCollisionFilter(reg, groundPlane, pbd::collision::kWorld,
            pbd::collision::kWorld | pbd::collision::kDeformable | pbd::collision::kDefault);
    } else {
        tagCollisionFilter(reg, groundPlane, pbd::collision::kWorld, kWorldCollisionMask);
    }
}

void ofApp::syncBulletMirrors() {
    if (!useBulletBall) return;
    bullet_ecs::sync_transforms(reg);
    for (auto& bs : balls) {
        if (reg.valid(bs.entity) && reg.valid(bs.bulletEntity))
            hybrid_ball::syncMirrorFromBullet(reg, bs.entity, bs.bulletEntity);
    }
}

// ============================================================================
void ofApp::applySolverForPreset(int idx) {
    if (idx == 0) {
        physics.setSubsteps(32);
        physics.setDamping(0.9998f);
        physics.config().enable_ccd = true;
    } else {
        physics.setSubsteps(24);
        physics.setDamping(0.9995f);
    }
}

void ofApp::setFreeThrowCamera() {
    cam.setDistance(16.f);
    cam.setTarget(glm::vec3(0.f, 5.5f, -0.5f));
}

void ofApp::syncFixedHoopState() {
    if (!reg.valid(hoopBody) || !reg.all_of<pbd::hoop_body>(hoopBody)) return;

    const auto& hb = reg.get<pbd::hoop_body>(hoopBody);
    auto apply = [&](entt::entity pe, float freeInvMass) {
        if (!reg.valid(pe)) return;
        auto& p = reg.get<pbd::particle>(pe);
        if (fixedHoop) {
            p.inv_mass = 0.f;
            reg.emplace_or_replace<pbd::kinematic_tag>(pe);
        } else {
            p.inv_mass = freeInvMass;
            if (reg.all_of<pbd::kinematic_tag>(pe))
                reg.remove<pbd::kinematic_tag>(pe);
        }
    };
    apply(hb.mount_particle, hoopMountInvMass);
    apply(hb.rim_particle,   hoopRimInvMass);
}

void ofApp::pinFixedHoop() {
    if (!fixedHoop || !reg.valid(hoopBody) || !reg.all_of<pbd::hoop_body>(hoopBody)) return;

    const auto& hb = reg.get<pbd::hoop_body>(hoopBody);
    auto pin = [&](entt::entity pe, const glm::vec3& target) {
        if (!reg.valid(pe)) return;
        auto& p = reg.get<pbd::particle>(pe);
        p.position      = target;
        p.prev_position = target;
        p.velocity      = { 0.f, 0.f, 0.f };
    };
    pin(hb.mount_particle, hoopMountDesign);
    pin(hb.rim_particle,   hoopRimDesign);

    rimCenter    = hoopRimDesign;
    backboardPos = hoopMountDesign + hoopBoardCenterOffset;
    computeHoopAssembly();
}

// ============================================================================
// computeHoopAssembly — one coherent chain of attachment points:
//   pole (ground) → boardRearMount → backboard → rimMountPlate → extension arm → rimBackAttach → ring
// backboardPos and rimCenter are authoritative (from buildCourt or physics refresh).
// ============================================================================
void ofApp::computeHoopAssembly() {
    const float boardFrontZ = backboardPos.z + backboardHalf.z;
    const float boardRearZ  = backboardPos.z - backboardHalf.z;

    // Pole: vertical line behind the board (clears physics box + colliders).
    poleBase = { polePos.x, 0.f, polePos.z };
    boardRearMount = {
        backboardPos.x,
        backboardPos.y,
        boardRearZ
    };
    poleTop = { polePos.x, boardRearMount.y, polePos.z };

    // Mounting plate on front face at rim height — where the gooseneck bolts on.
    rimMountPlate = {
        backboardPos.x,
        rimCenter.y,
        boardFrontZ + rimMountPlateHalf.z
    };

    // Back of the ring (closest point on the torus toward the backboard).
    rimBackAttach = {
        rimCenter.x,
        rimCenter.y,
        rimCenter.z - rimRadius
    };
}

// ============================================================================
// refreshHoopAnchorsFromPhysics — draw/scoring anchors from simulated hoop.
// ============================================================================
void ofApp::refreshHoopAnchorsFromPhysics() {
    if (!reg.valid(hoopBody) || !reg.all_of<pbd::hoop_body>(hoopBody)) return;

    const auto& hb = reg.get<pbd::hoop_body>(hoopBody);
    if (reg.valid(hb.mount_particle)) {
        const auto& mp = reg.get<pbd::particle>(hb.mount_particle);
        backboardPos = mp.position + hoopBoardCenterOffset;
    }
    if (reg.valid(hb.rim_particle))
        rimCenter = reg.get<pbd::particle>(hb.rim_particle).position;

    computeHoopAssembly();
}

// ============================================================================
// buildCourt — construct the full scene from scratch.
//
//   Ground plane
//   Pole               (rigid rod + base hinge)
//   Hoop               (welded to pole tip; torus rim + following backboard)
//   Net                (radial ropes + fixed welds to rim particle)
//   Wind entity
// ============================================================================
void ofApp::buildCourt() {
    // Design-time anchors before physics entities exist.
    backboardPos.y = rimCenter.y + 0.6f;
    computeHoopAssembly();

    groundPlane = pbd::makeStaticPlane(reg, { 0.f, 1.f, 0.f }, 0.f, 0.5f, 0.4f);
    syncFloorCollisionForHybrid();

    // Physics halfZ = 0.05 (visual = 0.04): extra thickness is toward the rear
    // so net point-masses (sph_r = 0) can't tunnel through, while the front
    // face stays aligned with the drawn backboard (see board_center_offset shift).
    glm::vec3 physBoard = { backboardHalf.x, backboardHalf.y, 0.05f };
    const float physBoardFrontAlign = backboardHalf.z - physBoard.z; // −0.01

    // ── Rigid pole — stiff rod + compliant hinge at base (sway / spring-back) ─
    {
        pbd::RigidRodConfig rodCfg;
        rodCfg.shaft_compliance  = poleCompliance;
        rodCfg.hinge_compliance  = poleHingeCompliance;
        rodCfg.inv_mass          = 0.02f;   // light tip — hoop mass is on mount/rim welds
        rodCfg.max_swing_angle   = poleMaxSwing;

        poleBody = pbd::makeRigidRod(reg, poleBase, poleTop, rodCfg);
        auto& rigid = reg.get<pbd::rigid_body>(poleBody);
        poleParticles = rigid.particles;

        if (poleParticles.size() >= 2) {
            poleCapsule = pbd::makeCapsuleCollider(reg,
                poleParticles.front(), poleParticles.back(),
                poleHalf.x, 0.5f, 0.15f);
            tagCollisionFilter(reg, poleCapsule, pbd::collision::kWorld, kWorldCollisionMask);
        }

        // Update hinge rest pose if sliders changed since factory defaults.
        for (auto ce : rigid.constraints) {
            if (auto* hc = reg.try_get<pbd::hinge_constraint>(ce)) {
                glm::vec3 d = poleTop - poleBase;
                float len = glm::length(d);
                if (len > 1e-9f) {
                    hc->rest_direction  = d / len;
                    hc->rest_distance   = len;
                    hc->compliance      = poleHingeCompliance;
                    hc->max_swing_angle = poleMaxSwing;
                }
            }
        }
    }

    hoopBoardCenterOffset = backboardPos - boardRearMount;

    const bool nbaPreset = (activePresetIndex == 0);
    if (nbaPreset) {
        poleHingeCompliance = 1e-9f;
    }

    // ── Hoop frame — welded to pole tip (constraints, not kinematic teleport) ─
    if (reg.valid(poleBody) && reg.all_of<pbd::rigid_body>(poleBody)) {
        auto tip = reg.get<pbd::rigid_body>(poleBody).tip_particle;
        pbd::HoopFrameConfig hcfg;
        // Shift collider toward the rear so its front face matches the visual board.
        hcfg.board_center_offset = hoopBoardCenterOffset + glm::vec3(0.f, 0.f, physBoardFrontAlign);
        hcfg.board_half_extents   = physBoard;
        hcfg.board_friction       = 0.6f;
        hcfg.board_restitution    = 0.3f;
        hcfg.rim_major_radius     = rimRadius;
        hcfg.rim_minor_radius     = rimNodeRadius;
        hcfg.rim_friction         = nbaPreset ? 0.25f : 0.15f;
        hcfg.rim_restitution      = nbaPreset ? 0.65f : 0.7f;
        hcfg.weld_compliance      = 0.f;
        hcfg.mount_inv_mass       = hoopMountInvMass;
        hcfg.rim_inv_mass         = hoopRimInvMass;
        hoopBody = pbd::makeHoopFrame(reg, tip, boardRearMount, rimCenter, hcfg);
        if (reg.valid(hoopBody) && reg.all_of<pbd::hoop_body>(hoopBody)) {
            const auto& hb = reg.get<pbd::hoop_body>(hoopBody);
            tagCollisionFilter(reg, hb.backboard, pbd::collision::kWorld, kWorldCollisionMask);
            tagCollisionFilter(reg, hb.rim_torus,   pbd::collision::kWorld, kWorldCollisionMask);
        }
    }

    hoopMountDesign = boardRearMount;
    hoopRimDesign   = rimCenter;
    syncFixedHoopState();

    windEntity = reg.create();
    auto& wf   = reg.emplace<pbd::wind_force>(windEntity);
    wf.direction = { 1.f, 0.f, 0.f };
    wf.strength  = windStrength;

    entt::entity rimParticle = entt::null;
    if (reg.valid(hoopBody) && reg.all_of<pbd::hoop_body>(hoopBody))
        rimParticle = reg.get<pbd::hoop_body>(hoopBody).rim_particle;

    // ── Net ─────────────────────────────────────────────────────────────────
    // Radial ropes weld to the underside inner lip of the steel ring and hang down.
    // (Previously attached inside the rim plane, which blocked shots and trapped balls.)
    netWeldConstraints.clear();
    netRopes.clear();
    netCrossLinks.clear();
    netGrid.clear();

    const float attachY   = rimCenter.y - rimNodeRadius;          // bottom of steel tube
    const float attachRad = rimRadius - rimNodeRadius * 0.35f;    // inner lip hooks
    float bottomRad = std::min(netRadius, attachRad);             // exit hole at net bottom

    for (int i = 0; i < rimNodeCount; ++i) {
        float angle = float(i) / float(rimNodeCount) * glm::two_pi<float>();
        std::vector<glm::vec3> pts;
        for (int s = 0; s <= netSegments; ++s) {
            float t = float(s) / float(netSegments);
            float r = attachRad + (bottomRad - attachRad) * t;
            float y = attachY - t * netHeight;
            pts.push_back({
                rimCenter.x + std::cos(angle) * r,
                y,
                rimCenter.z + std::sin(angle) * r
            });
        }
        auto rb = pbd::makeRope(reg, pts, netCompliance, 1.f, 0.f);
        netRopes.push_back(rb);
        tagNetParticles(reg, rb);

        const auto& ropeBody = reg.get<pbd::rope_body>(rb);
        netGrid.emplace_back(ropeBody.particles.begin(), ropeBody.particles.end());

        if (reg.valid(rimParticle) && !ropeBody.particles.empty()) {
            auto top = ropeBody.particles.front();
            const auto& rp = reg.get<pbd::particle>(rimParticle);
            const auto& tp = reg.get<pbd::particle>(top);
            netWeldConstraints.push_back(
                pbd::makeFixedConstraint(reg, rimParticle, top,
                    tp.position - rp.position, 0.f));
        }
    }

    refreshHoopAnchorsFromPhysics();

    // Horizontal cross-links at each segment level (level 0 is the pinned top)
    for (int s = 1; s <= netSegments; ++s) {
        for (int i = 0; i < rimNodeCount; ++i) {
            int j = (i + 1) % rimNodeCount;
            auto a = netGrid[i][s];
            auto b = netGrid[j][s];
            const auto& pa = reg.get<pbd::particle>(a);
            const auto& pb = reg.get<pbd::particle>(b);
            auto ce  = reg.create();
            auto& dc = reg.emplace<pbd::distance_constraint>(ce);
            dc.a         = a;
            dc.b         = b;
            dc.rest_len  = glm::distance(pa.position, pb.position);
            dc.compliance = netCompliance;
            netCrossLinks.push_back(ce);
        }
    }
}

// ============================================================================
void ofApp::resetCourt() {
    clearBalls();

    for (auto e : netWeldConstraints) if (reg.valid(e)) reg.destroy(e);
    netWeldConstraints.clear();

    for (auto e : netCrossLinks) if (reg.valid(e)) reg.destroy(e);
    netCrossLinks.clear();

    for (auto e : netRopes) { if (reg.valid(e)) pbd::destroyBody(reg, e); }
    netRopes.clear();
    netGrid.clear();

    if (reg.valid(hoopBody))    pbd::destroyBody(reg, hoopBody);
    if (reg.valid(poleBody))    pbd::destroyBody(reg, poleBody);
    if (reg.valid(poleCapsule)) reg.destroy(poleCapsule);
    if (reg.valid(groundPlane)) reg.destroy(groundPlane);
    if (reg.valid(windEntity))  reg.destroy(windEntity);
    poleParticles.clear();
    poleRingAmp = poleRingPhase = poleHitCooldown = 0.f;
    hoopBody = poleBody = groundPlane = windEntity = poleCapsule = entt::null;

    buildCourt();
}

// ============================================================================
void ofApp::applyPreset(int idx) {
    idx = std::clamp(idx, 0, kPresetCount - 1);
    activePresetIndex = idx;
    const PhysicsPreset& p = kPresets[idx];
    gravityY      = p.gravityY;
    ballMass      = p.ballMass;
    ballRadius    = p.ballRadius;
    ballRestitution = p.ballRestitution;
    ballFriction  = p.ballFriction;
    netCompliance = p.netCompliance;
    chaosMode     = p.chaos;
    rainbowBalls  = p.rainbow;
    fixedHoop = (idx == 0);
    // Keep hybrid off across presets — enable "Bullet ball" in the panel when wanted.
    useBulletBall = false;
    physics.setGravity({ 0.f, gravityY, 0.f });
    if (bulletReady)
        bulletWorld.setGravity({ 0.f, gravityY, 0.f });
    applySolverForPreset(idx);
    resetCourt();
    syncFloorCollisionForHybrid();
}

// ============================================================================
void ofApp::fireBall(int screenX, int screenY, float speed) {
    if (singleBallMode) clearBalls();

    glm::vec3 camPos   = cam.getGlobalPosition();
    glm::vec3 worldFar = cam.screenToWorld(glm::vec3(float(screenX), float(screenY), 1.f));
    glm::vec3 dir      = glm::normalize(worldFar - camPos);
    if (!std::isfinite(dir.x)) return;

    glm::vec3 spawnPos = camPos + dir * 1.5f;
    float shotSpeed    = std::clamp(speed, 4.f, 30.f);
    glm::vec3 launchVel = dir * shotSpeed;

    entt::entity e = entt::null;
    entt::entity bulletEnt = entt::null;

    if (useBulletBall && bulletReady) {
        bullet_ecs::dynamic_sphere_params bparams;
        bparams.restitution     = ballRestitution;
        bparams.friction        = ballFriction;
        bparams.linear_damping  = 0.02f;
        bparams.angular_damping = 0.12f;

        glm::vec3 spinAxis = glm::cross(dir, glm::vec3(0.f, 1.f, 0.f));
        if (glm::length(spinAxis) > 1e-6f) {
            spinAxis = glm::normalize(spinAxis);
            bparams.angular_velocity = spinAxis * (ballSpin * shotSpeed / ballRadius);
        }

        bulletEnt = bullet_ecs::makeDynamicSphere(
            reg, bulletWorld, spawnPos, ballRadius, ballMass, launchVel, bparams);

        e = hybrid_ball::makePbdMirror(reg, spawnPos, ballRadius,
            ballRestitution, ballFriction,
            pbd::collision::kProjectile, kBallCollisionMask);
        pbd::attachSpin(reg, e, ballMass, ballRadius, 0.f, 0.995f, /*hollow=*/true);
    } else {
        float invMass = 1.f / std::max(ballMass, 0.001f);
        e = pbd::makeDynamicSphere(reg, spawnPos, ballRadius, invMass, launchVel);
        tagCollisionFilter(reg, e, pbd::collision::kProjectile, kBallCollisionMask);

        auto& sc = reg.get<pbd::sphere_collider>(e);
        sc.restitution = ballRestitution;
        sc.friction    = ballFriction;

        auto& sp = pbd::attachSpin(reg, e, ballMass, ballRadius, magnusScale,
                                    0.995f, /*hollow=*/true);
        glm::vec3 spinAxis = glm::cross(dir, glm::vec3(0.f, 1.f, 0.f));
        if (glm::length(spinAxis) > 1e-6f) {
            spinAxis = glm::normalize(spinAxis);
            sp.angular_vel = spinAxis * (ballSpin * shotSpeed / ballRadius);
        }
    }

    BallState bs;
    bs.entity       = e;
    bs.bulletEntity = bulletEnt;
    bs.prevY        = spawnPos.y;
    bs.scored       = false;
    bs.hueOff       = ofRandom(0.f, 360.f);
    balls.push_back(bs);
}

// ============================================================================
void ofApp::clearBalls() {
    for (auto& b : balls) {
        if (reg.valid(b.bulletEntity)) bullet_ecs::destroyBody(reg, b.bulletEntity);
        if (reg.valid(b.entity)) reg.destroy(b.entity);
    }
    balls.clear();
}

// ============================================================================
// checkScoring — detect when ball passes downward through the rim plane.
// Runs after physics.update() so positions are current.
// ============================================================================
void ofApp::checkScoring() {
    float rimY   = rimCenter.y;
    float rimX   = rimCenter.x;
    float rimZ   = rimCenter.z;
    float rimRad = rimRadius - rimNodeRadius;

    for (auto& bs : balls) {
        if (!reg.valid(bs.entity)) continue;
        auto* p  = reg.try_get<pbd::particle>(bs.entity);
        auto* sc = reg.try_get<pbd::sphere_collider>(bs.entity);
        if (!p) continue;

        float ballR    = sc ? sc->radius : ballRadius;
        float scoreRad = std::max(0.05f, rimRad - ballR * 0.85f);
        float curY     = p->position.y;
        float prevBottom = bs.prevY - ballR;
        float curBottom  = curY - ballR;

        if (!bs.scored && prevBottom > rimY && curBottom <= rimY) {
            float dx = p->position.x - rimX;
            float dz = p->position.z - rimZ;
            if (dx * dx + dz * dz < scoreRad * scoreRad) {
                score++;
                lastScoreTime = ofGetElapsedTimef();
                bs.scored = true;
            }
        }
        if (bs.scored && curY < rimY - rimRadius * 3.f)
            bs.scored = false;

        bs.prevY = curY;
    }
}

// ============================================================================
// checkPoleHit — detect when any ball is within one ball-radius of any pole
// particle.  Uses a 200 ms cooldown to avoid re-triggering on the same contact.
void ofApp::checkPoleHit() {
    if (poleHitCooldown > 0.f || poleParticles.empty()) return;

    for (auto& bs : balls) {
        if (!reg.valid(bs.entity)) continue;
        auto* bp = reg.try_get<pbd::particle>(bs.entity);
        auto* bsc = reg.try_get<pbd::sphere_collider>(bs.entity);
        if (!bp || !bsc) continue;

        float threshold = bsc->radius + poleHalf.x + 0.05f;

        for (auto pe : poleParticles) {
            if (!reg.valid(pe)) continue;
            const auto& pp = reg.get<pbd::particle>(pe);
            if (glm::distance(bp->position, pp.position) < threshold) {
                poleRingAmp     = std::min(poleRingAmp + 0.9f, 1.f);
                poleHitCooldown = 0.2f;
                return;
            }
        }
    }
}

// ============================================================================
void ofApp::update() {
    ofxPBDExample::updateViewCamInput(cam, ImGui::GetIO().WantCaptureMouse);

    float frameDt = float(ofGetLastFrameTime());
    physicsAccumulator += std::min(frameDt, kMaxPhysicsStep);
    float t = ofGetElapsedTimef();

    // ── Chaos mode ──────────────────────────────────────────────────────────
    if (chaosMode) {
        float gust   = gravityY + std::sin(t * 0.35f) * 4.f;
        float wx     = std::sin(t * 0.8f + 1.4f);
        float wz     = std::cos(t * 0.5f + 0.3f);
        physics.setGravity({ 0.f, gust, 0.f });
        if (bulletReady)
            bulletWorld.setGravity({ 0.f, gust, 0.f });
        if (reg.valid(windEntity)) {
            auto& wf   = reg.get<pbd::wind_force>(windEntity);
            wf.direction = glm::normalize(glm::vec3(wx, 0.f, wz));
            wf.strength  = windStrength + 3.5f * std::abs(std::sin(t * 0.6f));
        }
    } else {
        // Non-chaos: just keep physics gravity synced with slider
        physics.setGravity({ 0.f, gravityY, 0.f });
        if (bulletReady)
            bulletWorld.setGravity({ 0.f, gravityY, 0.f });
        if (reg.valid(windEntity))
            reg.get<pbd::wind_force>(windEntity).strength = windStrength;
    }

    // Cull balls that have fallen far or flown out of scene
    static const glm::vec3 kSceneCenter { 0.f, 5.f, 0.f };
    balls.erase(std::remove_if(balls.begin(), balls.end(), [&](BallState& bs) {
        if (!reg.valid(bs.entity)) return true;
        auto* p = reg.try_get<pbd::particle>(bs.entity);
        if (p && (glm::distance(p->position, kSceneCenter) > 50.f || p->position.y < -8.f)) {
            if (reg.valid(bs.bulletEntity)) bullet_ecs::destroyBody(reg, bs.bulletEntity);
            reg.destroy(bs.entity);
            return true;
        }
        return false;
    }), balls.end());

    // Keep all live balls' collider material + spin params in sync with UI sliders
    for (auto& bs : balls) {
        if (!reg.valid(bs.entity)) continue;
        if (auto* sc = reg.try_get<pbd::sphere_collider>(bs.entity)) {
            sc->restitution = ballRestitution;
            sc->friction    = ballFriction;
        }
        if (!useBulletBall) {
            if (auto* sp = reg.try_get<pbd::spin>(bs.entity))
                sp->magnus_scale = magnusScale;
        }
    }

    // Live-tune rigid pole constraints from sliders (no rebuild required).
    if (reg.valid(poleBody) && reg.all_of<pbd::rigid_body>(poleBody)) {
        for (auto ce : reg.get<pbd::rigid_body>(poleBody).constraints) {
            if (auto* dc = reg.try_get<pbd::distance_constraint>(ce))
                dc->compliance = poleCompliance;
            if (auto* hc = reg.try_get<pbd::hinge_constraint>(ce)) {
                hc->compliance      = poleHingeCompliance;
                hc->max_swing_angle = poleMaxSwing;
            }
        }
    }

    int physicsSteps = 0;
    while (physicsAccumulator >= kFixedPhysicsStep) {
        if (useBulletBall && bulletReady) {
            bulletWorld.update(kFixedPhysicsStep);
            syncBulletMirrors();
        }
        physics.update(reg, kFixedPhysicsStep);
        if (fixedHoop) pinFixedHoop();
        physicsAccumulator -= kFixedPhysicsStep;
        physicsSteps++;
    }

    if (physicsSteps == 0 && !physics.isPaused()) {
        // Low FPS — still advance at least one small step so sim doesn't freeze.
        float dt = std::min(frameDt, kMaxPhysicsStep);
        if (dt > 1e-6f) {
            if (useBulletBall && bulletReady) {
                bulletWorld.update(dt);
                syncBulletMirrors();
            }
            physics.update(reg, dt);
            if (fixedHoop) pinFixedHoop();
        }
    } else if (!fixedHoop) {
        refreshHoopAnchorsFromPhysics();
    }

    checkScoring();
    checkPoleHit();

    const float dt = std::max(frameDt, 1e-6f);
    // Amplitude decays to ~5 % per second; phase advances at ~18 Hz (metallic ring).
    poleRingAmp    *= std::pow(0.05f, dt);
    poleRingPhase  += dt * 18.f * glm::two_pi<float>();
    poleHitCooldown = std::max(0.f, poleHitCooldown - dt);
}

// ============================================================================
void ofApp::draw() {
    // Psychedelic sky: cycle the clear-colour every frame
    if (chaosMode) {
        float t = ofGetElapsedTimef();
        ofColor sky;
        sky.setHsb(uint8_t(std::fmod(t * 18.f, 256.f)), 190, 28);
        ofBackground(sky);
    } else {
        ofBackground(12, 14, 22);
    }

    cam.begin();

    drawScene();
    if (isAiming) drawTrajectoryGhost();
    cam.end();

    drawScoreFlash();

    gui.begin();
    drawUI();
    gui.end();
    gui.draw();
}

// ============================================================================
void ofApp::exit() {
    clearBalls();
    if (bulletReady) {
        bulletFloor.remove();
        bulletWorld.destroy();
        bulletReady = false;
    }
}

// ============================================================================
// Rendering
// ============================================================================

void ofApp::drawScene() {
    drawCourt();
    if (wireframe) {
        ofxPBD::drawDebug(reg);
    } else {
        drawHoop();
        drawNet();
        drawBalls();
    }
}

// ============================================================================
void ofApp::drawCourt() {
    if (chaosMode) {
        // Psychedelic floor — vivid hue offset 120° from the sky colour
        float t = ofGetElapsedTimef();
        ofColor diff;
        diff.setHsb(uint8_t(std::fmod(t * 30.f + 85.f, 256.f)), 230, 210);
        matCourt.setDiffuseColor(diff);
        matCourt.setAmbientColor(ofColor(diff.r / 5, diff.g / 5, diff.b / 5));
        matCourt.setSpecularColor(ofColor(255, 255, 255));
        matCourt.setEmissiveColor(ofColor(diff.r / 6, diff.g / 6, diff.b / 6));
    } else {
        matCourt.setDiffuseColor(ofColor(160, 110, 55));
        matCourt.setAmbientColor(ofColor(70, 48, 22));
        matCourt.setSpecularColor(ofColor(200, 180, 130));
        matCourt.setEmissiveColor(ofColor(0, 0, 0));
    }

    ofEnableLighting();
    keyLight.enable();
    fillLight.enable();

    // Hardwood floor — a large plane with polygon offset to avoid z-fighting
    glEnable(GL_POLYGON_OFFSET_FILL);
    glPolygonOffset(2.f, 2.f);
    matCourt.begin();
    ofPushMatrix();
    ofRotateDeg(90, 1, 0, 0);
    ofDrawPlane(0, 0, 80, 60);
    ofPopMatrix();
    matCourt.end();
    glDisable(GL_POLYGON_OFFSET_FILL);

    keyLight.disable();
    fillLight.disable();
    ofDisableLighting();

    // Grid lines
    ofPushStyle();
    if (chaosMode) {
        float t = ofGetElapsedTimef();
        ofColor lineCol;
        lineCol.setHsb(uint8_t(std::fmod(t * 55.f + 170.f, 256.f)), 255, 220, 160);
        ofSetColor(lineCol);
        ofSetLineWidth(1.2f);
    } else {
        ofSetColor(50, 38, 18, 100);
        ofSetLineWidth(0.5f);
    }
    ofNoFill();
    for (int i = -20; i <= 20; ++i) {
        float f = float(i) * 1.5f;
        ofDrawLine(f, 0.005f, -30.f, f,  0.005f, 30.f);
        ofDrawLine(-30.f, 0.005f, f,  30.f, 0.005f, f);
    }
    ofPopStyle();
}

// ============================================================================
void ofApp::drawHoop() {
    ofEnableLighting();
    keyLight.enable();
    fillLight.enable();

    // ── Backboard ───────────────────────────────────────────────────────────
    matBoard.begin();
    ofDrawBox(backboardPos.x, backboardPos.y, backboardPos.z,
              backboardHalf.x * 2.f, backboardHalf.y * 2.f, backboardHalf.z * 2.f);
    matBoard.end();

    // Orange target square on the front face of the backboard
    matBoardTarget.begin();
    ofDrawBox(backboardPos.x,
              backboardPos.y + 0.05f,
              backboardPos.z + backboardHalf.z + 0.012f,
              0.60f, 0.44f, 0.014f);
    matBoardTarget.end();

    // ── Rigid pole (root→tip) + bracket into backboard rear mount ───────────
    glm::vec3 livePoleTop = poleTop;
    if (!poleParticles.empty() && reg.valid(poleParticles.back()))
        livePoleTop = reg.get<pbd::particle>(poleParticles.back()).position;

    if (!poleParticles.empty()) {
        float glow = poleRingAmp * std::abs(std::sin(poleRingPhase)) * 0.7f;
        matPole.setEmissiveColor(ofColor(int(200 * glow), int(140 * glow), int(30 * glow)));
        matPole.begin();
        for (int i = 0; i + 1 < (int)poleParticles.size(); ++i) {
            if (!reg.valid(poleParticles[i]) || !reg.valid(poleParticles[i+1])) continue;
            const auto& pa = reg.get<pbd::particle>(poleParticles[i]);
            const auto& pb = reg.get<pbd::particle>(poleParticles[i+1]);
            drawSegment(pa.position, pb.position, poleHalf.x);
        }
        // Horizontal backing bracket: pole top → weld on back of board
        drawSegment(livePoleTop, boardRearMount, poleHalf.x * 1.15f);
        matPole.end();
        matPole.setEmissiveColor(ofColor(0, 0, 0));
    }

    // ── Rim mounting plate (front face) + extension arm (gooseneck) ──────────
    // Plate → arm → rimBackAttach → torus ring (no gap at ring centre).
    matMount.begin();
    ofDrawBox(rimMountPlate.x, rimMountPlate.y, rimMountPlate.z,
              rimMountPlateHalf.x * 2.f, rimMountPlateHalf.y * 2.f, rimMountPlateHalf.z * 2.f);

    // Arm starts at front face of plate (bolt line), ends at back of steel ring.
    glm::vec3 armStart = {
        rimMountPlate.x,
        rimMountPlate.y,
        rimMountPlate.z + rimMountPlateHalf.z
    };
    drawSegment(armStart, rimBackAttach, rimNodeRadius * 0.95f);
    // Hub where arm meets the ring
    ofDrawSphere(rimBackAttach, rimNodeRadius * 1.35f);
    matMount.end();

    // ── Rim ring — torus matches physics collider (major + minor radii) ───────
    matRim.begin();
    drawTorus(rimCenter, rimRadius, rimNodeRadius);
    matRim.end();

    keyLight.disable();
    fillLight.disable();
    ofDisableLighting();

    // ── Ring pulse — expanding gold circles on the floor when pole is hit ─────
    if (poleRingAmp > 0.02f) {
        ofEnableAlphaBlending();
        ofEnableBlendMode(OF_BLENDMODE_ADD);
        ofNoFill();
        ofSetLineWidth(2.5f);
        const float cycles = poleRingPhase / glm::two_pi<float>();
        for (int k = 0; k < 4; ++k) {
            float t = std::fmod(cycles * 0.4f - float(k) * 0.25f, 1.f);
            if (t < 0.f) t += 1.f;
            float alpha = (1.f - t) * poleRingAmp;
            if (alpha < 0.02f) continue;
            float r = poleHalf.x * (1.8f + t * 5.f);
            ofSetColor(255, 190, 60, int(220 * alpha));
            ofPushMatrix();
            ofTranslate(polePos.x, 0.01f, polePos.z);
            ofRotateDeg(-90.f, 1.f, 0.f, 0.f);   // lie flat in XZ plane
            ofDrawCircle(0.f, 0.f, r);
            ofPopMatrix();
        }
        ofSetLineWidth(1.f);
        ofFill();
        ofDisableBlendMode();
    }
}

// ============================================================================
void ofApp::drawNet() {
    if (netGrid.empty()) return;

    ofEnableLighting();
    keyLight.enable();
    fillLight.enable();
    matNet.begin();

    const float segR = 0.008f;
    const float crsR = 0.006f;

    // Radial strands
    for (int i = 0; i < (int)netGrid.size(); ++i) {
        const auto& row = netGrid[i];
        for (int s = 0; s + 1 < (int)row.size(); ++s) {
            if (!reg.valid(row[s]) || !reg.valid(row[s+1])) continue;
            const auto& pa = reg.get<pbd::particle>(row[s]);
            const auto& pb = reg.get<pbd::particle>(row[s+1]);
            drawSegment(pa.position, pb.position, segR);
        }
    }

    // Cross-link strands (read from constraint entities)
    for (auto ce : netCrossLinks) {
        if (!reg.valid(ce)) continue;
        auto* dc = reg.try_get<pbd::distance_constraint>(ce);
        if (!dc) continue;
        auto* pa = reg.try_get<pbd::particle>(dc->a);
        auto* pb = reg.try_get<pbd::particle>(dc->b);
        if (pa && pb) drawSegment(pa->position, pb->position, crsR);
    }

    matNet.end();
    keyLight.disable();
    fillLight.disable();
    ofDisableLighting();
}

// ============================================================================
void ofApp::drawBalls() {
    ofEnableLighting();
    keyLight.enable();
    fillLight.enable();

    float t = ofGetElapsedTimef();

    for (auto& bs : balls) {
        if (!reg.valid(bs.entity)) continue;
        auto* p  = reg.try_get<pbd::particle>(bs.entity);
        auto* sc = reg.try_get<pbd::sphere_collider>(bs.entity);
        if (!p || !sc) continue;

        auto* sp = reg.try_get<pbd::spin>(bs.entity);

        // Apply orientation so the sphere rotates with its spin state.
        // Useful now for visual debugging; critical once ball textures are added.
        ofPushMatrix();
        ofTranslate(p->position);
        if (sp) ofMultMatrix(glm::mat4_cast(sp->orientation));

        if (rainbowBalls) {
            float spd = glm::length(p->velocity);
            float hue = std::fmod(t * 80.f + bs.hueOff + spd * 12.f, 360.f);
            ofColor col;
            col.setHsb(hue, 220, 255);
            ofSetColor(col);
            ofDrawSphere(glm::vec3(0.f), sc->radius);
        } else {
            matBall.begin();
            ofDrawSphere(glm::vec3(0.f), sc->radius);
            matBall.end();
        }

        ofPopMatrix();

        // Spin axis indicator — draw a thin arrow when spinning fast enough to see
        if (sp) {
            float omega = glm::length(sp->angular_vel);
            if (omega > 1.f) {
                glm::vec3 axis = sp->angular_vel / omega;
                float     len  = std::min(omega * 0.03f, sc->radius * 1.4f);
                ofSetColor(255, 255, 80, 180);
                ofSetLineWidth(2.f);
                ofDrawArrow(p->position - axis * len, p->position + axis * len, len * 0.3f);
                ofSetLineWidth(1.f);
            }
        }
    }

    keyLight.disable();
    fillLight.disable();
    ofDisableLighting();
}

// ============================================================================
void ofApp::drawTrajectoryGhost() {
    glm::vec3 camPos   = cam.getGlobalPosition();
    glm::vec3 worldFar = cam.screenToWorld(glm::vec3(float(aimCurrentX), float(aimCurrentY), 1.f));
    glm::vec3 dir      = worldFar - camPos;
    if (glm::length(dir) < 1e-6f) return;
    dir = glm::normalize(dir);

    float dragPx = glm::length(glm::vec2(
        float(aimCurrentX - aimStartX),
        float(aimCurrentY - aimStartY)));
    float speed = std::clamp(shootSpeed + dragPx * 0.045f, 4.f, 30.f);

    glm::vec3 pos = camPos + dir * 1.5f;
    glm::vec3 vel = dir * speed;
    float g = physics.getGravity().y;

    ofPushStyle();
    ofSetColor(255, 255, 120, 180);
    ofSetLineWidth(2.f);
    ofNoFill();
    glm::vec3 prev = pos;
    for (int i = 1; i <= 36; ++i) {
        float t = float(i) * 0.055f;
        glm::vec3 pt = pos + vel * t + glm::vec3(0.f, 0.5f * g * t * t, 0.f);
        ofDrawLine(prev, pt);
        prev = pt;
        if (pt.y < -1.f) break;
    }
    ofPopStyle();
}

// ============================================================================
void ofApp::drawScoreFlash() {
    float timeSince = ofGetElapsedTimef() - lastScoreTime;
    if (timeSince >= 2.0f) return;

    float alpha = 1.0f - timeSince / 2.0f;
    float scale = 1.0f + (1.0f - timeSince / 0.4f) * 0.5f;
    scale = std::max(scale, 1.0f);

    ImGuiViewport* vp = ImGui::GetMainViewport();
    ImVec2 centre = {
        vp->WorkPos.x + vp->WorkSize.x * 0.5f,
        vp->WorkPos.y + vp->WorkSize.y * 0.28f
    };
    ImGui::SetNextWindowPos(centre, ImGuiCond_Always, ImVec2(0.5f, 0.5f));
    ImGui::SetNextWindowBgAlpha(0.f);
    ImGui::SetNextWindowSize(ImVec2(500, 100));
    ImGui::Begin("##score_flash", nullptr,
        ImGuiWindowFlags_NoDecoration | ImGuiWindowFlags_NoInputs |
        ImGuiWindowFlags_NoNav       | ImGuiWindowFlags_NoBackground |
        ImGuiWindowFlags_NoBringToFrontOnFocus);

    // Draw "SCORE!" in gold / white
    float hue = std::fmod(timeSince * 200.f, 360.f);
    ofColor fc; fc.setHsb(hue, 200, 255);
    ImGui::PushStyleColor(ImGuiCol_Text,
        ImVec4(fc.r / 255.f, fc.g / 255.f, fc.b / 255.f, alpha));

    const char* txt = "SCORE!";
    float tw = ImGui::CalcTextSize(txt).x * scale;
    ImGui::SetCursorPosX((500.f - tw) * 0.5f);
    ImGui::SetWindowFontScale(scale);
    ImGui::Text("%s", txt);
    ImGui::SetWindowFontScale(1.f);

    ImGui::PopStyleColor();
    ImGui::End();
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
        ImGui::DockBuilderAddNode(id,
            ImGuiDockNodeFlags_DockSpace | ImGuiDockNodeFlags_PassthruCentralNode);
        ImGui::DockBuilderSetNodeSize(id, vp->WorkSize);
        ImGuiID left, center;
        ImGui::DockBuilderSplitNode(id, ImGuiDir_Left, 0.30f, &left, &center);
        ImGui::DockBuilderDockWindow(ICON_FA_BASKETBALL_BALL " Hoop Dreams", left);
        ImGui::DockBuilderFinish(id);
        dockLayoutBuilt = true;
    }
    ImGui::End();
}

void ofApp::drawControlPanel() {
    if (!ImGui::Begin(ICON_FA_BASKETBALL_BALL " Hoop Dreams")) { ImGui::End(); return; }

    // Score display
    ImGui::PushStyleColor(ImGuiCol_Text, ImVec4(1.f, 0.75f, 0.f, 1.f));
    ImGui::Text("SCORE   %d", score);
    ImGui::PopStyleColor();
    ImGui::Text("FPS     %d", (int)ofGetFrameRate());
    ImGui::Text("Balls   %d", (int)balls.size());

    // ── Physics Presets ──────────────────────────────────────────────────────
    ImGui::SeparatorText("Reality Scale");
    ImGui::TextDisabled("Real World  ──────────────  Unnatural Wonders");
    ImGui::Spacing();
    for (int i = 0; i < kPresetCount; ++i) {
        if (i > 0) ImGui::SameLine();
        if (i == activePresetIndex) ImGui::PushStyleColor(ImGuiCol_Button, ImVec4(0.2f, 0.45f, 0.2f, 1.f));
        if (ImGui::Button(kPresets[i].name))
            applyPreset(i);
        if (i == activePresetIndex) ImGui::PopStyleColor();
    }

    // ── Simulation ───────────────────────────────────────────────────────────
    ImGui::SeparatorText("Simulation");
    int sub = physics.getSubsteps();
    if (ImGui::SliderInt("Substeps", &sub, 1, 64)) physics.setSubsteps(sub);
    bool ccd = physics.config().enable_ccd;
    if (ImGui::Checkbox("CCD (fast shots)", &ccd)) physics.config().enable_ccd = ccd;
    if (ImGui::Checkbox("Fixed hoop", &fixedHoop)) {
        syncFixedHoopState();
        if (fixedHoop) pinFixedHoop();
    }
    ImGui::SetItemTooltip("Pin rim and backboard mount in place while shooting.");
    if (bulletReady) {
        if (ImGui::Checkbox("Bullet ball (hybrid)", &useBulletBall)) {
            clearBalls();
            syncFloorCollisionForHybrid();
        }
        ImGui::SetItemTooltip("Rigid Bullet ball for flight + floor; PBD mirror for net and rim.");
        if (useBulletBall)
            ImGui::TextDisabled("  hybrid: Bullet flight, PBD net/rim contact");
    } else {
        useBulletBall = false;
        ImGui::TextDisabled("Bullet world unavailable — PBD balls only.");
    }
    if (physics.isPaused()) {
        if (ImGui::Button(ICON_FA_PLAY " Resume",       ImVec2(-1,0))) physics.setPaused(false);
        if (ImGui::Button(ICON_FA_STEP_FORWARD " Step", ImVec2(-1,0))) physics.step(reg, 1.f/60.f);
    } else {
        if (ImGui::Button(ICON_FA_PAUSE " Pause",       ImVec2(-1,0))) physics.setPaused(true);
    }

    // ── Ball Properties ──────────────────────────────────────────────────────
    ImGui::SeparatorText("Ball");
    ImGui::SliderFloat("Radius",      &ballRadius,      0.10f,  0.60f, "%.2f");
    ImGui::SliderFloat("Mass (kg)",   &ballMass,        0.02f, 10.0f,  "%.2f");
    ImGui::SliderFloat("Bounciness",  &ballRestitution, 0.0f,   3.0f,  "%.2f");
    ImGui::TextDisabled("  0 = dead   0.76 = NBA   1+ = super ball   3 = chaos");
    ImGui::TextDisabled("  pairs with surfaces at contact (floor restitution = 0.4)");
    ImGui::SliderFloat("Friction",    &ballFriction,    0.0f,   1.0f,  "%.2f");
    ImGui::SliderFloat("Speed",       &shootSpeed,      4.f,   30.f,   "%.1f");

    ImGui::SeparatorText("Spin");
    ImGui::SliderFloat("Launch Backspin", &ballSpin,     0.0f,  3.0f, "%.2f");
    ImGui::SetItemTooltip("Backspin at launch.\n"
                          "0 = no spin   1 = rolling speed   3 = heavy backspin\n"
                          "Affects bounce angle off backboard & floor.");
    ImGui::SliderFloat("Magnus Lift",     &magnusScale,  0.0f, 0.02f, "%.4f");
    ImGui::SetItemTooltip("Aerodynamic curve force: F = magnus * (spin x velocity)\n"
                          "0 = no curve   0.003 = realistic   0.01+ = super-spin");
    ImGui::TextDisabled("  yellow arrow = spin axis (visible when spinning fast)");

    ImGui::Checkbox("Rainbow Balls  (B)", &rainbowBalls);

    // ── Rim & Net ─────────────────────────────────────────────────────────────
    ImGui::SeparatorText("Rim & Net");
    {
        bool rebuild = false;
        ImGui::SliderFloat("Rim Radius",      &rimRadius,     0.30f, 1.20f, "%.2f");
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SliderFloat("Rim Height",      &rimCenter.y,   3.0f,  14.0f, "%.1f");
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::TextDisabled("  pole → board → mount plate → arm → ring");
        ImGui::SliderInt  ("Rim Segments",    &rimNodeCount,  6,    24);
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::Separator();
        float netRadMax = rimRadius - rimNodeRadius * 0.35f;
        netRadius = std::min(netRadius, netRadMax);
        ImGui::SliderFloat("Bottom Opening",  &netRadius,     0.05f, netRadMax, "%.2f");
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::TextDisabled("  net hangs below rim  |  score zone = ring opening");
        ImGui::SliderFloat("Net Height",      &netHeight,     0.3f,  3.0f,  "%.2f");
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        ImGui::SliderInt  ("Net Segments",    &netSegments,   2,    12);
        rebuild |= ImGui::IsItemDeactivatedAfterEdit();
        rebuild |= logComplianceSlider("Net stretch (compliance)", &netCompliance, 1e-6f, 0.5f,
            "Rope stretchiness. Lower = tighter net. Values are XPBD compliance (unitless).");
        if (rebuild) resetCourt();
    }

    // ── World ─────────────────────────────────────────────────────────────────
    ImGui::SeparatorText("World");
    ImGui::SliderFloat("Gravity Y",   &gravityY,      -20.f, 5.f, "%.2f");
    ImGui::TextDisabled("  -9.81 = Earth   0 = space   +5 = floats up");
    ImGui::SliderFloat("Wind",        &windStrength,    0.f, 12.f, "%.1f");
    ImGui::Checkbox("Chaos Mode  (X)", &chaosMode);
    ImGui::TextDisabled("  oscillating gravity + turbulent wind");

    // ── Rigid pole (shaft + base hinge) ─────────────────────────────────────
    ImGui::SeparatorText("Pole");
    {
        bool rebuild = false;
        rebuild |= logComplianceSlider("Shaft stiffness (compliance)", &poleCompliance,
            1e-10f, 1e-5f,
            "Rod stretch stiffness. Lower = stiffer steel (~1e-10 is nearly rigid).");
        rebuild |= logComplianceSlider("Base spring (compliance)", &poleHingeCompliance,
            1e-6f, 5e-2f,
            "Ground hinge softness. Lower = pole stays upright; higher = more sway.");
        rebuild |= labeledFloatSlider("Max lean angle", &poleMaxSwing, 0.05f, 1.2f, "%.2f rad",
            "Maximum lean before the hinge limit pushes back.");
        if (rebuild) resetCourt();
    }

    // ── Actions ──────────────────────────────────────────────────────────────
    ImGui::SeparatorText("Actions");
    if (ImGui::Button("Free-throw camera", ImVec2(-1,0))) setFreeThrowCamera();
    ImGui::Checkbox("One ball at a time", &singleBallMode);
    if (ImGui::Button(ICON_FA_CIRCLE " Clear Balls",  ImVec2(-1,0))) clearBalls();
    if (ImGui::Button(ICON_FA_REDO   " Reset Court",  ImVec2(-1,0))) resetCourt();

    ImGui::SeparatorText("Render");
    ImGui::Checkbox("Wireframe  (W)", &wireframe);

    // ── Help ──────────────────────────────────────────────────────────────────
    ImGui::SeparatorText("Help");
    ImGui::TextDisabled("Drag left-click  →  aim + power, release to shoot");
    ImGui::TextDisabled("Tap left-click   →  default speed shot");
    ImGui::TextDisabled("Right-drag  →  orbit");
    ImGui::TextDisabled("Middle-drag →  pan");
    ImGui::TextDisabled("B           →  rainbow balls");
    ImGui::TextDisabled("X           →  chaos mode");
    ImGui::TextDisabled("C           →  clear balls");
    ImGui::TextDisabled("W           →  wireframe");
    ImGui::TextDisabled("Space       →  pause");
    ImGui::TextDisabled("R           →  reset");
    ImGui::TextDisabled("Fixed hoop and Bullet/PBD hybrid are in Simulation");

    ImGui::End();
}

// ============================================================================
// Input
// ============================================================================

void ofApp::keyPressed(int key) {
    if (ImGui::GetIO().WantCaptureKeyboard) return;
    switch (key) {
        case 'r': case 'R': resetCourt();              break;
        case 'c': case 'C': clearBalls();              break;
        case 'b': case 'B': rainbowBalls = !rainbowBalls; break;
        case 'x': case 'X': chaosMode    = !chaosMode; break;
        case 'w': case 'W': wireframe    = !wireframe;  break;
        case ' ':           physics.togglePaused();     break;
    }
}

void ofApp::keyReleased(int key) { (void)key; }

void ofApp::mousePressed(int x, int y, int button) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    if (button == OF_MOUSE_BUTTON_LEFT) {
        isAiming    = true;
        aimStartX   = aimCurrentX = x;
        aimStartY   = aimCurrentY = y;
    }
}

void ofApp::mouseDragged(int x, int y, int button) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    if (button == OF_MOUSE_BUTTON_LEFT && isAiming) {
        aimCurrentX = x;
        aimCurrentY = y;
    }
}

void ofApp::mouseReleased(int x, int y, int button) {
    if (ImGui::GetIO().WantCaptureMouse) return;
    if (button != OF_MOUSE_BUTTON_LEFT || !isAiming) return;

    aimCurrentX = x;
    aimCurrentY = y;
    float dragPx = glm::length(glm::vec2(
        float(aimCurrentX - aimStartX),
        float(aimCurrentY - aimStartY)));
    float speed = (dragPx > 4.f)
        ? std::clamp(shootSpeed + dragPx * 0.045f, 4.f, 30.f)
        : shootSpeed;
    fireBall(aimCurrentX, aimCurrentY, speed);
    isAiming = false;
}

void ofApp::windowResized(int w, int h) { dockLayoutBuilt = false; }
