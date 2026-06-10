#pragma once

// ImGui docking helper for ofxPBD examples — not part of the core solver API.
// Requires imgui.h (typically via ofxImGui).

#include "imgui.h"

namespace ofxPBDExample {

/// Fullscreen dock host flags for PassthruCentralNode viewports.
/// NoInputs is required so the host window does not steal mouse from ofEasyCam.
inline ImGuiWindowFlags dockHostWindowFlags() {
    return ImGuiWindowFlags_NoDocking | ImGuiWindowFlags_NoTitleBar
         | ImGuiWindowFlags_NoCollapse | ImGuiWindowFlags_NoResize
         | ImGuiWindowFlags_NoMove     | ImGuiWindowFlags_NoBringToFrontOnFocus
         | ImGuiWindowFlags_NoNavFocus | ImGuiWindowFlags_NoBackground
         | ImGuiWindowFlags_NoInputs;
}

} // namespace ofxPBDExample
