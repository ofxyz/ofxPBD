#pragma once

// Optional camera helpers for ofxPBD examples — not pulled in by ofxPBD.h.

#include "ofEasyCam.h"

namespace ofxPBDExample {

inline void setupViewCam(ofEasyCam& cam) {
    cam.removeAllInteractions();
    cam.addInteraction(ofEasyCam::TRANSFORM_ROTATE, OF_MOUSE_BUTTON_LEFT);
    cam.addInteraction(ofEasyCam::TRANSFORM_TRANSLATE_XY, OF_MOUSE_BUTTON_MIDDLE);
}

inline void setupViewCamReserveLeftClick(ofEasyCam& cam) {
    cam.removeAllInteractions();
    cam.addInteraction(ofEasyCam::TRANSFORM_ROTATE, OF_MOUSE_BUTTON_RIGHT);
    cam.addInteraction(ofEasyCam::TRANSFORM_TRANSLATE_XY, OF_MOUSE_BUTTON_MIDDLE);
}

inline void updateViewCamInput(ofEasyCam& cam, bool imguiWantsMouse) {
    if (imguiWantsMouse) cam.disableMouseInput();
    else                 cam.enableMouseInput();
}

} // namespace ofxPBDExample
