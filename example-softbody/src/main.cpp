#include "ofApp.h"

int main() {
    ofGLFWWindowSettings settings;
    settings.setSize(1600, 900);
    settings.windowMode = OF_WINDOW;
    settings.resizable  = true;
    settings.numSamples = 8;   // MSAA 8x anti-aliasing
    auto window = ofCreateWindow(settings);
    ofRunApp(window, std::make_shared<ofApp>());
    ofRunMainLoop();
}
