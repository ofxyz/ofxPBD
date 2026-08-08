#include "ofMain.h"
#include "ofApp.h"

int main() {
    ofGLFWWindowSettings settings;
    settings.setSize(1600, 900);
    settings.windowMode = OF_WINDOW;
    settings.resizable  = true;
    settings.numSamples = 4;
    settings.title      = "ofxPBD — example-car (ofKitty)";
    auto window = ofCreateWindow(settings);

    auto app = std::make_shared<ofApp>();

    ofkitty::runtime().setAppName("example-car");
    ofkitty::Runtime::attach(window, app, app->registry());

    ofRunApp(window, std::move(app));
    ofRunMainLoop();
}
