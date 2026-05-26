meta:
	ADDON_NAME = ofxPBD
	ADDON_DESCRIPTION = Unified XPBD physics for openFrameworks — cloth, soft bodies, ropes and rigid spheres in one ECS-native solver.
	ADDON_AUTHOR = ofKitty
	ADDON_TAGS = "physics" "pbd" "xpbd" "cloth" "softbody" "rope" "ecs" "entt"
	ADDON_URL = https://github.com/ofKitty/ofxPBD

common:
	# ofxEnTT provides EnTT headers (required).
	# ofxEnTTKit is optional — include it to use ofxPBDKit.h.
	ADDON_DEPENDENCIES = ofxEnTT

	# All solver code is header-only — just add the src/ include path.
	ADDON_INCLUDES = src

vs:
	ADDON_CPPFLAGS += /std:c++17

msys2:
	ADDON_CPPFLAGS += -std=c++17

linux64:
linux64gcc6:
linuxarmv6l:
linuxarmv7l:
osx:
ios:
tvos:
