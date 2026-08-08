# example-car (ofKitty)



Multi-car **XPBD** driving demo using the full **ofKitty** stack:



- **ofxKit** — Runtime overlay (Scene / Properties / Toolbar), **CTRL+E** edit mode

- **ofxEnTTKit** — `ecs::node_component`, tags, selectables in the scene graph

- **ofxEnTTInspector** — Properties panel + custom PBD / car inspectors

- **ofxImGuiStyle** — themed UI

- **ofxPBD** — `makeVehicle`, suspension, engine block



## Physics



Each car is a **`car_profile_component`** entity in the scene tree (select in Scene panel).

Physics uses `pbd::vehicle_body`: frame, sprung wheels, welded engine (local-space offset).

Colliders: **four wheels** + **four hubs** + **center body** + **engine** (toggle with **C**).

Static boxes/spheres in the scene are collidable obstacles.



## Controls



| Input | Action |

|-------|--------|

| **CTRL+E** / **TAB** | Toggle ofKitty editor |

| **0** | World camera (all cars + grid) |

| **1 / 2 / 3** | Chase camera + drive that car |

| **Tab** | Cycle drive target only |

| **WASD** + **Space** | Drive active car |

| **F** | Wireframe wheels (spokes + barrel rings show rotation) |

| **C** | Show physics collider spheres |

| **R** | Reset physics |

| **P** | Pause solver |



In edit mode use **Scene** to pick a car:



- **Car Geometry** — mesh resolution, tire width, drive mode (FWD/RWD/AWD), drift sliders

- **Properties** — full car profile + chassis layout (no duplicate headers)

- **Terrain** — procedural hills (amplitude, frequency, grid) + rebuild colliders

- **Minesweeper Field** — visual grid on the hills (Curt Johnson / Minesweeper homage)



**Respawn** applies track / wheelbase / suspension layout changes.



## Sound



Audio was moved to **`example-sound-demo`** (ofxPlayString + ofxOpen303). This example is visual/physics only.



## Panels



- **Car Fleet** — select car, reset all

- **PBD Solver** — substeps, CCD, gravity

- Built-in **Properties**, **Scene**, **Toolbar** from Runtime



## Build



```bash

cd addons/ofxPBD/example-car

make -j8

make run

```



Same core addon set as `ofxKit/example-ofKitty` plus `ofxPBD` (no `ofxAssimpModelLoader` — not used here).


