# ofxPBD — Physics Roadmap



Tracks gaps, completed work, and planned features in `pbd/` and examples.

Priority is oriented toward **example-basketball** (extreme presets) and

general simulation quality.



**Basketball-critical work (hoop weld, torus rim, CCD for fast balls, pole rod)

is done.** What follows is open improvements, known limitations, and longer-term items.



---



## ✅ Completed (core + basketball)



| Item | Location | Notes |

|------|----------|-------|

| Ball spin | `pbd::spin`, `attachSpin()`, solver + contacts | Magnus, rolling friction, backspin on launch |

| Box contact XPBD | `solve_box_contact` + `sdt` | Matches plane/floor bounce encoding |

| CCD — statics | `pbd/ccd.h` Pass 1 | Swept sphere vs plane, sphere, OBB box, torus |

| CCD — dynamic spheres | Pass 3 | Ball vs ball (two-moving TOI) |

| CCD — other bodies | Pass 1b, Pass 2 | Rope/rigid/cloth capsules vs balls; cloth points vs balls |

| CCD — net/board strands | Pass 1a | Swept segment capsule vs static OBB (`sweep_capsule_box_t`) |

| CCD — moving statics | `update_followed_colliders` | Backboard + torus follow hoop particles before CCD |

| Post-constraint collide | `solver.h` | Second `resolve_collisions` after constraints |

| `hinge_constraint` | `constraints.h`, solver | Rod length + compliant swing |

| `fixed_constraint` | `constraints.h`, solver, `makeFixedConstraint` | Hoop welds, net tops → rim |

| `rigid_body` + `makeRigidRod` | `factories.h` | Basketball pole: stiff shaft + base hinge |

| `spin` on rod tip | `makeRigidRod` | Orientation proxy only (not full 6-DOF) |

| Hoop welded to pole | `makeHoopFrame`, `example-basketball` | No `syncHoopToPoleMount`; `follows_particle` on board/torus |

| Torus rim collider | `torus_collider`, `solve_torus_contact` | One analytic ring per hoop |

| Cloth segment capsules | `gather_body_capsules()` | Pass 1b discrete + CCD for cloth grid edges |

| Cloth self-collision | Pass 4 | Spatial hash; non-neighbor grid particles |

| Rope self-collision | Pass 4 | Spatial hash across all `rope_body` strands |
| Segment self-collision | Pass 4 | Closest segment–segment repulsion (cloth, rope, rods) |
| Analytic sphere–capsule CCD | `sweep_sphere_capsule_t` | Piecewise quadratic vs sampled segments |
| Capsule–box CCD polish | `sweep_capsule_box_t` | Bracket + bisection on segment–OBB gap |
| Magnus integration | `solver.h` | Spin force applied before position prediction |
| Hinge cone limit | `solve_hinge` | Hard `max_swing_angle` targets cone boundary |
| Gravity override | `solver.h` | Scene component now drives prediction |
| Contact consistency fixes | `constraints.h`, `broadphase.h` | Static sphere material/spin, torus normal, capsule de-duplication |
| Followed sphere colliders | `update_followed_colliders` | Sphere/box/torus follow targets consistently |

| Scene factories split | `VehicleFactories.h`, `BasketballScene.h` | `makeVehicle` / `makeHoopFrame` out of core `factories.h` |

| Collision layer names | `components.h` | `kProjectile`, `kDeformable`, `kWorld` (was kBall/kNet) |



---



## 🟠 Open work — next priorities



### Partial: true rigid body (6-DOF)

**Current:** `rigid_body` = two particles + distance + hinge; `spin` on tip tracks orientation for display, not dynamics.



**Still wanted:** Inertia tensor, torque, angular integration tied to the whole assembly — or Bullet hybrid.



**Difficulty:** Hard (without duplicating Bullet).



---



### CCD polish (optional)

Basketball-critical CCD is in place. Remaining quality gaps:



| Gap | Impact |

|-----|--------|

| CCD for **dynamic capsule** bodies | Moving rods as first-class colliders |

| Segment CCD vs **planes / tori** | Strands vs floor / rim ring at extreme speed |

| Two-moving **capsule–capsule** CCD | Fast strand vs strand |



**Difficulty:** Medium (per row).



---



## 🟡 Important — examples & joints



### Joints — remainder after hinge + fixed + rigid rod

**Done:** `hinge_constraint` including cone limit, `fixed_constraint`, `rigid_body`, `makeRigidRod`, `makeHoopFrame`, basketball pole + hoop.



**Still TODO:**

- `ball_socket_constraint` — swing cone with limits

- Per-axis hinge limits (`angle_min` / `angle_max` on existing hinge)

- Ragdoll factory wiring for the above



**Difficulty:** Medium–Hard.



---



### Ragdoll joint angle limits

**Why:** Elbows/knees fold backward; only distance + cross-bracing today.



**Fix:** Limited `bend_constraint` or hinge limits on limb pairs in ragdoll factories (examples).



**Difficulty:** Medium.



---



### Self-collision — remaining gaps

**Done:** Cloth/rope particle repulsion; segment–segment capsule repulsion (Pass 4).



**Still TODO:**

- Segment CCD for self-contact at extreme speed

- Unified spatial broadphase for large scenes



**Difficulty:** Medium–Hard.



---



### Collision layers & masks

**Done:** `collision_filter` component (`layer` + `mask`) on any entity; checked in

`resolve_collisions` for statics, ball–net, and sphere–sphere pairs.



**Layers:** `collision::kDefault`, `kProjectile`, `kDeformable`, `kWorld` in `components.h`.



**example-basketball:** ball → world+net; net strands → ball+world (not net–net via layers);

hoop/board/floor/pole → world. Rope self-collision handles strand crossing.



---



## 🟢 Performance & quality of life



### Spatial broadphase

**Why:** `resolve_collisions` is O(particles × colliders + K²). Storm / large cloth stalls.



**What to add:** Uniform grid or BVH for dynamic spheres and optional cloth points.



**Difficulty:** Medium–Hard.



---



### Sleeping / inactive islands

**Why:** Settled balls and pinned cloth still integrate every substep.



**What to add:** Velocity threshold → temporary `inv_mass = 0`; wake on contact.



**Difficulty:** Medium.



---



### Capsule collider component (discrete + CCD)

**Done:** `capsule_collider` ECS component + `makeCapsuleCollider()`;

`solve_capsule_contact()` discrete pass; CCD via `gather_body_capsules()`;

wireframe debug draw; **example-basketball** pole uses one capsule (replaces two spheres).



**Still TODO:**

- Static capsule (fixed endpoints in world space, no particles)

- Analytic capsule sweep polish (vs sampled segments)



**Difficulty:** Low–Medium.



---



### example-basketball polish

| Item | Status |

|------|--------|

| CCD toggle in UI | Done |

| Substeps slider | Done |

| Drag-to-shoot + trajectory ghost | Done |

| Fixed hoop toggle | Done |

| NBA launch default + preset tuning | Done |

| Scoring (ball radius) | Done |

| Fixed timestep accumulator | Done |

| Rim torus physics + sustained roll friction | Done (sustained contact branch) |

| Score vs simulated rim | Done |

| Pole capsule vs two spheres | Done |

| Collision layers (ball / net / world) | Done |

| ofxBulletKit hybrid (Bullet ball + PBD net/rim) | Done |



**Difficulty:** Low (mostly UI).



---



## 🔵 Exploratory / future



- **Fluid / SPH** — XPBD pressure, density field

- **Breakable constraints** — snap when force threshold exceeded

- **Position-based motor** — target angle / angular velocity (servo)

- **Buoyancy** — water plane + submerged volume

- **Convex hull / mesh collider** — GJK/EPA for arbitrary static meshes

- **ofKitty app shell** — ECS-first `ofApp` lifecycle (engine on OF, not a fork of OF GL)

- **Bullet hybrid** — `ofxBulletKit` in `addons/ofxBullet`; example-basketball uses Bullet ball + PBD mirror for net/rim



---



## Examples



| App | Status |

|-----|--------|

| `example-basketball` | Hoop, pole, net, chaos presets |

| `example-car` | ofKitty Runtime + inspector; `makeVehicle`; multi-car world/chase cams |

| `example-cloth` | Cannon balls + cloth segment CCD + self-collision |



---



## Suggested implementation order



```

✅ Basketball-critical: spin, box XPBD, CCD (statics/torus/two-moving/followed),

   hinge + fixed, rigid rod, makeHoopFrame, torus rim, example-basketball constraints

✅ example-car: vehicle_body + makeVehicle (spine for Car-driven NO's)

✅ Collision layers (kProjectile / kDeformable / kWorld)

✅ Capsule collider discrete + basketball pole shaft

✅ example-basketball UI polish (CCD, drag-shoot, fixed hoop, NBA default)

✅ ofxBulletKit hybrid (ball in Bullet, net in PBD)

✅ Cloth segment capsules + self-collision (example-cloth)

✅ Net–board segment CCD (Pass 1a) + rope self-collision

✅ Analytic sphere–capsule CCD + capsule–box bracket/bisection

✅ Segment–segment self-collision (Pass 4)



Next (feel + scale):

  7 → Ragdoll limits + ball-socket joints

  8 → Spatial broadphase + sleeping

  9 → True 6-DOF rigid body OR deeper Bullet hybrid (if needed)

```



---



## File map (where to edit)



| Topic | Files |

|-------|--------|

| Components | `src/pbd/components.h` |

| Contact + constraint solvers | `src/pbd/constraints.h` |

| CCD | `src/pbd/ccd.h` |

| Collision passes | `src/pbd/broadphase.h` |

| Solver loop | `src/pbd/solver.h` |

| Factories | `src/pbd/factories.h` |

| Basketball scene | `example-basketball/src/BasketballScene.h`, `ofApp.cpp`, `HybridBall.h` |

| Car scene | `example-car/src/VehicleFactories.h` |

| Example helpers | `src/ofxPBDExampleCam.h`, `src/ofxPBDExampleDock.h` |

| Bullet ECS | `addons/ofxBullet/src/ofxBulletKit.h`, `src/ecs/` |


