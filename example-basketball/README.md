# example-basketball — Hoop Dreams

XPBD basketball sandbox: shoot from the camera, tune physics, score when the ball drops through the rim.

## Controls

| Input | Action |
|-------|--------|
| Drag + release left-click | Aim and shoot (drag distance = power) |
| Tap left-click | Shoot at default speed |
| Right-drag | Orbit camera |
| Middle-drag | Pan camera |
| `R` | Reset court |
| `C` | Clear balls |
| `B` | Rainbow balls |
| `X` | Chaos mode (oscillating gravity + wind) |
| `W` | Wireframe debug |
| Space | Pause / resume physics |

## Reality Scale presets

All presets are first-class — pick what feels fun:

- **NBA** — default on launch; Earth gravity, realistic ball, tighter net
- **Moon Shot** — low gravity
- **Pinball** — super-bouncy small ball
- **Zero G** — floating, loose nets
- **Psychedelic** — chaos + rainbow

## Tips

- **Fixed hoop** (on by default for NBA) keeps the rim steady while you shoot. Turn off to watch the pole and hoop sway on impact.
- **Free-throw camera** resets a good shooting view.
- **Substeps** and **CCD** help fast shots; NBA preset starts at 32 substeps with CCD on.

## Engine

Built on [ofxPBD](../) — torus rim collider, ball spin, net ropes, capsule pole, collision layers.

**Hybrid mode (NBA default):** [ofxBulletKit](../../ofxBullet/src/ofxBulletKit.h) drives the ball as a rigid body; a kinematic PBD mirror handles net and rim contact. Toggle **Bullet ball (hybrid)** in the Simulation panel, or use pure XPBD for chaos presets.

On **msys2**, install Bullet if the link step fails: `pacman -S mingw-w64-x86_64-bullet`

See [PHYSICS_TODO.md](../PHYSICS_TODO.md) for the roadmap.
