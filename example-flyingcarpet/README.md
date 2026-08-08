# example-flyingcarpet

An Aladdin-style flying carpet built from ofxPBD cloth and rope.

- Soft cloth grid with wind billow, bank, and ripple
- Dense rope fringe (tassels) on both short ends
- Night sky with stars and moon over rooftop obstacles
- Chase camera that follows heading

## Controls

- `W/S` or `Up/Down`: accelerate and brake
- `A/D` or `Left/Right`: steer
- `Space` / `Shift`: rise / descend
- `R`: reset
- `P`: pause
- `V`: wireframe physics view

## Tuning

Use the ImGui panel for flight response, wind/roll, and cloth feel.
Higher stretch/bend compliance = softer, more drape. Reset after changing
tassel count, length, or cloth mass.
