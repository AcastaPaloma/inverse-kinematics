# Inverse kinematics, drawn

Served at [kuant.space/inverse-kinematics](https://www.kuant.space/inverse-kinematics/). The right panel is
`assets/visuals.svg`, the Excalidraw export with a few corrections made directly in the SVG (the λ² in the derivative
line, two labels in 2c, the 0 to 4095 encoder range, and the y axes, which now follow the right-hand rule like
`kinematics.py`). Carry those over to the Excalidraw file before exporting it again. The left panel is an SO-101 that acts out the highlighted part.
The portfolio copies this folder from `main` on every build.

```bash
python3 -m http.server 8162 --directory writeup
```

| File | What it holds |
|---|---|
| `kin.mjs` | `robot.py` and `kinematics.py` in JavaScript, plus the Jacobian, damped least squares and the loop from the drawing |
| `beats.js` | One entry per part of the drawing: what lights up (in drawing units), the camera shot, the pose and the ink over time |
| `stage.js` | The arm, the paper floor, the camera, and orbit / pan / zoom |
| `ink.mjs` | Hand-drawn strokes projected from 3D, in the Excalidraw colours |
| `main.js` | The clock, the spotlight, and moving around the drawing |

**A new export.** Replace `assets/visuals.svg`. If its size or layout changed, update `DRAWING` and the `view` / `holes`
boxes in `beats.js`.

**Where the ink sits on the real arm.** `kinematics.py` puts J1 at the same height as J0. On the robot J1 is 54.6 mm
higher, so the skeleton is drawn from J1's height down. That slides J0 along its own axis, so every Jacobian column is
unchanged. `SIGN` and `ZERO` in `stage.js` turn the drawing's angles into servo angles.

The SO-101 meshes come from MuJoCo Menagerie (Apache-2.0, see `assets/so101/LICENSE`). three.js r169 is MIT.
