# Visual-Guided Tracking with Two Manipulators — Technical Report

**Author:** Saravan Sakthivel  
**Task:** Object picking and visual-guided tracking in simulation

## 1. Introduction
I implemented the assignment exactly as stated: **Robot A** picks a cube from its table, then follows pre-defined motions (circle, then Lissajous). **Robot B** faces Robot A and **tracks the cube only from visual feedback** captured by a camera mounted on Robot B’s end-effector. The setup is symmetric about a central reference plane, enabling simple **mirroring** (x' = −x) to define Robot B’s tracking target.

## 2. Method Overview
- **Environment:** Two tables at x = −1.0 (Robot A) and x = +1.0 (Robot B), table height h ≈ 0.62 m.
- **Robots:** KUKA iiwa (A, 6-DoF), Franka Panda (B, 7-DoF). Both are fixed-base.
- **Object:** 6 cm cube (green) — distinctive HSV range for robust detection.
- **Camera:** Mounted at B’s end-effector; we render RGB + raw depth from PyBullet.
- **Tracking pipeline:**  
  1) HSV threshold → largest contour → pixel center (cx, cy)  
  2) **Unproject** (cx, cy, depth) to world XYZ via inverse(projection * view)  
  3) Mirror across YZ: x' = −x (y,z unchanged)  
  4) IK → joint targets (position control).  
  5) **Fallback:** if a frame misses detection, use last good measurement (millisecond scale only).

## 3. Key Calculations: 2D → 3D with Depth
PyBullet returns a raw depth buffer `d_raw ∈ [0, 1]`. We convert the pixel (cx, cy, d_raw) to **NDC** and back-project using the inverse camera matrix:
- NDC:  
  `x_ndc = 2*cx/W − 1`, `y_ndc = 1 − 2*cy/H`, `z_ndc = 2*d_raw − 1`  
- Homogeneous: `p_ndc = [x_ndc, y_ndc, z_ndc, 1]^T`  
- World: `p_world = inv(Proj * View) * p_ndc`; then divide by `w`.

Implementation is in `pixel_to_world(...)` — fully custom using NumPy.

## 4. Code Breakdown (Pseudo-code)
**Step 0 — Environment**
```
connect GUI; gravity
load plane + two tables
spawn KUKA A at (-1,0,h); Franka B at (+1,0,h) rotated 180°
spawn green cube on A’s table edge
spawn transparent reference plane between robots
collect A/B joint indices; define EE link ids
```

**Step 1 — Grasp + Alignment**
```
t < 2s: A moves above cube (pregrasp)
2s ≤ t < 3s: A lowers to cube → create fixed constraint (grasp)
B’s camera is mounted on EE; initial pose faces A’s table
```

**Step 2 — Robot A Motion**
```
3s ≤ t < 8s: A follows circle trajectory (YZ plane about center)
t ≥ 8s: A follows Lissajous (sin-based in Y/Z)
IK on every step → set joint position targets (high force/velocity)
```

**Step 3 — Visual-only Tracking (Robot B)**
```
for each frame:
    rgb, depth, view, proj = render from B’s EE camera
    cx,cy = detect green mask center (HSV)
    meas = pixel_to_world(cx,cy, depth, view, proj)
    if meas None: meas = last_meas  # fallback for missed frame
    mirrored = [ -meas.x, meas.y, meas.z ]
    q = IK(Franka, EE=11, target=mirrored)
    set joint motors (position control)
    log {cube_world, camera_meas, mirrored, EE pose, detected_flag}
```

**Momentary Fallback (ms only).** The detection occasionally drops for 1–4 ms; we use `last_meas` to keep motion continuous. The CSV contains `detected` flags to verify exact timestamps.

## 5. Results & Plots
We save:
- `trajectory_xy.png` and `trajectory_xz.png`: EE path closely overlays the cube path.
- `trajectory_3d.png`: spatial agreement.
- `tracking_error.png`: error typically low with small spikes when the object is near depth extremes.
- `z_trajectory.png`: vertical motion match.

## 6. Deliverables
- **Code**: `src/main_simulation.py` (clean, commented).
- **Plots & CSV**: in `logs_outputs/` after running.
- **This Report** and **Flowchart** under `docs/`.

## 7. Conclusion
This solution fulfills the assignment **purely via visual feedback** for Robot B, using a minimal, robust pipeline. The symmetric workspace allows simple mirroring, the depth unprojection yields world coordinates without fiducials, and the brief fallback ensures continuity without compromising the “visual-only” requirement.
