# Visual Tracking Manipulator 

This repo contains my full simulation for **Visual-Guided Tracking with Two Manipulators** in PyBullet.
- **Robot A (6-DoF KUKA iiwa)**: picks a cube and executes circle → Lissajous trajectories.
- **Robot B (7-DoF Franka Panda)**: tracks Robot A’s cube *purely from visual feedback* from a camera mounted on its end-effector, by mirroring the cube’s world coordinates about the central YZ reference plane.

## Highlights
- End-to-end, single-file demo: `src/main_simulation.py`
- **Locked baseline**: code matches the implementation we validated.
- **CSV Logs**: camera-detected cube position, mirrored target, EE pose, ground-truth cube pose, detection flag.
- **Plots saved** to `logs_outputs/`: XY, XZ, 3D path, error vs time, and Z over time.

## Requirements
```bash
python>=3.9
pybullet
numpy
opencv-python
matplotlib
```
Install:
```bash
pip install -r requirements.txt
```

## How to Run
```bash
python src/main_simulation.py
```
Outputs are written to `logs_outputs/`:
- `detection_log.csv`
- `trajectory_xy.png`, `trajectory_xz.png`, `trajectory_3d.png`
- `tracking_error.png`, `z_trajectory.png`

## What the code does
1. **Environment & Robots**: Loads a plane, two tables, KUKA iiwa at (-1, 0) and Franka at (+1, 0). A green cube is placed on A’s table edge.
2. **Robot A**: Grasp step (fixed constraint) → Circle trajectory (5s) → Lissajous trajectory.
3. **Camera (Robot B EE)**: Renders RGB + depth buffer from EE viewpoint.
4. **Detection**: HSV mask (green) → largest contour → pixel center.
5. **2D→3D**: Unprojects the pixel using the raw depth buffer and camera matrices (no external SLAM).
6. **Mirroring**: Mirror cube world X across the YZ plane (x' = -x).
7. **Control**: IK → joint position control with high force/velocity limits.
8. **Logging & Plots**: Saves synchronized cube/EE/camera/mirrored positions and plots tracking performance.

## Notes
- Joint limits are respected by PyBullet’s IK. We log joint states if you want to add limit checking.
- The visual fallback (using last good measurement) avoids discontinuities when the cube briefly blinks out of the mask.
- Everything runs in real-time GUI mode for quicker iteration.
