# Visual Tracking Pipeline — Flowchart (Mermaid)

```mermaid
flowchart TD
    A[Start Simulation] --> B[Load plane, tables, robots, cube]
    B --> C[Mount camera on Robot B EE]
    C --> D[Pregrasp & Grasp cube with Robot A]
    D --> E[Robot A: Circle then Lissajous trajectory]
    E --> F[Render RGB + depth from camera]
    F --> G[HSV threshold (green) + contour]
    G --> H{Detected?}
    H -- Yes --> I[pixel_to_world(cx,cy,depth,view,proj)]
    H -- No --> J[Use last_meas (fallback, ms only)]
    I --> K[Mirror across YZ: x'=-x]
    J --> K
    K --> L[IK (Franka) → joint targets]
    L --> M[Set joint motors]
    M --> N[Log cube/EE/camera/mirrored/detected]
    N --> F
```
