import pybullet as p
import pybullet_data
import time, math, numpy as np, cv2, os, csv
import matplotlib.pyplot as plt

# ----------------------- utilities -----------------------
def normalize(v, eps=1e-9):
    n = np.linalg.norm(v)
    if n < eps:
        return np.array([0.0, 0.0, 0.0])
    return v / n

# ----------------------- setup -----------------------
if p.isConnected():
    p.disconnect()

cid = p.connect(p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath())
p.resetSimulation()
p.setGravity(0,0,-9.81)

# Ground and tables
p.loadURDF("plane.urdf")
p.loadURDF("table/table.urdf", [-1.0, 0, 0])   # Robot A's table
p.loadURDF("table/table.urdf", [ 1.0, 0, 0])   # Robot B's table
h = 0.62  # table height

# Robots
robotA = p.loadURDF("kuka_iiwa/model.urdf", [-1.0, 0, h], useFixedBase=True)   # 6DOF
robotB = p.loadURDF("franka_panda/panda.urdf", [1.0, 0, h],
                    p.getQuaternionFromEuler([0,0,math.pi]), useFixedBase=True)

# Cube (spawn at edge of Robot A's table)
cube_pos = [-1.0 + 0.3, 0.0, h + 0.05]
cube_vis = p.createVisualShape(p.GEOM_BOX, halfExtents=[0.03]*3, rgbaColor=[0,1,0,1])  # Green cube
cube_col = p.createCollisionShape(p.GEOM_BOX, halfExtents=[0.03]*3)
cube = p.createMultiBody(baseMass=0.2,
                         baseCollisionShapeIndex=cube_col,
                         baseVisualShapeIndex=cube_vis,
                         basePosition=cube_pos)

# Reference plane
plane_vis = p.createVisualShape(p.GEOM_BOX,
                                halfExtents=[0.01, 1.2, 0.6],
                                rgbaColor=[0,0,1,0.2])
plane = p.createMultiBody(baseMass=0,
                          baseVisualShapeIndex=plane_vis,
                          basePosition=[0,0,h+0.6])

# Joints
eeA, eeB = 6, 11
jA = [j for j in range(p.getNumJoints(robotA)) if p.getJointInfo(robotA,j)[2] in (0,1)]
jB = [j for j in range(p.getNumJoints(robotB)) if p.getJointInfo(robotB,j)[2] in (0,1)]

# ---- Robot A trajectories ----
CENTER_A = [-0.7, 0.0, h+0.7]
def compute_traj_circle(t):
    radius = 0.2
    return [CENTER_A[0],
            CENTER_A[1] + radius*math.cos(2*t),
            CENTER_A[2] + radius*math.sin(2*t)]

def compute_traj_lissajous(t):
    return [CENTER_A[0],
            CENTER_A[1] + 0.25*math.sin(3*t),
            CENTER_A[2] + 0.25*math.sin(4*t)]

# ---- EE Camera ----
def camera_from_ee(robot, ee, width=320, height=240):
    ls = p.getLinkState(robot, ee)
    ee_pos, ee_orn = ls[0], ls[1]
    cam_offset = [0, 0, 0.15]
    cam_pos, cam_orn = p.multiplyTransforms(ee_pos, ee_orn, cam_offset, [0,0,0,1])
    target = [-1.0, 0, h+0.5]
    up = [0,0,1]
    view = p.computeViewMatrix(cam_pos, target, up)
    proj = p.computeProjectionMatrixFOV(90, width/height, 0.01, 5)
    img = p.getCameraImage(width,height,view,proj,renderer=p.ER_BULLET_HARDWARE_OPENGL)
    rgb = np.reshape(img[2],(height,width,4)).astype(np.uint8)[:,:,:3]
    depth_raw = np.reshape(img[3],(height,width))
    return rgb, depth_raw, view, proj

def detect_cube(rgb):
    hsv=cv2.cvtColor(rgb,cv2.COLOR_BGR2HSV)
    mask=cv2.inRange(hsv,np.array([40,50,50]),np.array([80,255,255]))
    cnts,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)
    if len(cnts)==0: return None, None
    c=max(cnts,key=cv2.contourArea)
    x,y,w,h=cv2.boundingRect(c)
    return (x+w//2,y+h//2), mask

def pixel_to_world(cx,cy,depth_raw,view,proj,w,h):
    cx = int(cx); cy = int(cy)
    d_raw = float(depth_raw[cy, cx])
    if d_raw >= 0.9999 or d_raw <= 1e-6:
        return None
    proj_m = np.array(proj).reshape((4,4),order='F')
    view_m = np.array(view).reshape((4,4),order='F')
    inv = np.linalg.inv(proj_m @ view_m)
    ndc_x = (2.0 * cx) / float(w) - 1.0
    ndc_y = 1.0 - (2.0 * cy) / float(h)
    ndc_z = 2.0 * d_raw - 1.0
    pt = np.array([ndc_x, ndc_y, ndc_z, 1.0])
    wp = inv @ pt
    if abs(wp[3]) < 1e-8:
        return None
    wp /= wp[3]
    return wp[:3]

# ----------------------- main simulation -----------------------
dt=1/240
sim_t=0
grasped=False
last_meas=None

cube_log=[]
eeB_log=[]
time_log=[]
det_log=[]
cam_log=[]
mirr_log=[]

while sim_t < 15:
    # --- Robot A ---
    if sim_t < 2.0:
        targetA=[cube_pos[0], cube_pos[1], h+0.3]
        ornA=p.getQuaternionFromEuler([0,math.pi/2,0])
    elif sim_t < 3.0:
        targetA=[cube_pos[0], cube_pos[1], h+0.05]
        ornA=p.getQuaternionFromEuler([0,math.pi/2,0])
        if not grasped:
            p.createConstraint(robotA,eeA,cube,-1,p.JOINT_FIXED,[0,0,0],[0,0,0],[0,0,0])
            grasped=True
    elif sim_t < 8.0:
        targetA=compute_traj_circle(sim_t-3.0)
        ornA=p.getQuaternionFromEuler([0,math.pi/2,0])
    else:
        targetA=compute_traj_lissajous(sim_t-8.0)
        ornA=p.getQuaternionFromEuler([0,math.pi/2,0])

    ikA=p.calculateInverseKinematics(robotA,eeA,targetA,
                                     targetOrientation=ornA,
                                     maxNumIterations=200,
                                     residualThreshold=1e-4)
    for idx,j in enumerate(jA):
        if idx<len(ikA):
            p.setJointMotorControl2(robotA,j,p.POSITION_CONTROL,
                                    ikA[idx],force=10000,maxVelocity=30.0)

    # --- Robot B ---
    if grasped:
        rgb,depth,view,proj=camera_from_ee(robotB,eeB)
        det,mask=detect_cube(rgb)
        detected_flag=0
        if det is not None:
            cx,cy=det
            meas=pixel_to_world(cx,cy,depth,view,proj,320,240)
            if meas is not None:
                last_meas=meas
                detected_flag=1
        else:
            meas=last_meas

        if meas is not None:
            cube_pos_world, _ = p.getBasePositionAndOrientation(cube)
            mirrored=np.array(meas,dtype=float)
            mirrored[0] = -mirrored[0]
            safe_target=mirrored

            ikB=p.calculateInverseKinematics(robotB,eeB,list(safe_target),
                                             maxNumIterations=200)
            for idx,j in enumerate(jB):
                if idx<len(ikB):
                    p.setJointMotorControl2(robotB,j,p.POSITION_CONTROL,
                                            ikB[idx],force=40000,maxVelocity=60.0)

            cube_log.append(cube_pos_world)
            eeB_pos = p.getLinkState(robotB,eeB)[0]
            eeB_log.append(eeB_pos)
            time_log.append(sim_t)
            det_log.append(detected_flag)
            cam_log.append(meas)
            mirr_log.append(safe_target)

    p.stepSimulation()
    sim_t+=dt
    time.sleep(dt)

p.disconnect()

# ----------------------- save logs -----------------------
out_dir="logs_outputs"
os.makedirs(out_dir,exist_ok=True)
csv_path=os.path.join(out_dir,"detection_log.csv")
with open(csv_path,"w",newline="") as f:
    writer=csv.writer(f)
    writer.writerow(["time","cube_x","cube_y","cube_z",
                     "cam_x","cam_y","cam_z",
                     "mirr_x","mirr_y","mirr_z",
                     "eeB_x","eeB_y","eeB_z",
                     "detected"])
    for t,c,cm,mi,e,d in zip(time_log,cube_log,cam_log,mirr_log,eeB_log,det_log):
        writer.writerow([t,c[0],c[1],c[2],
                         cm[0],cm[1],cm[2],
                         mi[0],mi[1],mi[2],
                         e[0],e[1],e[2],d])

print(f"[✔] Logs saved to {csv_path}")

# ----------------------- plots -----------------------
cube_log=np.array(cube_log)
eeB_log=np.array(eeB_log)
time_log=np.array(time_log)
errors=np.linalg.norm(cube_log-eeB_log,axis=1)

# XY
plt.figure()
plt.plot(cube_log[:,0],cube_log[:,1],label="Cube")
plt.plot(eeB_log[:,0],eeB_log[:,1],label="EE")
plt.xlabel("X"); plt.ylabel("Y"); plt.legend(); plt.title("XY Trajectory")
plt.savefig(os.path.join(out_dir,"trajectory_xy.png"))

# XZ
plt.figure()
plt.plot(cube_log[:,0],cube_log[:,2],label="Cube")
plt.plot(eeB_log[:,0],eeB_log[:,2],label="EE")
plt.xlabel("X"); plt.ylabel("Z"); plt.legend(); plt.title("XZ Trajectory")
plt.savefig(os.path.join(out_dir,"trajectory_xz.png"))

# 3D
fig=plt.figure()
ax=fig.add_subplot(111,projection='3d')
ax.plot(cube_log[:,0],cube_log[:,1],cube_log[:,2],label="Cube")
ax.plot(eeB_log[:,0],eeB_log[:,1],eeB_log[:,2],label="EE")
ax.set_xlabel("X"); ax.set_ylabel("Y"); ax.set_zlabel("Z")
ax.legend(); ax.set_title("3D Trajectory")
plt.savefig(os.path.join(out_dir,"trajectory_3d.png"))

# Error
plt.figure()
plt.plot(time_log,errors,label="Tracking Error")
plt.xlabel("Time (s)"); plt.ylabel("Error (m)"); plt.legend()
plt.title("Tracking Error Over Time")
plt.savefig(os.path.join(out_dir,"tracking_error.png"))

# Z trajectory
plt.figure()
plt.plot(time_log,cube_log[:,2],label="Cube Z")
plt.plot(time_log,eeB_log[:,2],label="EE Z")
plt.xlabel("Time (s)"); plt.ylabel("Z (m)")
plt.legend(); plt.title("Z Trajectory Over Time")
plt.savefig(os.path.join(out_dir,"z_trajectory.png"))

plt.show()
print(f"[✔] Plots saved to {out_dir}")
