"""Shared NERO camera rays and tilted table, in base millimetres."""
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

CONFIG = json.loads((Path(__file__).resolve().parents[1]/"config/stereo.json").read_text())
CAM = CONFIG["base_cam_tf"]
ORIGIN = np.array(CAM["xyz_m"]) * 1000
ROT = Rotation.from_quat(CAM["xyzw"])
NORMAL = np.array(CONFIG["table"]["normal"])
CENTER = np.array(CONFIG["table"]["point_m"]) * 1000
if not np.isfinite([*CENTER, *NORMAL, *ORIGIN]).all() or NORMAL[2] < .95:
    raise ValueError("invalid stereo geometry")


def table_mm(x, y):
    # point_m already accounts for board thickness.
    return CENTER[2] - (NORMAL[0]*(x-CENTER[0])+NORMAL[1]*(y-CENTER[1]))/NORMAL[2]


def ray(u, v):
    u,v = np.broadcast_arrays(u,v)
    return ROT.apply(np.stack(((u-323.39)/479.44,(v-233.41)/480.15,np.ones_like(u)),axis=-1))


def points(depth, u, v):
    return ORIGIN + ray(u.ravel(), v.ravel()) * depth[v,u].reshape(-1,1)


def intersect(u,v,z):
    r = ray(u,v)
    if abs(r[2]) < .1 or (z-ORIGIN[2])/r[2] <= 0:
        raise ValueError("invalid intersection")
    return ORIGIN + r*((z-ORIGIN[2])/r[2])


def verify_live(node):
    import rclpy
    import tf2_ros
    import time
    buf = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buf, node)
    try:
        end = time.monotonic()+4
        for key,parent,child in [('base_cam_tf','base_link','base_color_optical_frame'),
                                 ('wrist_cam_tf','gripper_base','wrist_camera_optical_frame')]:
            while not buf.can_transform(parent,child,rclpy.time.Time()):
                if time.monotonic()>end:
                    raise RuntimeError(f"TF unavailable: {child}")
                rclpy.spin_once(node,timeout_sec=.05)
            tr=buf.lookup_transform(parent,child,rclpy.time.Time()).transform
            pos=np.array([getattr(tr.translation,k) for k in 'xyz'])
            rot=Rotation.from_quat([getattr(tr.rotation,k) for k in 'xyzw'])
            if (not np.allclose(pos,CONFIG[key]["xyz_m"],atol=1e-5)
                or (rot*Rotation.from_quat(CONFIG[key]["xyzw"]).inv()).magnitude()>1e-5):
                raise RuntimeError(f"TF mismatch: {child}")
    finally:
        listener.unregister()


def cube_top(u, v, side_mm=46.7):
    """Project an observed top pixel to the known yellow cube's top plane."""
    r = ray(u,v)
    if r @ NORMAL >= -.1:
        raise ValueError("view cannot intersect tabletop")
    return ORIGIN + r*((NORMAL @ (CENTER-ORIGIN)+side_mm)/(NORMAL @ r))


def edge_fit(corners):
    """Ordered top corners, last edge direction specified by face selection."""
    xy=np.array([cube_top(u,v) for u,v in corners])
    edges=np.roll(xy,-1,axis=0)-xy
    lengths=np.linalg.norm(edges,axis=1)
    if xy.shape!=(4,3) or not np.all((lengths>37)&(lengths<55)):
        raise ValueError("check cube corners")
    angles=np.rad2deg(np.arctan2(edges[:,1],edges[:,0]))
    deviations=(angles-angles[0]+45)%90-45
    if np.max(abs(deviations))>9:
        raise ValueError("inconsistent top edges")
    return (*xy.mean(axis=0).tolist(),float(angles[0]+np.mean(deviations)))


def silhouette_fit(image, side_mm=46.7):
    """Estimate cube position and orientation modulo 90 degrees in the board ROI."""
    import cv2
    from scipy.optimize import least_squares
    mask=cv2.inRange(cv2.cvtColor(image,cv2.COLOR_BGR2HSV),(14,110,100),(40,255,255))
    contours=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
    candidates=[]
    for c in contours:
        x,y,w,h=cv2.boundingRect(c)
        if 240<x<380 and 245<y<335 and 37<w<69 and 42<h<76 and cv2.contourArea(c)>1100:
            candidates.append(c)
    if len(candidates)!=1:
        raise ValueError("need a single unobstructed yellow cube")
    hull=cv2.convexHull(candidates[0]).reshape(-1,2)
    x,y,w,h=cv2.boundingRect(hull)
    center=cube_top(x+w/2,y+17,side_mm)
    phi=np.linspace(.85*np.pi,2.15*np.pi,32)
    directions=np.stack([np.cos(phi),np.sin(phi)])
    observed=(hull@directions).max(axis=0)
    offsets=np.array([[i,j] for i in [-1,1] for j in [-1,1]])*side_mm/2
    def err(p):
        a,b,angle=p
        c,s=np.cos(angle),np.sin(angle)
        xy=offsets@np.array([[c,s],[-s,c]])+[a,b]
        base=np.column_stack((xy,table_mm(*xy.T)))
        xyz=np.vstack((base,base+NORMAL*side_mm))
        q=ROT.inv().apply(xyz-ORIGIN)
        uv=q[:,:2]/q[:,2:]*[479.44,480.15]+[323.39,233.41]
        return (uv@directions).max(axis=0)-observed
    seeds=[[center[0],center[1],a] for a in np.arange(0,np.pi/2,.08)]
    p=least_squares(err,min(seeds,key=lambda z:np.linalg.norm(err(z)))).x
    if np.sqrt(np.mean(err(p)**2))>2.5 or max(abs(err(p)))>5:
        raise ValueError("inconsistent cube silhouette")
    a,b,angle=p
    yaw=np.degrees(angle)%90
    return (float(a),float(b),float(table_mm(a,b)+side_mm),float(yaw))
