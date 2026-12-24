"""Offline calibration from simultaneous base/wrist images and measured FK."""
import json
from pathlib import Path
import sys
import cv2
import numpy as np
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
import calibrate_base_camera_extrinsics as cal

def pose(image,k,d):
    gray=cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
    size,c=cal.detect_board(gray)
    if not size:
        raise ValueError("incomplete board")
    if size==(8,11):
        c=c.reshape(11,8,2).transpose(1,0,2)
    a=c.reshape(8,11,2)
    if np.linalg.det([a[0,-1]-a[0,0],a[-1,0]-a[0,0]])<0:
        a=a[::-1]
    result=max(cal.pnp_with_polarity(gray,a.reshape(-1,2).copy(),11,8,k,d,.03),
               key=lambda v:v["polarity_score"])
    if result["rms"]>0.6 or result["polarity_score"]<25:
        raise ValueError("ambiguous board")
    return result

def pack(m):
    return np.r_[Rotation.from_matrix(m[:3,:3]).as_rotvec(),m[:3,3]]

def matrix(x):
    m=np.eye(4)
    m[:3,:3]=Rotation.from_rotvec(x[:3]).as_matrix()
    m[:3,3]=x[3:]
    return m

def run(root):
    obj=cal.make_object_points(11,8,.03)
    data=[]
    for f in sorted(root.glob('*-*.npz')):
        with np.load(f) as z:
            a=pose(z["base"],z["kb"],z["db"])
            b=pose(z["wrist"],z["kw"],z["dw"])
            data.append((f.stem.split('-')[0],z["grip"],a,b))
            hand=z['hand']
            kw,dw=z["kw"],z["dw"]
    ids=sorted(set(r[0] for r in data))
    if len(ids)<5:
        raise ValueError('need at least five different views')
    def errors(x,rows):
        h,t=matrix(x[:6]),matrix(x[6:])
        residual=[]
        for _,g,_,b in rows:
            m=np.linalg.inv(g@h)@t
            uv=cv2.projectPoints(obj,cv2.Rodrigues(m[:3,:3])[0],m[:3,3],kw,dw)[0]
            residual.append(uv.reshape(-1,2)-b['corners'])
        return np.array(residual)
    initial=np.r_[pack(hand),pack(data[0][1]@hand@data[0][3]['T'])]
    def fit(rows):
        return least_squares(lambda x:errors(x,rows).ravel(),initial,loss='soft_l1').x
    x=fit(data)
    h,t=matrix(x[:6]),matrix(x[6:])
    a=matrix(np.mean([pack(row[2]['T']) for row in data],axis=0))
    fixed=t@np.linalg.inv(a)
    def rms(e):
        return float(np.sqrt(np.mean(np.sum(e**2,axis=-1))))
    def table(t):
        normal=-t[:3,2]
        point=t[:3,3]-.005*normal
        return dict(normal=normal.tolist(),point_m=point.tolist(),
                    tilt_deg=float(np.degrees(np.arccos(normal[2]))))
    holdout=[]
    validation=[]
    def mm_residual(h,t,rows):
        delta=np.array([(g@h@b['T'])[:3,3]-t[:3,3] for _,g,_,b in rows])
        return float(1000*np.sqrt(np.mean(np.sum(delta**2,axis=1))))

    for key in ids:
        test=fit([r for r in data if r[0]!=key])
        train=[r for r in data if r[0]!=key]
        test_rows=[r for r in data if r[0]==key]
        anchored=np.eye(4)
        anchored[:3,3]=np.median([(g@hand@b["T"])[:3,3] for _,g,_,b in train],axis=0)
        validation.append([mm_residual(matrix(test[:6]),matrix(test[6:]),test_rows),
                           mm_residual(hand,anchored,test_rows)])
        holdout.append([key,rms(errors(test,[r for r in data if r[0]==key])),table(matrix(test[6:]))['point_m'][2]])
    subsets=[fit([r for r in data if int(r[0])%2==parity]) for parity in (0,1)]
    heights=[table(matrix(v[6:]))["point_m"][2]*1000 for v in subsets]
    out=dict(holdout_center_rms_mm_joint_prior=np.sqrt(np.mean(np.square(validation),axis=0)).tolist(),
        subset_heights_mm=heights,pairs=len(data),square_m=.03,thickness_m=.005,table=table(t),
        base_from_board=t.tolist(),base_from_fixed=fixed.tolist(),
        gripper_from_wrist=h.tolist(),original_hand=hand.tolist(),
        wrist_joint_rms_px=rms(errors(x,data)),holdout_view_rms_px_center_z_m=holdout,
        mean_pnp_rms_px=np.mean([[r[2]['rms'],r[3]['rms']] for r in data],axis=0).tolist(),
        fixed_from_wrist_by_view={key:(next(r[2]['T']@np.linalg.inv(r[3]['T']) for r in data if r[0]==key)).tolist() for key in ids})
    # Follow the supplied base calibration protocol. The unanchored hand-eye
    # optimization is a cross-check only, not an update to the wrist mount.
    boards=np.array([g@hand@b["T"] for _,g,a0,b in data])
    cams=np.array([u@np.linalg.inv(r[2]["T"]) for u,r in zip(boards,data)])
    med=np.median(cams[:,:3,3],axis=0)
    distances=np.linalg.norm(cams[:,:3,3]-med,axis=1)
    primary=cams[distances.argmin()].copy()
    primary[:3,3]=med
    plane=table(primary@a)
    z=np.array([table(u)["point_m"][2] for u in boards])
    rel={}
    for key in ids:
        rows=[r for r in data if r[0]==key]
        poses=[r[2]["T"]@np.linalg.inv(r[3]["T"]) for r in rows]
        mean=np.eye(4)
        mean[:3,:3]=Rotation.from_matrix(np.array(poses)[:,:3,:3]).mean().as_matrix()
        mean[:3,3]=np.median(np.array(poses)[:,:3,3],axis=0)
        rel[key]=dict(fixed_from_wrist=mean.tolist(),base_from_gripper=rows[-1][1].tolist())
    result=dict(method="fixed measured hand-eye, median translation per project script",
        transforms="target_from_source, metres, optical camera frames",applied_to_driver=False,
        pairs=len(data),square_m=.03,thickness_m=.005,table=plane,
        center_z_median_m=float(np.median(z)),center_z_range_m=[float(z.min()),float(z.max())],
        base_from_fixed=primary.tolist(),gripper_from_wrist=hand.tolist(),
        max_camera_translation_spread_mm=float(distances.max()*1000),
        mean_pnp_rms_px=out["mean_pnp_rms_px"],views=rel,
        alternative_fit_diagnostic_only=out)
    (root/'calibration.json').write_text(json.dumps(result,indent=2))
    print({k:v for k,v in result.items() if k not in ("views","alternative_fit_diagnostic_only","gripper_from_wrist")})
    joint=dict(out,applied_to_driver=False,method="joint hand-eye and board fit",
               transforms=result["transforms"],views=rel)
    (root/"joint.json").write_text(json.dumps(joint,indent=2))
    print(out['table'],out['mean_pnp_rms_px'],out['wrist_joint_rms_px'],holdout,h,fixed)

if __name__=='__main__':
    run(Path(sys.argv[1]))
