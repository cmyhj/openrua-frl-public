"""Replay local supervised drill depths. No ROS clients or motion on import."""
if __package__:
    from . import nero_geometry as geo
else:
    import nero_geometry as geo

import json
import numpy as np
import runpy
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
POLICY = runpy.run_path(str(ROOT / ".agents/procedures/pick_place_block_face_up.py"))


def relative_change(samples, opened, settled, plane):
    """Compare cube heights above the same observed local surface."""
    if not plane:
        return None
    # Keep the original post-release absolute-height plausibility check.
    if POLICY["observed_top_change"](samples,opened,settled,plane["z_mm"]) is None:
        return None
    normalized = [(t,c,d, None if p is None else
                   [p[0],p[1],above_board(p,plane)+plane["z_mm"]])
                  for t,c,d,p in samples]
    return POLICY["observed_top_change"](normalized,opened,settled,plane["z_mm"])


def history(root, target, turn):
    paths = sorted(Path(root).glob(f"*-{target}/{turn}-depth.json"))
    changes = []
    for path in paths[-5:]:
        data = json.loads(path.read_text())
        # Legacy runs were diagnostic only, with no recorded geometry key.
        if data.get("setup") != "nero-125-262-33" or data.get("stereo_source") != geo.CONFIG["source"]:
            continue
        changes.append(relative_change(data["samples"], data["opened"],
                                       data["settled"], data.get("board_plane")))
    return changes


def local_board(depth, x_mm, y_mm):
    """Fit the visible board around the cube. Return base-frame mm or None."""
    import numpy as np
    if depth.shape != (480,640) or depth.dtype != np.uint16:
        return None
    v,u = np.mgrid[240:445:2,190:500:2]
    x,y,z = geo.points(depth,u,v).T
    dx,dy=x-x_mm,y-y_mm
    radius=np.hypot(dx,dy)
    use=(radius>42)&(radius<90)&(abs(z-geo.table_mm(x,y))<25)
    design=np.column_stack((dx,dy,np.ones(len(dx))))
    for limit in (7,4,3,None):
        if use.sum()<350:
            return None
        coeff=np.linalg.lstsq(design[use],z[use],rcond=None)[0]
        residual=np.abs(z-design@coeff)
        if limit is not None:
            use &= residual<limit
    sectors=np.floor((np.arctan2(dy[use],dx[use])+np.pi)*4/np.pi).astype(int)%8
    if (np.bincount(sectors,minlength=8)<20).any() or np.linalg.norm(coeff[:2])>.20:
        return None
    return dict(x_mm=float(x_mm),y_mm=float(y_mm),z_mm=float(coeff[2]),
                slopes=coeff[:2].tolist(),points=int(use.sum()),
                p90_mm=float(np.percentile(residual[use],90)))


def above_board(point, plane):
    """Vertical distance at the same XY, not a jaw clearance."""
    if plane is None or point is None:
        return None
    x,y,z=point
    a,b=plane["slopes"]
    return z-plane["z_mm"]-a*(x-plane["x_mm"])-b*(y-plane["y_mm"])


def board_upper(depth):
    """Raw local surface screening only. Reject missing cells and large tilt."""
    import numpy as np
    a,b = np.mgrid[240:450:2,170:510:2]
    x,y,z = geo.points(depth,b,a).T
    cells = []
    for xx in [-420,-370,-320,-270]:
        mask = (abs(x-xx)<25)&(abs(y+191)<65)&(abs(z-geo.table_mm(x,y))<18)
        if mask.sum()<100:
            return None
        cells.append(np.percentile(z[mask],[50,95]))
    if np.ptp(np.array(cells)[:,0])>4:
        return None
    return float(max(c[1] for c in cells))


def free_plane(node, wait, q, *, path=None, width=None, plane_mm=100, center_m=(-.366,-.191), probe=False):
    """Request-scoped collision object. No changes to the shared scene."""
    from moveit_msgs.srv import GetStateValidity
    from moveit_msgs.msg import AttachedCollisionObject,CollisionObject
    from shape_msgs.msg import SolidPrimitive
    from geometry_msgs.msg import Pose

    def contacts(q,w,z):
        req=GetStateValidity.Request()
        rs=req.robot_state
        rs.is_diff=True
        rs.joint_state.name=['joint'+str(i) for i in range(1,8)]+['gripper']
        rs.joint_state.position=list(map(float,q))+[float(w)]
        a=AttachedCollisionObject()
        a.link_name='base_link'
        o=a.object
        o.header.frame_id='base_link'
        o.id='local_table_probe'
        o.primitives=[SolidPrimitive(type=1,dimensions=[.32,.30,.060])]
        p=Pose()
        p.orientation.w=1.
        p.position.x,p.position.y=center_m
        p.position.z=z/1000-.03
        o.primitive_poses=[p]
        rs.attached_collision_objects=[a]
        res=wait(sv.call_async(req),2)
        return res.valid,set((k.contact_body_1,k.contact_body_2) for k in res.contacts)

    sv=node.create_client(GetStateValidity, '/check_state_validity')
    try:
        if not sv.wait_for_service(timeout_sec=1):
            return None
        if probe:
            return contacts(q,width,plane_mm)
        if path is not None:
            return all(contacts(p,width,plane_mm)[0] for p in path)
        valid, hits = contacts(q,.047,35)
        if valid or not any('local_table_probe' in pair for pair in hits):
            return None
        lo,hi=0,35
        while lo+1<hi:
            middle=(lo+hi)//2
            if all(contacts(q,w,middle)[0] for w in (.040,.047,.050,.056,.078)):
                lo=middle
            else:
                hi=middle
        return lo or None
    finally:
        node.destroy_client(sv)


if __name__ == "__main__":
    for path in sorted((ROOT/"logs/timelines").glob("*/*-depth.json")):
        row = json.loads(path.read_text())
        change = POLICY["observed_top_change"](row["samples"],row["opened"],row["settled"], (row.get("board_plane") or {}).get("z_mm",0))
        local = relative_change(row["samples"],row["opened"],row["settled"],row.get("board_plane"))
        print(path.parent.name, path.name, "raw_dz_mm",change,"relative_dz_mm",local,
              POLICY["learn_lowering"]([local]))


def planning_surfaces(depth, fit, destination):
    """Compare independent local depth at both XYs to the same calibrated plane."""
    if geo.CONFIG["table_planning"]["planning_source"] != "visual_plane":
        raise ValueError("unknown table source")
    result=[]
    for i,(x,y) in enumerate((fit[:2],destination)):
        expected=float(geo.table_mm(x,y))
        if not np.isfinite(expected) or (not i and not 38 <= fit[2]-expected <= 55):
            raise ValueError("cube height inconsistent with visual table")
        local=local_board(depth,x,y)
        result.append(dict(x_mm=float(x),y_mm=float(y),z_mm=expected,
                           slopes=(-geo.NORMAL[:2]/geo.NORMAL[2]).tolist(),
                           depth_fit=local, calibrated_mm=expected, planning_mm=expected,
                           residual_mm=None if local is None else local["z_mm"]-expected))
    return result
