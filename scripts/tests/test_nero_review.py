"""Offline checks. Do not import the ROS motion client."""

import runpy
import unittest
from pathlib import Path
import numpy as np
from scripts.nero_review import lift_evidence

policy = runpy.run_path(
    str(
        Path(__file__).resolve().parents[2]
        / ".agents/procedures/pick_place_block_face_up.py"
    )
)
action = policy["grip_review_action"]


def scene(y):
    base = np.full((480, 640, 3), 95, np.uint8)
    wrist = base.copy()
    base[y : y + 42, 326:372] = (10, 184, 227)
    wrist[290:430, 242:397] = (10, 184, 227)
    wrist[310:357, 285:333] = 15
    return base, wrist


class TestReview(unittest.TestCase):
    def test_window(self):
        check = policy["grasp_window"]
        pts = [(i/20, .047) for i in range(11)]
        self.assertEqual(check(pts, 0, .51), pts)
        for seq in (pts[:8], pts[3:], pts[:4]+pts[6:], pts+[(.51,.045)]):
            self.assertFalse(check(seq, 0, .51))
        self.assertFalse(check(pts, .3, .51))

    def test_match(self):
        ev = lift_evidence(scene(290), scene(232), scene(290)[0])
        self.assertEqual(action(0.0471, 0.047, 8, ev), "confirmed")
        self.assertEqual(action(0.0471, 0.044, 8, ev), "review")
        self.assertEqual(action(0.0471, 0.047, 13, ev), "review")
        self.assertEqual(action(0.0471, 0.012, 8, ev), "stop")

    def test_overhead_reference(self):
        prior, post = scene(290), scene(232)
        self.assertEqual(
            action(0.047, 0.047, 6, lift_evidence(prior, post, None)), "review"
        )
        post[0][126:160, 314:370] = (180, 35, 110)
        self.assertEqual(
            action(0.047, 0.047, 6, lift_evidence(prior, post, prior[0])), "review"
        )

    def test_changes(self):
        for failure in ("stationary", "occluded", "shift", "intrusion", "second block"):
            with self.subTest(failure):
                base, wrist = scene(290 if failure == "stationary" else 232)
                if failure == "occluded":
                    wrist[:] = 0
                if failure == "shift":
                    wrist = np.roll(wrist, 32, axis=1)
                if failure == "intrusion":
                    base[200:260, 152:210] = 220
                if failure == "second block":
                    base[328:362, 290:333] = (10, 184, 227)
                self.assertEqual(
                    action(
                        0.047,
                        0.047,
                        6,
                        lift_evidence(scene(290), (base, wrist), scene(290)[0]),
                    ),
                    "review",
                )


class ReleaseDepth(unittest.TestCase):
    def test_delta(self):
        delta=policy["release_delta"]
        a=[[-380,-175,62]]*4
        b=[[-379,-177,51]]*4
        self.assertEqual(delta(a,b),[1,-2,-11])
        for invalid in ([],[None]*5,b+[[0,0,50]],a):
            self.assertIsNone(delta(a,invalid))

    def test_depth(self):
        from scripts.nero_review import release_top
        from scripts import nero_geometry as geo
        img=np.zeros((480,640,3),np.uint8)
        img[290:351,325:378]=(10,184,227)
        depth=np.zeros(img.shape[:2],np.uint16)
        self.assertIsNone(release_top(img,depth))
        a,b=np.mgrid[290:351,325:378]
        rays=geo.ray(b.ravel(),a.ravel())
        depth[a,b]=np.rint((32-geo.ORIGIN[2])/rays[:,2]).reshape(a.shape)
        self.assertAlmostEqual(release_top(img,depth)[2],32,delta=.6)


class Boundary(unittest.TestCase):
    def test_seed(self):
        fn=policy["boundary_regrasp"]
        a=[(-385,-172,51,-42)]*4
        self.assertEqual(len(fn(a)),7)
        for b in (a[:2],a[:3]+[(-385,-172,51,-45)],a[:3]+[(-381,-172,51,-42)]):
            self.assertIsNone(fn(b))

    def test_vertical(self):
        fn=policy["observed_top_change"]
        samples=[(t,0,0,[0,0,65 if t<3 else 51]) for t in range(1,8)]
        self.assertIsNone(fn(samples,3,4))
        self.assertEqual(fn([(0.5,0,0,[0,0,65])]+samples,3,4),-14)


class Lowering(unittest.TestCase):
    def test_bounds(self):
        fn = policy["learn_lowering"]
        samples = [-14.47, -15, -14]
        self.assertEqual(fn(samples, 10, 5)["trial_mm"], 2)
        self.assertEqual(fn(samples, 10, 4)["trial_mm"], 3)
        self.assertEqual(fn(samples, 20, 4)["trial_mm"], 11)
        self.assertEqual(fn([-14.47])["target_mm"], 11)
        self.assertIsNone(fn([])["target_mm"])
        for group in (samples[:1], samples+[None], [-2]*3, [-12,-20,-12]):
            self.assertEqual(fn(group, 10, 5)["trial_mm"], 0)
        for upper in (None, float("nan"), 7, 12):
            self.assertEqual(fn(samples, 10, upper)["trial_mm"], 0)

    def test_missing_board(self):
        from scripts.nero_lowering import board_upper
        self.assertIsNone(board_upper(np.zeros((480,640))))


class LocalSurface(unittest.TestCase):
    def test_relative(self):
        from scripts.nero_lowering import relative_change, local_board
        plane = dict(x_mm=-385,y_mm=-172,z_mm=8.7,slopes=[-.1,0],
                     points=500,p90_mm=1.4)
        check = policy["measured_table_mm"]
        self.assertEqual(check(plane,(-385,-172,51,-42)),8.7)
        for bad in (None, dict(plane,z_mm=23), dict(plane,p90_mm=5)):
            with self.assertRaises(ValueError):
                check(bad,(-385,-172,51,-42))
        points = [(t,0,0,[-385,-172,65] if t<3 else [-375,-172,50])
                  for t in (.5,1,2,5,6,7)]
        self.assertEqual(relative_change(points,3,4,plane),-14)
        self.assertIsNone(relative_change(points,3,4,None))
        self.assertIsNone(local_board(np.zeros((480,640),np.uint16),-385,-172))


class StereoPlanning(unittest.TestCase):
    def test_tilted_board(self):
        from scripts import nero_geometry as geo, nero_lowering as low
        x,y,z=geo.CENTER
        self.assertAlmostEqual(geo.table_mm(x,y),z)
        rows,cols=np.mgrid[0:480,0:640]
        rays=geo.ray(cols.ravel(),rows.ravel())
        depth=((geo.CENTER-geo.ORIGIN) @ geo.NORMAL)/(rays @ geo.NORMAL)
        depth=np.rint(depth.reshape(rows.shape)).astype(np.uint16)
        fit=(-385,-172,round(geo.table_mm(-385,-172)+47),-30)
        src,dst=low.planning_surfaces(depth,fit,(-366,-191))
        self.assertAlmostEqual(src['z_mm'],geo.table_mm(*fit[:2]),delta=.2)
        self.assertGreater(dst['planning_mm'],src['planning_mm'])
        block=dict(x=-.385,y=-.172,top_z=fit[2]/1000,table_z=src['planning_mm']/1000,
                   yaw_deg=-30,place_x=-.366,place_y=-.191,flips_required=2,
                   place_table_z=dst['planning_mm']/1000,stereo_source=geo.CONFIG['source'])
        p=policy['build_plan'](dict(block=block),{})
        self.assertAlmostEqual(p['grasp']['z'],fit[2]/1000-.01)
        self.assertAlmostEqual(p['place']['z_ref_m'],.0339,delta=.0002)
        self.assertAlmostEqual(p['withdraw']['z'],p['place']['z_ref_m']+.09)
        self.assertIsNone(policy['build_plan'](dict(block=dict(block,place_table_z=None)),{}))
        changed,_=low.planning_surfaces(depth-15,fit,(-366,-191))
        self.assertEqual(changed['planning_mm'],src['planning_mm'])
        self.assertGreater(changed['residual_mm'],4)


class VisualRoll(unittest.TestCase):
    def test_replay(self):
        import cv2
        from scripts import nero_geometry as geo
        from scripts.nero_lowering import planning_surfaces
        root=Path(__file__).resolve().parents[2]/"logs/timelines/20261220T072540.632750Z-visual-barcode"
        if not root.exists():
            self.skipTest("local observation not present")
        for name,corners,side,face,n in [
            ("initial",[(300,337),(279,314),(310,296),(332,318)],"positive","blank",2),
            ("1-free-color",[(326,307),(338,281),(374,289),(364,317)],"negative","R",1)]:
            fit,_=policy["visual_approach"](geo.silhouette_fit(cv2.imread(str(root/(name+".png")))),side)
            ref=geo.edge_fit(corners)
            self.assertLess(np.linalg.norm(np.subtract(fit[:2],ref[:2])),4)
            self.assertLess(abs(fit[3]-ref[3]),3)
            surfaces=planning_surfaces(np.zeros((480,640),np.uint16),fit,(-366,-191))
            obs=policy["visual_turn"](fit,face,n,surfaces)
            p=policy["build_plan"](dict(block=obs),{})
            self.assertEqual(p["place"]["z_ref_m"],.023)
            self.assertEqual(p["place"]["pitch_deg"],254)

    def test_missing(self):
        from scripts import nero_geometry as geo
        with self.assertRaises(ValueError):
            geo.silhouette_fit(np.zeros((480,640,3),np.uint8))
        with self.assertRaises(ValueError):
            policy["visual_approach"]((-380,-192,32,72),None)

    def test_edge_pick(self):
        surfaces=[dict(planning_mm=-17.9),dict(x_mm=-366,y_mm=-191,planning_mm=-14.25)]
        turn=policy["visual_turn"]
        f=(-444,-114,28.8,40)
        self.assertEqual(turn(f,"blank",2,surfaces)["x"],-.444)
        for bad,face in [(f,"R"),((-455,*f[1:]),"blank"),((*f[:3],-50),"blank")]:
            with self.assertRaises(ValueError):
                turn(bad,face,2,surfaces)


class ContinuousCarry(unittest.TestCase):
    def test_guard(self):
        sample = policy["carry_sample"]
        sample(.047,.0471,.034)
        for v,dt in [(.047,.25),(.049,.03),(.012,.03),(float("nan"),.03)]:
            with self.assertRaises(RuntimeError):
                sample(.047,v,dt)
        ready = policy["low_pose_ready"]
        place = dict(x=-.366,y=-.191,z_ref_m=.023,pitch_deg=254,yaw_deg=-23,table_z=-.014)
        self.assertTrue(ready(place,.2,.1,.047,True))
        for args in [(2,.1,.047,True),(.2,1,.047,True),(.2,.1,.047,False),(.2,.1,.01,True)]:
            self.assertFalse(ready(place,*args))

    def test_combined_transition(self):
        surfaces=[dict(planning_mm=-17.9),dict(x_mm=-366,y_mm=-191,planning_mm=-14.25)]
        block=policy["visual_turn"]((-444,-114,28.8,40),"blank",2,surfaces)
        state=policy["new_state"]({"target_face":"barcode"})
        state["phase"]="lift"
        block["continuous"]=True
        state["plan"]=policy["build_plan"]({"block":block},state)
        obs=dict(status="enabled=True arm_status=0 err=0 age=12ms width_m=0.047",workspace_clear=True,cameras_ok=True)
        self.assertEqual(policy["next_action"](state,obs)["action"],"carry_to_low_pose")
        self.assertIsNotNone(policy["validate_result"](state,obs))
        obs["carry"]=dict(crossed=7,low=.047,high=.0471,samples=214)
        self.assertIsNone(policy["validate_result"](state,obs))
        self.assertEqual(policy["transition"](state,obs),"release")
        obs["carry"]["crossed"]=5
        self.assertIsNotNone(policy["validate_result"](state,obs))

    def test_recorded_low(self):
        import cv2
        from scripts.nero_review import low_pose_match
        root=Path(__file__).resolve().parents[2]/"observations/records/20261220-084229/episodes/episode_000000/images"
        if not root.exists():
            self.skipTest("local recording unavailable")
        def pair(i):
            return [cv2.resize(cv2.imread(str(root/k/f"{i:06}.jpg"))[28:196],(640,480),interpolation=cv2.INTER_NEAREST) for k in ("base","wrist")]
        for low,high,face in [(385,300,"R"),(775,710,"barcode")]:
            self.assertTrue(low_pose_match(*pair(low),face))
            self.assertFalse(low_pose_match(*pair(high),face))
            self.assertFalse(low_pose_match(*pair(low),"barcode" if face=="R" else "R"))

    def test_front_pick(self):
        fit,seed=policy['visual_approach']((-420,-153,30.5,9),'positive')
        self.assertIsNotNone(seed)
        self.assertTrue(policy['front_pick'](fit[0],fit[1],fit[3]))
        with self.assertRaises(ValueError):
            policy['visual_approach']((-390,-153,30.5,9),'positive')

    def test_far_blank(self):
        surfaces=[dict(planning_mm=-13.8),dict(x_mm=-366,y_mm=-191,planning_mm=-14.25)]
        f=(-456,-217,32.9,27)
        self.assertEqual(policy['visual_turn'](f,"blank",2,surfaces)['x'],-.456)
        for face,n in [('R',1),('blank',1)]:
            with self.assertRaises(ValueError):
                policy['visual_turn'](f,face,n,surfaces)

    def test_local_regrasp_seed(self):
        _,seed=policy["visual_approach"]((-370.61,-195.38,32.59,48.23),"negative")
        self.assertEqual(seed,[58,40,-55,78,45,35,75])
        self.assertIsNone(policy["visual_approach"]((-370,-195,32,67),"negative")[1])

    def test_near_blank(self):
        surfaces=[dict(planning_mm=-18.1),dict(x_mm=-366,y_mm=-191,planning_mm=-14.25)]
        f=(-373,-97,28.6,52)
        self.assertEqual(policy['visual_turn'](f,"blank",2,surfaces)['y'],-.097)
        with self.assertRaises(ValueError):
            policy['visual_turn'](f,'R',1,surfaces)
