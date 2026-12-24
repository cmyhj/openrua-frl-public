"""Read-only visual consistency checks for the supervised yellow cube lift."""
if __package__:
    from . import nero_geometry as geo
else:
    import nero_geometry as geo


import cv2
import numpy as np


def yellow(img):
    return cv2.inRange(
        cv2.cvtColor(img, cv2.COLOR_BGR2HSV), (14, 105, 65), (40, 255, 255)
    )


def wrist_match(a, b):
    # Compare the same face between the jaws, including its black markings.
    old, new = [img[300:430, 256:380] for img in (a, b)]
    m, n = [yellow(img) > 0 for img in (old, new)]
    if min(m.sum(), n.sum()) < 10000 or (m & n).sum() < 0.86 * (m | n).sum():
        return False
    old, new = [cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) for img in (old, new)]
    return (
        min(old.std(), new.std()) > 12
        and cv2.matchTemplate(old, new, cv2.TM_CCOEFF_NORMED)[0, 0] > 0.91
    )


def block_point(img):
    mask = yellow(img[180:390, 180:445])
    regions = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    boxes = [cv2.boundingRect(c) for c in regions if cv2.contourArea(c) > 350]
    if len(boxes) != 1:
        return None
    x, y, w, h = boxes[0]
    if 22 <= w <= 83 and 15 <= h <= 89:
        return 180 + x + w / 2, 180 + y + h
    return None


def lift_evidence(before, after, aligned):
    a, b = before[0], after[0]
    p, q = block_point(a), block_point(b)
    rise = bool(p and q and abs(p[0] - q[0]) < 26 and 25 < p[1] - q[1] < 105)
    # Compare to the already reviewed overhead approach, not the low grasp.
    # The arm returns near that pose. Reject changes outside its observed path.
    if not rise or aligned is None:
        return dict(wrist_match=False, base_rise=rise, surroundings_match=False)
    left, right = int(min(p[0], q[0])) - 65, int(max(p[0], q[0])) + 65
    bottom = int(p[1]) + 4
    diff = cv2.absdiff(aligned, b)
    # A moving shadow over the wood changes brightness with similar chroma.
    yuv1, yuv2 = [cv2.cvtColor(im, cv2.COLOR_BGR2YCrCb) for im in (aligned, b)]
    delta = cv2.absdiff(yuv1, yuv2)
    changed = diff.max(axis=2) > 42
    shadow = (
        (delta[:, :, 1:].max(axis=2) < 7)
        & (delta[:, :, 0] < 85)
        & (np.minimum(yuv1[:, :, 0], yuv2[:, :, 0]) > 75)
    )
    changed[bottom:, left:right] &= ~shadow[bottom:, left:right]
    # Check the newly exposed patch directly below the lifted block against
    # the colour of adjacent bare board, including the shadow cast by the tool.
    floor = np.s_[int(q[1]) : bottom, int(p[0]) - 33 : int(p[0]) + 33]
    sample = yuv2[bottom : bottom + 22, left:right]
    chroma = np.median(sample[:, :, 1:], axis=(0, 1))
    wood = (np.abs(yuv2[floor][:, :, 1:] - chroma).max(axis=2) < 9) & (
        yuv2[floor][:, :, 0] > 70
    )
    changed[floor] &= ~wood
    # Exclude only the jaws, payload and their immediate silhouette.
    payload = np.s_[int(q[1]) - 90 : bottom, left:right]
    # A non-tool colour in the swept patch is still checked.
    changed[payload] &= ~((yellow(b[payload]) > 0) | (b[payload].max(axis=2) < 65))
    # Permit small image displacement of the arm only where a matching
    # neighbourhood exists in the earlier overhead view. Novel objects remain.
    x0, x1 = max(0, left - 30), min(640, right + 30)
    roi = np.s_[:bottom, x0:x1]
    old, new = aligned[roi], b[roi]
    old, new = [cv2.blur(im, (5, 5)) for im in (old, new)]
    matched = np.zeros(old.shape[:2], bool)
    for dy in range(-18, 19, 3):
        for dx in range(-12, 13, 3):
            shifted = cv2.warpAffine(
                old,
                np.float32([[1, 0, dx], [0, 1, dy]]),
                (old.shape[1], old.shape[0]),
                borderMode=cv2.BORDER_REPLICATE,
            )
            matched |= (
                cv2.inRange(cv2.absdiff(shifted, new), (0, 0, 0), (22, 22, 22)) > 0
            )
    changed[roi] &= ~matched
    changed = cv2.morphologyEx(
        changed.astype(np.uint8), cv2.MORPH_OPEN, np.ones((5, 5), np.uint8)
    )
    regions = cv2.findContours(changed, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)[0]
    unchanged = changed.sum() < 900 and all(cv2.contourArea(c) < 180 for c in regions)
    return dict(
        wrist_match=bool(wrist_match(before[1], after[1])),
        base_rise=rise,
        surroundings_match=bool(unchanged),
    )


def release_motion(before, after):
    """Track the same visible markings. Image-plane movement is not drop height."""
    a, b = [cv2.cvtColor(img, cv2.COLOR_BGR2GRAY) for img in (before, after)]
    mask = cv2.morphologyEx(yellow(before), cv2.MORPH_CLOSE, np.ones((9, 9), np.uint8))
    roi = np.zeros_like(mask)
    roi[255:375, 300:420] = mask[255:375, 300:420]
    pts = cv2.goodFeaturesToTrack(
        a, 32, 0.025, 4, mask=cv2.erode(roi, np.ones((5, 5), np.uint8))
    )
    if pts is None:
        return dict(tracks=0)
    end, ok, _ = cv2.calcOpticalFlowPyrLK(a, b, pts, None, winSize=(13, 13), maxLevel=2)
    if end is None:
        return dict(tracks=0)
    back, rev, _ = cv2.calcOpticalFlowPyrLK(
        b, a, end, None, winSize=(13, 13), maxLevel=2
    )
    if back is None:
        return dict(tracks=0)
    good = (
        (ok.ravel() > 0)
        & (rev.ravel() > 0)
        & (np.linalg.norm((back - pts)[:, 0], axis=1) < 0.8)
    )
    vec = (end - pts)[good, 0]
    if not len(vec):
        return dict(tracks=0)
    d = np.median(vec, axis=0)
    return dict(
        tracks=len(vec),
        dx_px=float(d[0]),
        dy_px=float(d[1]),
        shift_px=float(np.linalg.norm(d)),
        spread_px=float(np.percentile(np.linalg.norm(vec - d, axis=1), 90)),
        gap_mm=None,
    )


def release_top(img, depth):
    """Approximate top centre in base mm for the calibrated board ROI only."""
    mask = yellow(img)
    boxes = [cv2.boundingRect(c) for c in cv2.findContours(mask,0,2)[0]
             if cv2.contourArea(c)>1100]
    boxes = [(x,y,w,h) for x,y,w,h in boxes if 305<x<360 and 260<y<320
             and 41<w<66 and 45<h<75]
    if len(boxes)!=1:
        return None
    x,y,w,h=boxes[0]
    u,v=x+w/2,y+17
    i,j=int(u),int(v)
    a,b=np.mgrid[j-7:j+8,i-8:i+9]
    xx,yy,z=geo.points(depth,b,a).T
    heights=z-geo.table_mm(xx,yy)
    z=z[(heights>30)&(heights<86)]
    if z.size<145 or np.ptp(np.percentile(z,[10,90]))>8:
        return None
    return geo.intersect(u,v,np.median(z)).tolist()


def low_pose_match(base, wrist, face):
    """Fixed camera layout and same marked cube only. Missing evidence needs review."""
    from pathlib import Path
    index = {"R": 390, "barcode": 780}.get(face)
    if index is None or any(img.shape != (480,640,3) for img in (base,wrist)):
        return False
    root = Path(__file__).resolve().parents[1]
    refs = root / "observations/records/20261220-084229/episodes/episode_000000/images"
    for cam, img, roi in [
        ("base", base, np.s_[119:146,108:133]),
        ("wrist", wrist, np.s_[137:196,68:157]),
    ]:
        path = refs / cam / f"{index:06}.jpg"
        if not path.is_file():
            return False
        old = cv2.imread(str(path), 0)
        if old is None or old.shape != (224,224):
            return False
        small = cv2.resize(cv2.cvtColor(img,cv2.COLOR_BGR2GRAY),(224,168),interpolation=cv2.INTER_AREA)
        now = np.pad(small, ((28,28),(0,0)))[roi]
        if not cv2.matchTemplate(now,old[roi],cv2.TM_CCOEFF_NORMED).item() >= .97:
            return False
    return True
