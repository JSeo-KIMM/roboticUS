"""
Focal liver lesion candidates in an ultrasound ROI frame (phantom training targets).

A lesion = a compact, roughly round blob whose brightness differs from the surrounding
parenchyma (hyperechoic: brighter, hypoechoic/cyst: darker), fully surrounded by tissue.
Elongated bright lines (diaphragm, vessel walls, ribs) and the dark area outside the
tissue are rejected by shape (circularity, solidity, aspect) and by the ring test.

detect_lesions(img) -> list of dict(kind 'hyper'|'hypo', center (x,y), radius_px, contrast, score)
LesionTracker keeps candidates that persist over several frames (live display).
"""
import cv2
import numpy as np

from kidney_detect import sector_mask

try:                                   # ROI scale from the site config (ultrasound.mm_per_px)
    import us_config
    MM_PER_PX = float(us_config.load()["ultrasound"]["mm_per_px"])
except Exception:
    MM_PER_PX = 0.377
D_MIN_MM, D_MAX_MM = 5.0, 30.0


def _tissue_mask(b):
    t = (b > 6).astype(np.uint8)
    t = cv2.morphologyEx(t, cv2.MORPH_CLOSE, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (25, 25)))
    t = cv2.erode(t, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15)))
    return t.astype(bool)


def _candidates(diff, tissue, sign, k):
    sel = tissue & (sign * diff > k)
    sel = cv2.morphologyEx(sel.astype(np.uint8), cv2.MORPH_OPEN,
                           cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5)))
    n, lab, st, cen = cv2.connectedComponentsWithStats(sel, connectivity=8)
    out = []
    for i in range(1, n):
        area = st[i, cv2.CC_STAT_AREA]
        d_mm = 2 * np.sqrt(area / np.pi) * MM_PER_PX
        if not (D_MIN_MM <= d_mm <= D_MAX_MM):
            continue
        comp = (lab == i).astype(np.uint8)
        cs, _ = cv2.findContours(comp, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        c = max(cs, key=cv2.contourArea)
        per = cv2.arcLength(c, True)
        circ = 4 * np.pi * area / (per * per + 1e-6)
        hull = cv2.contourArea(cv2.convexHull(c)) + 1e-6
        solid = area / hull
        if len(c) >= 5:
            (_, _), (ma, mi), _ = cv2.fitEllipse(c)
            aspect = max(ma, mi) / (min(ma, mi) + 1e-6)
        else:
            aspect = 9
        if circ < 0.6 or solid < 0.85 or aspect > 1.8:
            continue
        out.append((comp.astype(bool), cen[i], np.sqrt(area / np.pi), circ, solid, aspect))
    return out


def detect_lesions(img):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32) if img.ndim == 3 else img.astype(np.float32)
    sec = sector_mask(g.shape)
    b = cv2.GaussianBlur(g, (0, 0), 3)
    tissue = _tissue_mask(b) & sec
    if tissue.sum() < 5000:
        return []
    # local background: blur of tissue-only image, normalized by tissue weight
    w = cv2.GaussianBlur(tissue.astype(np.float32), (0, 0), 18)
    bg = cv2.GaussianBlur(b * tissue, (0, 0), 18) / (w + 1e-3)
    diff = b - bg
    sd = float(np.std(diff[tissue]))
    res = []
    ring_k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (15, 15))
    for sign, kind in ((1, "hyper"), (-1, "hypo")):
        for comp, c, r, circ, solid, aspect in _candidates(diff, tissue, sign, 1.6 * sd):
            ring = cv2.dilate(comp.astype(np.uint8), ring_k).astype(bool) & ~comp
            if ring.sum() == 0 or (ring & tissue).sum() / ring.sum() < 0.7:
                continue                                    # must be surrounded by tissue
            inside, around = float(np.mean(b[comp])), float(np.mean(b[ring]))
            if around < 10:
                continue                                    # surroundings must be parenchyma
            contrast = (inside - around) / (around + 1e-3)
            if sign * contrast < (0.35 if kind == "hyper" else 0.45):
                continue
            # ring brightness should be even (a lesion), not one-sided (edge of a structure)
            ys, xs = np.nonzero(ring)
            ang = np.arctan2(ys - c[1], xs - c[0])
            sect = [b[ys[(ang >= a0) & (ang < a0 + np.pi / 2)], xs[(ang >= a0) & (ang < a0 + np.pi / 2)]].mean()
                    for a0 in (-np.pi, -np.pi / 2, 0, np.pi / 2)]
            if min(sect) < 0.35 * max(sect):
                continue
            score = abs(contrast) * circ * solid
            res.append(dict(kind=kind, center=(float(c[0]), float(c[1])), radius_px=float(r),
                            d_mm=2 * r * MM_PER_PX, contrast=contrast, circ=circ, score=score))
    return sorted(res, key=lambda d: -d["score"])


class LesionTracker:
    """Keep a candidate only when it is seen in >= min_hits of the last n frames near the same place."""

    def __init__(self, n=6, min_hits=4, dist_px=15):
        self.hist, self.n, self.min_hits, self.dist = [], n, min_hits, dist_px

    def update(self, dets):
        self.hist = (self.hist + [dets])[-self.n:]
        stable = []
        for d in dets:
            hits = sum(any(e["kind"] == d["kind"] and np.hypot(e["center"][0] - d["center"][0],
                                                               e["center"][1] - d["center"][1]) < self.dist
                           for e in f) for f in self.hist)
            if hits >= self.min_hits:
                stable.append(d)
        return stable


def draw_lesions(img, dets, scale=1.0):
    out = img.copy()
    for d in dets:
        col = (0, 255, 255) if d["kind"] == "hyper" else (255, 160, 0)
        cx, cy = int(d["center"][0] * scale), int(d["center"][1] * scale)
        r = int((d["radius_px"] + 6) * scale)
        cv2.circle(out, (cx, cy), r, col, 2)
        lab = f"{'HYPER' if d['kind'] == 'hyper' else 'HYPO'} {d['d_mm']:.0f}mm"
        cv2.putText(out, lab, (cx - r, cy - r - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45 * max(scale, 1), (0, 0, 0), 3)
        cv2.putText(out, lab, (cx - r, cy - r - 5), cv2.FONT_HERSHEY_SIMPLEX, 0.45 * max(scale, 1), col, 1)
    return out
