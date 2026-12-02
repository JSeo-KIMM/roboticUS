"""
Short-axis kidney detector for the ultrasound ROI image (us_kidney_views.py).

Kidney in short axis = bright renal sinus surrounded by a dark parenchyma ring surrounded
again by bright tissue. Candidates are bright islands; from each, 24 rays test the
bright -> dark (4..90 px) -> bright pattern. score >= ~15-20 means a confident detection.
Pixel scale (depth 16 cm): ~0.377 mm/px in the ROI image.
"""
import cv2, numpy as np

def sector_mask(shape):
    """Approximate imaging sector in the US ROI (apex at top center)."""
    h, w = shape[:2]
    m = np.zeros((h, w), np.uint8)
    apex = (w // 2, 2)
    pts = np.array([apex, (w // 2 + int(h * 0.72), h - 1), (w // 2 - int(h * 0.72), h - 1)])
    cv2.fillPoly(m, [pts], 1)
    return m.astype(bool)

def detect_kidney(img, n_rays=24):
    """Short-axis kidney detector.
    Candidate = bright island (renal sinus). From its center, rays are cast outward; a kidney
    gives on most rays: bright (sinus) -> dark run (parenchyma, 4..90 px) -> bright tissue again.
    Returns dict(score, center=(x,y), ring_px, ...) or None."""
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY).astype(np.float32)
    sec = sector_mask(g.shape)
    b = cv2.GaussianBlur(g, (0, 0), 3)
    tissue = sec & (b > 8)
    if tissue.sum() < 3000:
        return None
    ref = np.median(b[tissue])
    th = 0.5 * ref
    lit = ((b > th) & sec).astype(np.uint8)
    # erode so a sinus touching the surrounding tissue through a thin gap in the ring separates
    lit_e = cv2.erode(lit, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (9, 9)))
    n, lab, st, cen = cv2.connectedComponentsWithStats(lit_e, connectivity=4)
    h, w = g.shape
    ang = np.linspace(0, 2 * np.pi, n_rays, endpoint=False)
    dirs = np.stack([np.cos(ang), np.sin(ang)], 1)
    best = None
    for k in range(1, n):
        area = st[k, cv2.CC_STAT_AREA]
        bw, bh = st[k, cv2.CC_STAT_WIDTH], st[k, cv2.CC_STAT_HEIGHT]
        if not (60 <= area <= 6000) or min(bw, bh) / max(bw, bh) < 0.3:
            continue
        c = cen[k]
        ring_ok, encl, radii = 0, 0, []
        for d in dirs:
            state, dark_len, r_out = 0, 0, None
            for t in range(1, 200):
                x, y = int(c[0] + d[0] * t), int(c[1] + d[1] * t)
                if not (0 <= x < w and 0 <= y < h) or not sec[y, x]:
                    break
                v = b[y, x]
                if state == 0:                       # inside sinus
                    if v < th:
                        state = 1
                elif state == 1:                     # in the dark ring
                    if v < th:
                        dark_len += 1
                    else:
                        state, r_out = 2, t
                        break
            if state >= 1 and 4 <= dark_len <= 90:
                ring_ok += 1
                if state == 2:
                    encl += 1
                    radii.append(r_out)
        f_ring, f_encl = ring_ok / n_rays, encl / n_rays
        if f_ring < 0.6 or f_encl < 0.35:
            continue
        rr = np.array(radii, float)
        regular = 1.0 - min(rr.std() / max(rr.mean(), 1), 1.0)
        score = f_ring * f_encl * regular * np.sqrt(area)
        if best is None or score > best["score"]:
            best = dict(score=float(score), center=(float(c[0]), float(c[1])), ring_px=float(rr.mean()),
                        sinus=k, f_ring=f_ring, f_encl=f_encl, lab=lab)
    return best


def draw_kidney(img, d):
    if d is None:
        return img
    cx, cy = int(d["center"][0]), int(d["center"][1])
    cv2.circle(img, (cx, cy), int(d["ring_px"]), (0, 255, 0), 2)
    cv2.drawMarker(img, (cx, cy), (0, 0, 255), cv2.MARKER_CROSS, 16, 2)
    return img

