"""
Place the ultrasound probe perpendicular to the skin at a target point and hold contact.

Sequence
  1. At the start pose, take a color+depth frame from the probe camera (camera1, D405).
  2. Target = center of the detected gel (or pixel --u --v). Fit a plane to the skin
     around it (gel excluded) -> target point P and outward skin normal n (base frame).
     The gel detection is saved as us_normal_<time>_gel_detect.png.
  3. Rotate the probe so its axis is -n and move the probe tip to P + n*STANDOFF.
  4. Re-measure the normal from the closer view and correct the orientation once (about the tip).
  5. Zero the FT sensor in this orientation (probe in free air).
  6. Move along the probe axis until contact, regulate the pressing force (-Fz), hold,
     show/record the ultrasound image.
  7. Retract along the probe axis and return to the start pose.

Calibration (2026-12-02, pivot rotations + depth, see WORKLOG.md)
  - TCP offset on the controller is 0 (flange). Probe face is ~0.180 m along tool +z.
  - camera1 -> tool rotation R_TC and the flange position in camera1 coordinates PF_CAM.

Safety: same limits as us_scan.py (3 N retreat, 5 N / 1 Nm abort), tilt limit, q/ESC abort.

Run:  conda run -n USRobot python us_normal.py [--hold 15]             # target = detected gel
      conda run -n USRobot python us_normal.py --u 700 --v 315          # target = camera1 pixel
"""
import argparse
import sys
import threading
import time

import cv2
import numpy as np
import pygame
import pyrealsense2 as rs
import rtde_control
import rtde_receive
from scipy.spatial.transform import Rotation as Rot

import us_config  # noqa: E402

CFG = us_config.load()
sys.path.insert(0, CFG["ft_sensor"]["lib_path"])
from aft200_sensor import c_AFT200ForceSensor  # noqa: E402

ROBOT_IP = CFG["robot_ip"]
US_DEVICE = CFG["ultrasound"]["capture_device"]
US_ROI = tuple(CFG["ultrasound"]["roi"])
CAM1_SN = str(CFG["cameras"]["probe_cam_serial"])
CAM2_SN = str(CFG["cameras"]["overview_cam_serial"])
CAN_CHANNEL = CFG["ft_sensor"].get("can_channel", "can0")

# --- calibration (see reference/calibration.md) ---
TIP_OFFSET = np.array(CFG["probe"]["tip_offset_m"], float)      # probe face in tool (flange) frame
R_TC = np.array(CFG["probe"]["cam_to_tool_R"], float)           # camera1 vector -> tool frame
PF_CAM = np.array(CFG["probe"]["flange_in_cam_m"], float)       # flange origin in camera1 coordinates
PROBE_MASK = tuple(CFG["probe"]["probe_mask_px"])               # u0, u1, v0: probe body pixels to ignore

# --- force ---
F_CONTACT = 0.8
CONTACT_CYCLES = 15
F_TARGET = 1.8
F_BAND = 0.4
F_LIMIT = 3.0
F_ABORT = 5.0
T_ABORT = 1.0
LPF_ALPHA = 0.3
KP_FORCE = 0.004
V_MAX = 0.01
RETREAT_SPEED = 0.02

# --- motion ---
STANDOFF = 0.04            # m above the surface along the normal before approach
APPROACH_SPEED = 0.006
MAX_TRAVEL = 0.08          # m beyond the standoff without contact -> abort
MAX_TILT_DEG = 35.0
NORMAL_RADIUS = 0.02       # m, plane-fit radius (manual target)
SKIN_MARGIN = 0.02         # m, skin ring beyond the gel used for the plane fit (gel excluded)
SKIN_RADIUS_MAX = 0.07     # m
SETTLE_TIME = 1.0
SETTLE_TIMEOUT = 15.0
RETRACT = 0.05
DT = 0.008
DISPLAY_SCALE = 2.0        # ultrasound window size (recordings keep the original size)


def place_us_window(w, margin=30):
    """Put the next pygame window in the top-right corner of the screen (call after pygame.init,
    before set_mode). The top-left corner is kept for the monitor-camera window. The margin covers
    the window-manager frame (~28 px) so the window stays fully on screen."""
    import os
    try:
        sw = pygame.display.Info().current_w
    except Exception:
        sw = 1920
    os.environ["SDL_VIDEO_WINDOW_POS"] = f"{max(0, sw - w - margin)},0"


def log(m):
    print(f"[{time.strftime('%H:%M:%S')}] {m}", flush=True)


class Cam1:
    def __init__(self):
        self.p = rs.pipeline()
        c = rs.config()
        c.enable_device(CAM1_SN)
        c.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
        c.enable_stream(rs.stream.depth, 1280, 720, rs.format.z16, 30)
        prof = self.p.start(c)
        self.align = rs.align(rs.stream.color)
        self.scale = prof.get_device().first_depth_sensor().get_depth_scale()
        intr = prof.get_stream(rs.stream.color).as_video_stream_profile().intrinsics
        self.K = (intr.fx, intr.fy, intr.ppx, intr.ppy)

    def grab(self, n=15):
        for _ in range(n):
            fr = self.align.process(self.p.wait_for_frames())
        col = np.asanyarray(fr.get_color_frame().get_data()).copy()
        dep = np.asanyarray(fr.get_depth_frame().get_data()) * self.scale
        return col, dep

    def stop(self):
        self.p.stop()


def snap_cam2(path):
    p = rs.pipeline()
    c = rs.config()
    c.enable_device(CAM2_SN)
    c.enable_stream(rs.stream.color, 1280, 720, rs.format.bgr8, 30)
    p.start(c)
    try:
        for _ in range(20):
            fr = p.wait_for_frames()
        cv2.imwrite(path, np.asanyarray(fr.get_color_frame().get_data()))
    finally:
        p.stop()


def depth_to_base(dep, K, pose):
    """Return HxWx3 base-frame points and a validity mask."""
    fx, fy, cx, cy = K
    H, W = dep.shape
    uu, vv = np.meshgrid(np.arange(W), np.arange(H))
    pc = np.stack([(uu - cx) * dep / fx, (vv - cy) * dep / fy, dep], -1)
    R_tool = Rot.from_rotvec(pose[3:]).as_matrix()
    R_cb = R_tool @ R_TC
    pb = (pc - PF_CAM) @ R_cb.T + np.array(pose[:3])
    u0, u1, v0 = PROBE_MASK
    m = (dep > 0.05) & (dep < 0.5) & ~((uu > u0) & (uu < u1) & (vv > v0))
    return pb, m


def fit_plane(pts, center, r):
    d = np.linalg.norm(pts - center, axis=1)
    Q = pts[d < r]
    if len(Q) < 200:
        raise RuntimeError(f"too few depth points near target ({len(Q)})")
    for _ in range(3):
        c = Q.mean(0)
        _, _, Vt = np.linalg.svd(Q - c, full_matrices=False)
        n = Vt[2] if Vt[2][2] > 0 else -Vt[2]
        res = (Q - c) @ n
        Q = Q[np.abs(res) < 2.5 * res.std() + 1e-4]
    return c, n, float(res.std())


def detect_gel(col, dep):
    """Find the ultrasound gel on the phantom in a camera1 color+depth frame.

    Gel is wet and lumpy, so it has many small specular edges, while the phantom skin is
    smooth. Texture (blurred |Laplacian|) inside the phantom surface (valid depth, not the
    black end bands, not the blue cushion, not the probe) is thresholded, the largest blob
    is taken, and its convex hull is the gel region.
    Returns (center_uv, hull_mask, hull_points, texture_map).
    """
    g = cv2.cvtColor(col, cv2.COLOR_BGR2GRAY).astype(np.float32)
    hsv = cv2.cvtColor(col, cv2.COLOR_BGR2HSV)
    lap = np.abs(cv2.Laplacian(cv2.GaussianBlur(g, (3, 3), 0), cv2.CV_32F, ksize=3))
    tex = cv2.GaussianBlur(lap, (0, 0), 7)
    valid = (dep > 0.08) & (dep < 0.45)
    u0, u1, v0 = PROBE_MASK
    valid[v0:, u0 - 20:u1 + 20] = False
    dark = cv2.dilate((hsv[..., 2] < 60).astype(np.uint8), np.ones((41, 41), np.uint8)).astype(bool)
    blue = ((hsv[..., 0] > 95) & (hsv[..., 0] < 135) & (hsv[..., 1] > 80)).astype(np.uint8)
    blue = cv2.dilate(blue, np.ones((21, 21), np.uint8)).astype(bool)
    valid &= ~dark & ~blue
    if valid.sum() < 1000:
        raise RuntimeError("phantom surface not visible in camera1")
    best = None
    for pct in (93, 88, 85):
        thr = np.percentile(tex[valid], pct)
        m = ((tex > thr) & valid).astype(np.uint8)
        m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((31, 31), np.uint8))
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((15, 15), np.uint8))
        n, lab, st, _ = cv2.connectedComponentsWithStats(m)
        if n < 2:
            continue
        i = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
        if st[i, cv2.CC_STAT_AREA] > 60000:      # grew into the skin -> keep previous level
            break
        best = lab == i
    if best is None or best.sum() < 2000:
        raise RuntimeError("no gel region found")
    hull = cv2.convexHull(cv2.findNonZero(best.astype(np.uint8)))
    hm = np.zeros(best.shape, np.uint8)
    cv2.fillConvexPoly(hm, hull, 1)
    M = cv2.moments(hm)
    center = (int(M["m10"] / M["m00"]), int(M["m01"] / M["m00"]))
    return center, hm.astype(bool), hull, tex


def save_gel_figure(path, col, center, hull, tex, info):
    """Full-resolution figure: camera1 image with the detected gel and target | texture map."""
    vis = col.copy()
    over = vis.copy()
    cv2.fillConvexPoly(over, hull, (0, 255, 0))
    vis = cv2.addWeighted(over, 0.25, vis, 0.75, 0)
    cv2.polylines(vis, [hull], True, (0, 255, 0), 3)
    cv2.drawMarker(vis, center, (255, 255, 0), cv2.MARKER_CROSS, 40, 3)
    cv2.circle(vis, center, 6, (0, 0, 255), -1)
    for k, line in enumerate(info):
        cv2.putText(vis, line, (20, 40 + 32 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (0, 0, 0), 5)
        cv2.putText(vis, line, (20, 40 + 32 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.85, (255, 255, 255), 2)
    tmap = cv2.applyColorMap(np.clip(tex / np.percentile(tex, 99.5) * 255, 0, 255).astype(np.uint8),
                             cv2.COLORMAP_INFERNO)
    cv2.polylines(tmap, [hull], True, (0, 255, 0), 3)
    cv2.drawMarker(tmap, center, (255, 255, 0), cv2.MARKER_CROSS, 40, 3)
    cv2.putText(tmap, "texture (|Laplacian|) + gel hull", (20, 40), cv2.FONT_HERSHEY_SIMPLEX, 0.85,
                (255, 255, 255), 2)
    cv2.imwrite(path, np.hstack([vis, tmap]))


def axis_hit(pb, m, tip, axis, r=0.004):
    """Surface point closest to the line tip + s*axis (s > 0)."""
    P = pb[m]
    rel = P - tip
    s = rel @ axis
    perp = np.linalg.norm(rel - np.outer(s, axis), axis=1)
    sel = (perp < r) & (s > 0)
    if sel.sum() < 20:
        raise RuntimeError("tool axis does not hit the measured surface")
    return P[sel].mean(0)


def align_rot(R0, n):
    """Smallest rotation turning tool z of R0 to -n. Returns new rotation matrix."""
    z0 = R0[:, 2]
    t = -n / np.linalg.norm(n)
    ax = np.cross(z0, t)
    s = np.linalg.norm(ax)
    ang = np.arctan2(s, float(np.dot(z0, t)))
    if s < 1e-9:
        return R0
    return Rot.from_rotvec(ax / s * ang).as_matrix() @ R0


def flange_pose_for_tip(tip, R):
    f = tip - R @ TIP_OFFSET
    return list(f) + list(Rot.from_matrix(R).as_rotvec())


def tip_of(pose):
    return np.array(pose[:3]) + Rot.from_rotvec(pose[3:]).as_matrix() @ TIP_OFFSET


class State:
    phase = "INIT"
    fp = 0.0
    fn = 0.0
    tn = 0.0
    fl = 0.0
    abort = False
    done = False
    fmax = 0.0


S = State()


def control(rc, rr, fs, axis, f_off, t_off, hold, start_pose, cam1, stamp):
    f_filt = np.zeros(3)
    t_filt = np.zeros(3)
    contact_cnt = 0
    settle_t0 = in_band_t0 = hold_t0 = None
    start_tip = tip_of(rr.getActualTCPPose())
    S.phase = "APPROACH"
    log(f"Approach along probe axis {np.round(axis, 3)}")
    try:
        while not S.abort:
            t0 = rc.initPeriod()
            f = np.array(fs.get_raw_force()) - f_off
            tq = np.array(fs.get_torque()) - t_off
            f_filt = LPF_ALPHA * f + (1 - LPF_ALPHA) * f_filt
            t_filt = LPF_ALPHA * tq + (1 - LPF_ALPHA) * t_filt
            fn = float(np.linalg.norm(f_filt))
            tn = float(np.linalg.norm(t_filt))
            fp = float(-f_filt[2])
            S.fp, S.fn, S.tn, S.fl = fp, fn, tn, float(np.hypot(f_filt[0], f_filt[1]))
            pose = rr.getActualTCPPose()
            if fn > F_ABORT or tn > T_ABORT:
                log(f"ABORT: |F|={fn:.2f} N |T|={tn:.2f} Nm")
                S.abort = True
                break
            v = np.zeros(3)
            if S.phase == "APPROACH":
                contact_cnt = contact_cnt + 1 if fp >= F_CONTACT else 0
                if contact_cnt >= CONTACT_CYCLES:
                    log(f"Contact (Fpress={fp:.2f} N), tip={np.round(tip_of(pose), 4)}")
                    S.phase = "SETTLE"
                    settle_t0 = time.time()
                elif np.dot(tip_of(pose) - start_tip, axis) > STANDOFF + MAX_TRAVEL:
                    log("ABORT: no contact within max travel")
                    S.abort = True
                    break
                else:
                    v = axis * APPROACH_SPEED
            if S.phase in ("SETTLE", "HOLD"):
                if fn > F_LIMIT:
                    v = -axis * RETREAT_SPEED
                else:
                    v = axis * float(np.clip(KP_FORCE * (F_TARGET - fp), -V_MAX, V_MAX))
                S.fmax = max(S.fmax, fn)
            if S.phase == "SETTLE":
                in_band_t0 = (in_band_t0 or time.time()) if abs(fp - F_TARGET) < F_BAND else None
                if time.time() - settle_t0 > SETTLE_TIMEOUT:
                    log("ABORT: could not settle")
                    S.abort = True
                    break
                if in_band_t0 and time.time() - in_band_t0 > SETTLE_TIME:
                    S.phase = "HOLD"
                    hold_t0 = time.time()
                    log(f"Settled at {fp:.2f} N, lateral |Fxy|={S.fl:.2f} N, |T|={tn:.3f} Nm. Holding {hold:.0f} s")
                    try:
                        col, _ = cam1.grab(3)
                        cv2.imwrite(f"us_normal_{stamp}_cam1_contact.png", col)
                    except Exception as e:
                        log(f"cam1 snapshot failed: {e}")
            if S.phase == "HOLD" and time.time() - hold_t0 >= hold:
                log(f"Hold complete (max |F|={S.fmax:.2f} N)")
                break
            rc.speedL(list(v) + [0, 0, 0], 0.1, DT)
            rc.waitPeriod(t0)
    except Exception as e:
        log(f"Control error: {e}")
        S.abort = True
    finally:
        rc.speedStop(0.5)

    S.phase = "RETURN"
    try:
        pose = rr.getActualTCPPose()
        back = list(np.array(pose[:3]) - axis * RETRACT) + list(pose[3:])
        log("Retracting along probe axis...")
        rc.moveL(back, 0.02, 0.1)
        up = back[:]
        up[2] = max(up[2], start_pose[2])
        rc.moveL(up, 0.03, 0.1)
        rc.moveL(start_pose, 0.03, 0.2)
        log(f"Returned to start: {np.round(rr.getActualTCPPose(), 4)}")
    except Exception as e:
        log(f"Return error: {e}")
    S.done = True


def main(args):
    rc = rr = fs = cap = cam1 = None
    stamp = time.strftime("%Y%m%d_%H%M%S")
    try:
        rr = rtde_receive.RTDEReceiveInterface(ROBOT_IP)
        rc = rtde_control.RTDEControlInterface(ROBOT_IP)
        start = rr.getActualTCPPose()
        log(f"Start pose: {np.round(start, 4)}")
        cam1 = Cam1()

        # 1-2. target + normal from the start pose
        col, dep = cam1.grab()
        cv2.imwrite(f"us_normal_{stamp}_cam1_start.png", col)
        pb, m = depth_to_base(dep, cam1.K, start)
        gel = None
        if args.u is None or args.v is None:
            (u, v), gel, hull, tex = detect_gel(col, dep)
            log(f"Gel detected: center pixel ({u}, {v}), area {gel.sum()} px")
        else:
            u, v = args.u, args.v
        # depth at the target: median of a small window (gel glints leave holes)
        win = pb[v - 6:v + 7, u - 6:u + 7][m[v - 6:v + 7, u - 6:u + 7]]
        if len(win) < 10:
            raise RuntimeError("no depth at target pixel")
        P0 = np.median(win, 0)
        # skin normal: fit on the skin AROUND the gel (the gel lump itself is not flat)
        sel = m.copy()
        if gel is not None:
            sel &= ~cv2.dilate(gel.astype(np.uint8), np.ones((15, 15), np.uint8)).astype(bool)
        r_fit = NORMAL_RADIUS
        if gel is not None:
            gp = pb[gel & m]
            r_fit = float(min(np.linalg.norm(gp - P0, axis=1).max() + SKIN_MARGIN, SKIN_RADIUS_MAX))
        # Gel case: the lumpy gel gives noisy local normals (~15 deg spread), so the normal is
        # taken from a plane through the skin ring around the gel. Target = measured surface
        # at the gel center (approach stops on force anyway).
        _, n, res = fit_plane(pb[sel], P0, r_fit)
        P = P0
        tilt = np.degrees(np.arccos(n[2]))
        log(f"Target P={np.round(P, 4)} normal={np.round(n, 3)} tilt={tilt:.1f} deg (fit res {res*1000:.1f} mm)")
        if gel is not None:
            fig = f"us_normal_{stamp}_gel_detect.png"
            save_gel_figure(fig, col, (u, v), hull, tex, [
                f"gel center px ({u},{v})  area {gel.sum()} px",
                f"target base [{P[0]:.4f}, {P[1]:.4f}, {P[2]:.4f}] m",
                f"skin normal [{n[0]:.3f}, {n[1]:.3f}, {n[2]:.3f}]  tilt {tilt:.1f} deg",
                f"skin-ring plane r={r_fit*100:.1f} cm (gel excluded), res {res*1000:.1f} mm"])
            log(f"Gel detection figure: {fig}")
        if tilt > MAX_TILT_DEG:
            raise RuntimeError(f"tilt {tilt:.1f} deg exceeds limit {MAX_TILT_DEG}")

        # 3. orient + move to 2x standoff, then standoff
        R_new = align_rot(Rot.from_rotvec(start[3:]).as_matrix(), n)
        pre = flange_pose_for_tip(P + n * (STANDOFF * 2), R_new)
        log("Orienting probe to the surface normal...")
        rc.moveL(pre, 0.02, 0.1)
        rc.moveL(flange_pose_for_tip(P + n * STANDOFF, R_new), 0.02, 0.1)

        # 4. refine normal from the closer view
        time.sleep(0.3)
        pose = rr.getActualTCPPose()
        col, dep = cam1.grab()
        cv2.imwrite(f"us_normal_{stamp}_cam1_standoff.png", col)
        pb, m = depth_to_base(dep, cam1.K, pose)
        R_cur = Rot.from_rotvec(pose[3:]).as_matrix()
        axis = R_cur[:, 2]
        tip = tip_of(pose)
        try:
            H = axis_hit(pb, m, tip, axis)
            P2, n2, res2 = fit_plane(pb[m], H, NORMAL_RADIUS)
            dang = np.degrees(np.arccos(np.clip(np.dot(n2, -axis), -1, 1)))
            log(f"Refine: hit={np.round(P2, 4)} normal={np.round(n2, 3)} axis error={dang:.1f} deg, "
                f"gap={np.dot(P2 - tip, axis)*1000:.0f} mm")
            if 1.5 < dang < 15.0:
                R_new = align_rot(R_cur, n2)
                rc.moveL(flange_pose_for_tip(P2 + n2 * STANDOFF, R_new), 0.02, 0.1)
                log("Orientation corrected")
        except Exception as e:
            log(f"Refine skipped: {e}")

        snap_path = f"us_normal_{stamp}_cam2_standoff.png"
        try:
            snap_cam2(snap_path)
        except Exception as e:
            log(f"cam2 snapshot failed: {e}")

        pose = rr.getActualTCPPose()
        axis = Rot.from_rotvec(pose[3:]).as_matrix()[:, 2]

        # 5. FT zero in this orientation
        fs = c_AFT200ForceSensor(channel=CAN_CHANNEL, calibration_samples=100)
        fs.start()
        t0 = time.time()
        while not fs.is_calibrated():
            if time.time() - t0 > 5:
                raise RuntimeError("AFT200 calibration timeout (no CAN data)")
            time.sleep(0.05)
        fb, tb = [], []
        t0 = time.time()
        while time.time() - t0 < 1.0:
            fb.append(fs.get_raw_force())
            tb.append(fs.get_torque())
            time.sleep(0.005)
        f_off, t_off = np.mean(fb, 0), np.mean(tb, 0)
        log(f"FT zeroed in tilted pose (std {np.std(fb, 0).round(2)})")

        # US display
        cap = cv2.VideoCapture(US_DEVICE)
        if not cap.isOpened():
            raise RuntimeError(f"Cannot open US capture device {US_DEVICE}")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1024)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 768)
        fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        l, t, r, b = US_ROI
        dw, dh = int((b - t) * 1.333), b - t
        pygame.init()
        sw, sh = int(dw * DISPLAY_SCALE), int((dh + 60) * DISPLAY_SCALE)
        place_us_window(sw)
        screen = pygame.display.set_mode((sw, sh))
        pygame.display.set_caption("Ultrasound Image")
        wr = cv2.VideoWriter(f"us_normal_{stamp}.mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps, (dw, dh + 60))
        wr_raw = cv2.VideoWriter(f"us_normal_{stamp}_raw.mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps, (r - l, b - t))

        th = threading.Thread(target=control,
                              args=(rc, rr, fs, axis, f_off, t_off, args.hold, start, cam1, stamp),
                              daemon=True)
        th.start()
        last = 0
        while not S.done:
            ok, frame = cap.read()
            if not ok:
                continue
            us = cv2.resize(frame[t:b, l:r], (dw, dh))
            bright = float(us.mean())
            panel = np.zeros((60, dw, 3), np.uint8)
            colr = (0, 255, 0) if S.fn <= F_LIMIT else (0, 0, 255)
            cv2.putText(panel, f"{S.phase}  Fpress={S.fp:4.2f} N  |F|={S.fn:4.2f} N (max {F_LIMIT})",
                        (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colr, 1)
            cv2.putText(panel, f"lateral={S.fl:4.2f} N  |T|={S.tn:.3f} Nm  img mean {bright:5.1f}",
                        (8, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            out = np.vstack([us, panel])
            rgb = cv2.cvtColor(cv2.resize(out, (sw, sh)), cv2.COLOR_BGR2RGB)
            screen.blit(pygame.image.frombuffer(rgb.tobytes(), (sw, sh), "RGB"), (0, 0))
            pygame.display.flip()
            if S.phase in ("SETTLE", "HOLD"):
                wr.write(out)
                wr_raw.write(np.ascontiguousarray(frame[t:b, l:r]))
            if time.time() - last > 1.0:
                last = time.time()
                print(f"  {S.phase:8s} Fpress={S.fp:4.2f} |F|={S.fn:4.2f} lateral={S.fl:4.2f} "
                      f"|T|={S.tn:.3f} US mean={bright:5.1f}", flush=True)
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT or (ev.type == pygame.KEYDOWN and ev.key in (pygame.K_q, pygame.K_ESCAPE)):
                    if not S.abort:
                        log("User abort")
                        S.abort = True
        wr.release()
        wr_raw.release()
        th.join(timeout=5)
        log("Finished")
    except KeyboardInterrupt:
        S.abort = True
        log("Interrupted")
    except Exception as e:
        S.abort = True
        log(f"ERROR: {e}")
        # if we already moved, go back to start
        try:
            if rc is not None and rr is not None and S.phase == "INIT":
                pose = rr.getActualTCPPose()
                axis = Rot.from_rotvec(pose[3:]).as_matrix()[:, 2]
                rc.moveL(list(np.array(pose[:3]) - axis * 0.03) + list(pose[3:]), 0.02, 0.1)
                rc.moveL(start, 0.03, 0.2)
                log("Returned to start after error")
        except Exception as e2:
            log(f"Return after error failed: {e2}")
    finally:
        if cap is not None:
            cap.release()
        pygame.quit()
        if fs is not None:
            fs.stop()
        if cam1 is not None:
            cam1.stop()
        if rc is not None:
            try:
                rc.stopScript()
            except Exception:
                pass
            rc.disconnect()
        if rr is not None:
            rr.disconnect()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--u", type=int, default=None,
                    help="target pixel u in camera1 (1280x720) at start pose; default: detect the gel")
    ap.add_argument("--v", type=int, default=None)
    ap.add_argument("--hold", type=float, default=15.0)
    main(ap.parse_args())
