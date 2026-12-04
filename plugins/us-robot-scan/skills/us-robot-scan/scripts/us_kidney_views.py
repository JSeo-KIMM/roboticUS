"""
Find the (left) kidney on the prone phantom, show its SHORT-axis section, rotate the probe
90 deg about its own axis and show the LONG-axis section.

Sequence (one robot session)
  1. Plan: camera1 depth -> spine line, sweep path LAT lateral to the spine (us_kidney_scan.py).
     Orient the probe to the skin normal, zero the FT sensor, approach, settle.
  2. SEARCH: sweep cranio-caudally; every frame is run through kidney_detect.detect_kidney and
     the tip position of the best-scoring frame is kept.
  3. GOTO: slide back (in contact) to that position.
  4. CENTER: measure the kidney x in the image, slide JOG mm along the image-plane direction,
     measure again (gives sign and px/m), then slide so the kidney is at the image center.
  5. SHORT: hold --view-time s (recorded, snapshot saved).
  6. ROTATE: retract RETRACT_ROT along the axis, rotate 90 deg about the probe axis (tip stays),
     re-zero FT, approach, settle.
  7. LONG: hold --view-time s (recorded, snapshot saved).
  8. Retract and return to the start pose.

Contact force target is low (--force, default 0.5 N); |F| > 3 N still retreats, > 5 N aborts.

Run:  conda run -n USRobot python us_kidney_views.py [--force 0.5 --view-time 10]
"""
import argparse
import csv
import threading
import time

import cv2
import numpy as np
import pygame
import rtde_control
import rtde_receive
from scipy.spatial.transform import Rotation as Rot

import us_normal as U
import us_kidney_scan as KS
from kidney_detect import detect_kidney, draw_kidney
from aft200_sensor import c_AFT200ForceSensor

# low-force contact settings
F_CONTACT = 0.35
CONTACT_CYCLES = 25
F_MIN_SLIDE = 0.25
SLIDE_SPEED = 0.004
SCORE_OK = 15.0
MM_PER_PX = U.CFG["ultrasound"].get("mm_per_px", 0.377) * 1e-3   # ROI image scale
JOG = 0.008                   # m, centering probe move
MAX_CENTER_MOVE = 0.025
RETRACT_ROT = 0.015


def log(m):
    print(f"[{time.strftime('%H:%M:%S')}] {m}", flush=True)


class Shared:
    def __init__(self):
        self.lock = threading.Lock()
        self.phase = "INIT"
        self.fp = self.fn = self.fl = 0.0
        self.tip = np.zeros(3)
        self.abort = False
        self.done = False
        self.fmax = 0.0
        self.det = []          # (t, score, cx, cy, tip)
        self.msg = ""
        self.snap_request = None


S = Shared()


class Robot:
    """Force-controlled motions along/around the probe axis (runs in the control thread)."""

    def __init__(self, rc, rr, fs, f_target):
        self.rc, self.rr, self.fs = rc, rr, fs
        self.f_target = f_target
        self.f_off = np.zeros(3)
        self.t_off = np.zeros(3)
        self.f_filt = np.zeros(3)

    def zero_ft(self):
        fb, tb = [], []
        t0 = time.time()
        while time.time() - t0 < 1.0:
            fb.append(self.fs.get_raw_force())
            tb.append(self.fs.get_torque())
            time.sleep(0.005)
        self.f_off, self.t_off = np.mean(fb, 0), np.mean(tb, 0)
        self.f_filt[:] = 0

    def axis(self):
        return Rot.from_rotvec(self.rr.getActualTCPPose()[3:]).as_matrix()[:, 2]

    def read(self):
        f = np.array(self.fs.get_raw_force()) - self.f_off
        self.f_filt = U.LPF_ALPHA * f + (1 - U.LPF_ALPHA) * self.f_filt
        tq = np.array(self.fs.get_torque()) - self.t_off
        fn = float(np.linalg.norm(self.f_filt))
        fp = float(-self.f_filt[2])
        pose = self.rr.getActualTCPPose()
        tip = U.tip_of(pose)
        S.fp, S.fn, S.fl, S.tip = fp, fn, float(np.hypot(*self.f_filt[:2])), tip
        S.fmax = max(S.fmax, fn) if S.phase not in ("APPROACH",) else S.fmax
        if fn > U.F_ABORT or np.linalg.norm(tq) > U.T_ABORT:
            raise RuntimeError(f"force/torque limit: |F|={fn:.2f} N |T|={np.linalg.norm(tq):.2f} Nm")
        return fp, fn, tip

    def force_v(self, axis, fp, fn):
        if fn > U.F_LIMIT:
            return -axis * U.RETREAT_SPEED
        return axis * float(np.clip(U.KP_FORCE * (self.f_target - fp), -U.V_MAX, U.V_MAX))

    def step(self, v, t0):
        self.rc.speedL(list(v) + [0, 0, 0], 0.1, U.DT)
        self.rc.waitPeriod(t0)

    def approach_settle(self):
        axis = self.axis()
        tip0 = U.tip_of(self.rr.getActualTCPPose())
        S.phase = "APPROACH"
        cnt = 0
        while not S.abort:
            t0 = self.rc.initPeriod()
            fp, fn, tip = self.read()
            cnt = cnt + 1 if fp >= F_CONTACT else 0
            if cnt >= CONTACT_CYCLES:
                break
            if np.dot(tip - tip0, axis) > U.STANDOFF + U.MAX_TRAVEL:
                raise RuntimeError("no contact within max travel")
            self.step(axis * U.APPROACH_SPEED, t0)
        log(f"Contact at tip {np.round(S.tip, 4)}")
        S.phase = "SETTLE"
        # at low force the sensor noise (~0.3 N) is as large as the band, so judge the
        # 1 s moving average instead of every sample
        t_start, hist = time.time(), []
        while not S.abort:
            t0 = self.rc.initPeriod()
            fp, fn, tip = self.read()
            hist.append(fp)
            hist = hist[-125:]
            if time.time() - t_start > 1.5 and abs(np.mean(hist) - self.f_target) < 0.15:
                break
            if time.time() - t_start > U.SETTLE_TIMEOUT:
                raise RuntimeError("could not settle")
            self.step(self.force_v(axis, fp, fn), t0)
        log(f"Settled at {S.fp:.2f} N")

    def slide(self, direction, dist, phase, on_step=None):
        """Move `dist` along `direction` (projected perpendicular to the probe axis) in contact."""
        axis = self.axis()
        d = direction - axis * np.dot(direction, axis)
        d /= np.linalg.norm(d)
        tip0 = U.tip_of(self.rr.getActualTCPPose())
        S.phase = phase
        while not S.abort:
            t0 = self.rc.initPeriod()
            fp, fn, tip = self.read()
            done = float(np.dot(tip - tip0, d))
            if on_step:
                on_step(done)
            if done >= dist:
                break
            v = self.force_v(axis, fp, fn)
            if fp >= F_MIN_SLIDE and fn <= U.F_LIMIT:
                v = v + d * SLIDE_SPEED
            self.step(v, t0)
        self.rc.speedStop(0.5)

    def hold(self, seconds, phase):
        axis = self.axis()
        S.phase = phase
        t_end = time.time() + seconds
        while not S.abort and time.time() < t_end:
            t0 = self.rc.initPeriod()
            fp, fn, tip = self.read()
            self.step(self.force_v(axis, fp, fn), t0)
        self.rc.speedStop(0.5)

    def retract(self, dist, acc=0.1):
        self.rc.speedStop(0.5)
        pose = self.rr.getActualTCPPose()
        ax = Rot.from_rotvec(pose[3:]).as_matrix()[:, 2]
        self.rc.moveL(list(np.array(pose[:3]) - ax * dist) + list(pose[3:]), 0.02, acc)

    def rotate_about_axis(self, deg):
        pose = self.rr.getActualTCPPose()
        R = Rot.from_rotvec(pose[3:]).as_matrix()
        tip = U.tip_of(pose)
        R2 = R @ Rot.from_euler("z", deg, degrees=True).as_matrix()
        self.rc.moveL(U.flange_pose_for_tip(tip, R2), 0.02, 0.1)


def precheck(rc, poses, qnear, names):
    """Refuse to move if any planned flange pose is outside the controller safety limits
    or has no IK solution near the current configuration."""
    for pose, name in zip(poses, names):
        if not rc.isPoseWithinSafetyLimits(pose):
            raise RuntimeError(f"precheck: pose '{name}' outside safety limits")
        q = rc.getInverseKinematics(pose, qnear)
        if not q or not rc.isJointsWithinSafetyLimits(q):
            raise RuntimeError(f"precheck: pose '{name}' has no valid joint solution")
        dq = np.degrees(np.max(np.abs(np.array(q) - np.array(qnear))))
        if dq > 120:
            raise RuntimeError(f"precheck: pose '{name}' needs a {dq:.0f} deg joint change")
    log(f"precheck OK ({len(poses)} poses)")


def kidney_x(since, min_frames=8):
    """Median kidney (x, score) from detections newer than `since`."""
    with S.lock:
        d = [(s, cx) for (t, s, cx, cy, tip) in S.det if t >= since and s >= SCORE_OK]
    if len(d) < min_frames:
        return None
    return float(np.median([c for _, c in d])), float(np.median([s for s, _ in d]))


def control(robot, rc, rr, start, axis0, tdir, length, a, img_w):
    try:
        robot.approach_settle()
        # --- SEARCH sweep ---
        log(f"SEARCH: sweeping {length*100:.1f} cm")
        t_search = time.time()
        robot.slide(tdir, length, "SEARCH")
        if a.search_only:
            log("Search only: done")
            raise StopIteration
        with S.lock:
            hits = [(s, tip) for (t, s, cx, cy, tip) in S.det if t >= t_search and s >= SCORE_OK]
            n_det = len([1 for (t, s, *_r) in S.det if t >= t_search])
        if not hits:
            raise RuntimeError(f"kidney not detected during the search sweep ({n_det} frames analysed)")
        # best position = score-weighted mean of the top 10 % detections along the sweep
        hits.sort(key=lambda h: -h[0])
        top = hits[:max(5, len(hits) // 10)]
        w = np.array([h[0] for h in top])
        best_tip = (np.array([h[1] for h in top]) * w[:, None]).sum(0) / w.sum()
        log(f"Kidney found: {len(hits)} frames, best score {top[0][0]:.0f}, position {np.round(best_tip, 4)}")
        # --- GOTO (slide back) ---
        back = best_tip - S.tip
        back_dist = float(np.linalg.norm(back - axis0 * np.dot(back, axis0)))
        if back_dist > 0.002:
            robot.slide(back, back_dist, "GOTO")
        # --- CENTER in the image plane ---
        robot.hold(1.5, "CENTER")
        m0 = kidney_x(time.time() - 1.2)
        e_img = np.cross(robot.axis(), tdir)              # image plane is transverse to the sweep
        if m0 is None:
            log("Centering skipped: kidney not detected at the best position")
        else:
            robot.slide(e_img, JOG, "CENTER")
            robot.hold(1.5, "CENTER")
            m1 = kidney_x(time.time() - 1.2)
            if m1 is None:
                log("Centering skipped: kidney lost after jog")
            else:
                slope = (m1[0] - m0[0]) / JOG                  # px per m along e_img
                if abs(slope) < 0.3 / MM_PER_PX:              # expected |slope| ~ 1/MM_PER_PX px/m
                    log(f"Centering skipped: jog moved kidney only {m1[0]-m0[0]:.1f} px")
                else:
                    corr = float(np.clip(-(m1[0] - img_w / 2) / slope, -MAX_CENTER_MOVE, MAX_CENTER_MOVE))
                    log(f"Kidney x {m0[0]:.0f} -> {m1[0]:.0f} px after {JOG*1000:.0f} mm; "
                        f"{slope*1e-3:.1f} px/mm; moving {corr*1000:+.1f} mm to center")
                    if abs(corr) > 0.001:
                        robot.slide(e_img * np.sign(corr), abs(corr), "CENTER")
        # --- SHORT axis ---
        log(f"SHORT axis view for {a.view_time:.0f} s")
        S.snap_request = ("short", time.time() + a.view_time - 0.5)
        robot.hold(a.view_time, "SHORT")
        # --- ROTATE 90 deg about the probe axis ---
        log("Rotating the probe 90 deg about its axis")
        S.phase = "ROTATE"
        robot.retract(RETRACT_ROT)
        robot.rotate_about_axis(90.0)
        time.sleep(0.3)
        robot.zero_ft()
        robot.approach_settle()
        # --- LONG axis ---
        log(f"LONG axis view for {a.view_time:.0f} s")
        S.snap_request = ("long", time.time() + a.view_time - 0.5)
        robot.hold(a.view_time, "LONG")
    except StopIteration:
        pass
    except Exception as e:
        log(f"ABORT: {e}")
        S.abort = True
    finally:
        try:
            rc.speedStop(0.5)
        except Exception:
            pass
    S.phase = "RETURN"
    try:
        robot.retract(U.RETRACT)
        pose = rr.getActualTCPPose()
        up = pose[:]
        up[2] = max(up[2], start[2])
        rc.moveL(up, 0.03, 0.1)
        rc.moveL(start, 0.03, 0.2)
        log(f"Returned to start: {np.round(rr.getActualTCPPose(), 4)}")
    except Exception as e:
        log(f"Return error: {e}")
    S.done = True


def main(a):
    U.F_TARGET = a.force
    rc = rr = fs = cap = cam1 = None
    stamp = time.strftime("%Y%m%d_%H%M%S")
    tag = f"us_kidney_views_{stamp}"
    start = None
    moved = False
    try:
        rr = rtde_receive.RTDEReceiveInterface(U.ROBOT_IP)
        rc = rtde_control.RTDEControlInterface(U.ROBOT_IP)
        start = rr.getActualTCPPose()
        log(f"Start pose: {np.round(start, 4)}  target force {a.force} N")
        cam1 = U.Cam1()
        view = start
        if abs(a.view_dy) > 0:
            view = start[:]
            view[1] += a.view_dy
            precheck(rc, [view], rr.getActualQ(), ["camera view"])
            moved = True
            rc.moveL(view, 0.03, 0.1)
            view = rr.getActualTCPPose()
        col, dep = cam1.grab()
        cv2.imwrite(f"{tag}_cam1_plan.png", col)
        pb, m = U.depth_to_base(dep, cam1.K, view)
        c, s, lat, _ = KS.find_spine(col, pb, m)
        A = KS.surface_at(pb, m, c + s * a.s0 + lat * a.lat)
        B = KS.surface_at(pb, m, c + s * a.s1 + lat * a.lat)
        M = KS.surface_at(pb, m, (A + B) / 2)
        _, n, _ = U.fit_plane(pb[m], M, KS.NORMAL_FIT_R)
        tilt = np.degrees(np.arccos(n[2]))
        log(f"Search path A={np.round(A, 4)} -> B={np.round(B, 4)}, normal {np.round(n, 3)} tilt {tilt:.1f}")
        if tilt > U.MAX_TILT_DEG:
            raise RuntimeError("tilt too large")
        R_new = U.align_rot(Rot.from_rotvec(start[3:]).as_matrix(), n)
        axis0 = R_new[:, 2]
        tdir = (B - A) - axis0 * np.dot(B - A, axis0)
        length = float(np.linalg.norm(tdir))
        tdir /= length
        R90 = R_new @ Rot.from_euler("z", 90, degrees=True).as_matrix()
        plan = [U.flange_pose_for_tip(A + n * U.STANDOFF * 2, R_new),
                U.flange_pose_for_tip(A - n * 0.01, R_new), U.flange_pose_for_tip(B - n * 0.01, R_new),
                U.flange_pose_for_tip(A - n * 0.01, R90), U.flange_pose_for_tip(B - n * 0.01, R90)]
        precheck(rc, plan, rr.getActualQ(), ["above A", "A contact", "B contact", "A rotated", "B rotated"])
        moved = True
        rc.moveL(U.flange_pose_for_tip(A + n * U.STANDOFF * 2, R_new), 0.02, 0.1)
        rc.moveL(U.flange_pose_for_tip(A + n * U.STANDOFF, R_new), 0.02, 0.1)
        fs = c_AFT200ForceSensor(channel=U.CAN_CHANNEL, calibration_samples=100)
        fs.start()
        t0 = time.time()
        while not fs.is_calibrated():
            if time.time() - t0 > 5:
                raise RuntimeError("AFT200 calibration timeout (no CAN data)")
            time.sleep(0.05)
        robot = Robot(rc, rr, fs, a.force)
        robot.zero_ft()
        log("FT zeroed")

        cap = cv2.VideoCapture(U.US_DEVICE)
        if not cap.isOpened():
            raise RuntimeError(f"Cannot open US capture device {U.US_DEVICE}")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1024)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 768)
        fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        l, t, r, b = U.US_ROI
        rw, rh = r - l, b - t
        dw, dh = int(rh * 1.333), rh
        sw, sh = int(dw * U.DISPLAY_SCALE), int((dh + 60) * U.DISPLAY_SCALE)
        pygame.init()
        U.place_us_window(sw)
        screen = pygame.display.set_mode((sw, sh))
        pygame.display.set_caption("Ultrasound Image")
        wr = cv2.VideoWriter(f"{tag}.mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps, (dw, dh + 60))
        wr_raw = cv2.VideoWriter(f"{tag}_raw.mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps, (rw, rh))
        fcsv = open(f"{tag}_frames.csv", "w", newline="")
        cw = csv.writer(fcsv)
        cw.writerow(["frame", "time", "phase", "tip_x", "tip_y", "tip_z", "Fpress", "F_norm",
                     "kidney_score", "kidney_x", "kidney_y"])

        th = threading.Thread(target=control, args=(robot, rc, rr, start, axis0, tdir, length, a, rw), daemon=True)
        th.start()
        k, last, det = 0, 0, None
        while not S.done:
            ok, frame = cap.read()
            if not ok:
                continue
            roi = np.ascontiguousarray(frame[t:b, l:r])
            rec = S.phase not in ("INIT", "APPROACH", "RETURN", "ROTATE")
            if rec and k % 2 == 0:
                det = detect_kidney(roi)
                with S.lock:
                    S.det.append((time.time(), 0.0 if det is None else det["score"],
                                  -1.0 if det is None else det["center"][0],
                                  -1.0 if det is None else det["center"][1], S.tip.copy()))
            if S.snap_request and time.time() >= S.snap_request[1]:
                name = S.snap_request[0]
                cv2.imwrite(f"{tag}_{name}_axis.png", roi)
                log(f"Saved {tag}_{name}_axis.png")
                S.snap_request = None
            view = roi.copy()
            if det is not None and det["score"] >= SCORE_OK and S.phase in ("SEARCH", "GOTO", "CENTER", "SHORT"):
                draw_kidney(view, det)
            us = cv2.resize(view, (dw, dh))
            panel = np.zeros((60, dw, 3), np.uint8)
            colr = (0, 255, 0) if S.fn <= U.F_LIMIT else (0, 0, 255)
            ks = 0.0 if det is None else det["score"]
            cv2.putText(panel, f"{S.phase}  Fpress={S.fp:4.2f} N (target {a.force})  |F|={S.fn:4.2f} N",
                        (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colr, 1)
            cv2.putText(panel, f"kidney score {ks:5.1f}  tip {np.round(S.tip*1000).astype(int)} mm",
                        (8, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            out = np.vstack([us, panel])
            rgb = cv2.cvtColor(cv2.resize(out, (sw, sh)), cv2.COLOR_BGR2RGB)
            screen.blit(pygame.image.frombuffer(rgb.tobytes(), (sw, sh), "RGB"), (0, 0))
            pygame.display.flip()
            if rec:
                wr.write(out)
                wr_raw.write(roi)
                cw.writerow([k, f"{time.time():.3f}", S.phase, *[f"{x:.4f}" for x in S.tip],
                             f"{S.fp:.2f}", f"{S.fn:.2f}", f"{ks:.1f}",
                             "" if det is None else f"{det['center'][0]:.1f}",
                             "" if det is None else f"{det['center'][1]:.1f}"])
                k += 1
            if time.time() - last > 1.0:
                last = time.time()
                print(f"  {S.phase:8s} Fpress={S.fp:4.2f} |F|={S.fn:4.2f} kidney={ks:5.1f}", flush=True)
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT or (ev.type == pygame.KEYDOWN and ev.key in (pygame.K_q, pygame.K_ESCAPE)):
                    if not S.abort:
                        log("User abort")
                        S.abort = True
        wr.release()
        wr_raw.release()
        fcsv.close()
        th.join(timeout=5)
        log(f"Finished (max |F|={S.fmax:.2f} N). Files: {tag}*")
    except KeyboardInterrupt:
        S.abort = True
        log("Interrupted")
    except Exception as e:
        S.abort = True
        log(f"ERROR: {e}")
        try:
            if moved and S.phase == "INIT" and rc is not None:
                pose = rr.getActualTCPPose()
                ax = Rot.from_rotvec(pose[3:]).as_matrix()[:, 2]
                rc.moveL(list(np.array(pose[:3]) - ax * 0.03) + list(pose[3:]), 0.02, 0.1)
                pose = rr.getActualTCPPose()
                if pose[2] < start[2]:
                    pose[2] = start[2]
                    rc.moveL(pose, 0.03, 0.1)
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
    ap.add_argument("--force", type=float, default=0.5, help="N, contact force target")
    ap.add_argument("--view-time", type=float, default=10.0, help="s, each view (short / long axis)")
    ap.add_argument("--lat", type=float, default=0.06)
    ap.add_argument("--s0", type=float, default=0.02, help="m along the spine, search start")
    ap.add_argument("--s1", type=float, default=0.10, help="m along the spine, search end")
    ap.add_argument("--view-dy", type=float, default=0.0, help="m, move along robot Y to take the planning image")
    ap.add_argument("--search-only", action="store_true", help="stop after the search sweep")
    main(ap.parse_args())
