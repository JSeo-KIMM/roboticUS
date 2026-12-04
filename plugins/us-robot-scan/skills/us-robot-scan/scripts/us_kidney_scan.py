"""
Kidney search sweep on the prone phantom (paravertebral, cranio-caudal).

Anatomy used
  - Prone: back up. Spine = bright line along the phantom (camera1 image row ~180).
  - Head = KYOTO KAGAKU band side (ribs slope caudally away from the spine);
    caudal = robot -X. The side nearer the robot/probe is the patient's LEFT.
  - Kidney: retroperitoneal, ~4-8 cm lateral to the midline, upper pole under the
    11th-12th ribs, lower pole ~L3. Sweep a line LAT cm lateral to the spine from
    S0 (cranial, under the last ribs) to S1 (caudal).

Sequence
  1. camera1 color+depth at the start pose -> spine line (base frame), lateral direction,
     surface points along the sweep, skin normal (plane fit around the sweep middle).
     Plan figure saved: us_kidney_<time>_plan.png
  2. Orient the probe to the normal, move above the sweep start, zero the FT sensor.
  3. Approach along the probe axis, settle at F_TARGET, sweep with force control,
     record ultrasound video + per-frame tip position CSV.
  4. Retract along the probe axis, return to the start pose.

Run:  conda run -n USRobot python us_kidney_scan.py [--lat 0.06 --s0 -0.04 --s1 0.08 --speed 0.004]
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
from aft200_sensor import c_AFT200ForceSensor

F_MIN_SCAN = 1.2
NORMAL_FIT_R = 0.04
SPINE_ROWS = (140, 230)      # camera1 rows searched for the spine line
SPINE_COLS = (480, 1020)


def log(m):
    print(f"[{time.strftime('%H:%M:%S')}] {m}", flush=True)


def find_spine(col, pb, m):
    L = cv2.GaussianBlur(cv2.cvtColor(col, cv2.COLOR_BGR2LAB)[..., 0].astype(float), (0, 0), 3)
    pts, uv = [], []
    for u in range(SPINE_COLS[0], SPINE_COLS[1], 20):
        v = SPINE_ROWS[0] + int(np.argmax(L[SPINE_ROWS[0]:SPINE_ROWS[1], u]))
        if m[v, u]:
            pts.append(pb[v, u])
            uv.append((u, v))
    if len(pts) < 8:
        raise RuntimeError("spine line not found")
    pts = np.array(pts)
    c = pts.mean(0)
    _, _, Vt = np.linalg.svd(pts - c, full_matrices=False)
    s = Vt[0] if Vt[0] @ (pts[-1] - pts[0]) > 0 else -Vt[0]     # toward camera1 +u = caudal
    sh = np.array([s[0], s[1], 0.0])
    sh /= np.linalg.norm(sh)
    lat = np.cross([0, 0, 1.0], sh)
    probe_side = pb[350, 800] - c                                  # camera1 lower half = probe side
    lat = lat if lat @ probe_side > 0 else -lat
    return c, s, lat, uv


def surface_at(pb, m, q, r=0.005):
    """Surface height under the base-frame XY of q (median of depth points within r;
    r grows up to 15 mm when gel glints leave holes in the depth image)."""
    P = pb[m]
    d = np.linalg.norm(P[:, :2] - q[:2], axis=1)
    for rr in (r, 0.01, 0.015):
        sel = d < rr
        if sel.sum() >= 20:
            return np.array([q[0], q[1], np.median(P[sel, 2])])
    raise RuntimeError(f"no surface depth near {np.round(q, 3)}")


def project(pts, K, pose):
    fx, fy, cx, cy = K
    R_cb = Rot.from_rotvec(pose[3:]).as_matrix() @ U.R_TC
    pc = (np.atleast_2d(pts) - np.array(pose[:3])) @ R_cb + U.PF_CAM
    return np.stack([fx * pc[:, 0] / pc[:, 2] + cx, fy * pc[:, 1] / pc[:, 2] + cy], 1).astype(int)


class St:
    phase = "INIT"
    fp = fn = tn = fl = 0.0
    prog = 0.0
    tip = np.zeros(3)
    abort = False
    done = False
    fmax = 0.0


S = St()


def control(rc, rr, fs, axis, tdir, length, f_off, t_off, start_pose, speed, hold=0.0):
    f_filt = np.zeros(3)
    t_filt = np.zeros(3)
    cnt = 0
    settle_t0 = band_t0 = None
    tip0 = U.tip_of(rr.getActualTCPPose())
    scan_tip0 = None
    hold_t0 = None
    S.phase = "APPROACH"
    log("Approach along probe axis")
    try:
        while not S.abort:
            t0 = rc.initPeriod()
            f_filt = U.LPF_ALPHA * (np.array(fs.get_raw_force()) - f_off) + (1 - U.LPF_ALPHA) * f_filt
            t_filt = U.LPF_ALPHA * (np.array(fs.get_torque()) - t_off) + (1 - U.LPF_ALPHA) * t_filt
            fn, tn, fp = float(np.linalg.norm(f_filt)), float(np.linalg.norm(t_filt)), float(-f_filt[2])
            S.fp, S.fn, S.tn, S.fl = fp, fn, tn, float(np.hypot(*f_filt[:2]))
            pose = rr.getActualTCPPose()
            tip = U.tip_of(pose)
            S.tip = tip
            if fn > U.F_ABORT or tn > U.T_ABORT:
                log(f"ABORT: |F|={fn:.2f} N |T|={tn:.2f} Nm")
                S.abort = True
                break
            v = np.zeros(3)
            if S.phase == "APPROACH":
                cnt = cnt + 1 if fp >= U.F_CONTACT else 0
                if cnt >= U.CONTACT_CYCLES:
                    log(f"Contact (Fpress={fp:.2f} N) tip={np.round(tip, 4)}")
                    S.phase, settle_t0 = "SETTLE", time.time()
                elif np.dot(tip - tip0, axis) > U.STANDOFF + U.MAX_TRAVEL:
                    log("ABORT: no contact within max travel")
                    S.abort = True
                    break
                else:
                    v = axis * U.APPROACH_SPEED
            else:
                if fn > U.F_LIMIT:
                    v = -axis * U.RETREAT_SPEED
                else:
                    v = axis * float(np.clip(U.KP_FORCE * (U.F_TARGET - fp), -U.V_MAX, U.V_MAX))
                S.fmax = max(S.fmax, fn)
            if S.phase == "SETTLE":
                band_t0 = (band_t0 or time.time()) if abs(fp - U.F_TARGET) < U.F_BAND else None
                if time.time() - settle_t0 > U.SETTLE_TIMEOUT:
                    log("ABORT: could not settle")
                    S.abort = True
                    break
                if band_t0 and time.time() - band_t0 > 1.0:
                    S.phase, scan_tip0 = "SCAN", tip.copy()
                    log(f"Settled {fp:.2f} N. Sweeping {length*100:.1f} cm")
            if S.phase == "SCAN":
                d = float(np.dot(tip - scan_tip0, tdir))
                S.prog = d / length
                if d >= length:
                    log(f"Sweep complete (max |F|={S.fmax:.2f} N)")
                    if hold <= 0:
                        break
                    S.phase, hold_t0 = "HOLD", time.time()
                    log(f"Holding {hold:.0f} s at tip {np.round(tip, 4)}")
                elif fp >= F_MIN_SCAN and fn <= U.F_LIMIT:
                    v = v + tdir * speed
            if S.phase == "HOLD" and time.time() - hold_t0 >= hold:
                log(f"Hold complete (max |F|={S.fmax:.2f} N)")
                break
            rc.speedL(list(v) + [0, 0, 0], 0.1, U.DT)
            rc.waitPeriod(t0)
    except Exception as e:
        log(f"Control error: {e}")
        S.abort = True
    finally:
        rc.speedStop(0.5)
    S.phase = "RETURN"
    try:
        pose = rr.getActualTCPPose()
        back = list(np.array(pose[:3]) - axis * U.RETRACT) + list(pose[3:])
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


def main(a):
    rc = rr = fs = cap = cam1 = None
    stamp = time.strftime("%Y%m%d_%H%M%S")
    tag = f"us_kidney_{stamp}"
    moved = False
    start = None
    try:
        rr = rtde_receive.RTDEReceiveInterface(U.ROBOT_IP)
        rc = rtde_control.RTDEControlInterface(U.ROBOT_IP)
        start = rr.getActualTCPPose()
        log(f"Start pose: {np.round(start, 4)}")
        cam1 = U.Cam1()
        col, dep = cam1.grab()
        pb, m = U.depth_to_base(dep, cam1.K, start)

        # 1. plan
        c, s, lat, spine_uv = find_spine(col, pb, m)
        log(f"Spine center {np.round(c, 4)}, caudal dir {np.round(s, 3)}, lateral dir {np.round(lat, 3)}")
        A = surface_at(pb, m, c + s * a.s0 + lat * a.lat)
        B = surface_at(pb, m, c + s * a.s1 + lat * a.lat)
        M = surface_at(pb, m, (A + B) / 2)
        _, n, res = U.fit_plane(pb[m], M, NORMAL_FIT_R)
        tilt = np.degrees(np.arccos(n[2]))
        log(f"Sweep A={np.round(A, 4)} -> B={np.round(B, 4)}, normal {np.round(n, 3)} tilt {tilt:.1f} deg")
        if tilt > U.MAX_TILT_DEG:
            raise RuntimeError("tilt too large")
        R_new = U.align_rot(Rot.from_rotvec(start[3:]).as_matrix(), n)
        axis = R_new[:, 2]
        tdir = (B - A) - axis * np.dot(B - A, axis)
        length = float(np.linalg.norm(tdir))
        tdir /= length

        # plan figure
        vis = col.copy()
        for (u, v) in spine_uv:
            cv2.circle(vis, (u, v), 4, (0, 255, 255), -1)
        sp = project(np.array([c + s * t for t in (-0.12, 0.14)]), cam1.K, start)
        cv2.line(vis, tuple(sp[0]), tuple(sp[1]), (0, 255, 255), 2)
        path = project(np.array([A + (B - A) * t for t in np.linspace(0, 1, 20)]), cam1.K, start)
        cv2.polylines(vis, [path.reshape(-1, 1, 2)], False, (0, 255, 0), 3)
        cv2.circle(vis, tuple(path[0]), 9, (0, 255, 0), -1)
        cv2.arrowedLine(vis, tuple(path[-3]), tuple(path[-1]), (0, 255, 0), 3, tipLength=0.5)
        nv = project(np.array([M, M + n * 0.04]), cam1.K, start)
        cv2.arrowedLine(vis, tuple(nv[0]), tuple(nv[1]), (255, 0, 255), 3, tipLength=0.3)
        for k, line in enumerate([
                "yellow: spine (midline)   green: sweep path (start dot -> caudal)",
                f"path {a.lat*100:.0f} cm lateral (patient LEFT), {a.s0*100:+.0f}..{a.s1*100:+.0f} cm along spine",
                f"magenta: skin normal [{n[0]:.2f},{n[1]:.2f},{n[2]:.2f}] tilt {tilt:.1f} deg",
                "head = KYOTO KAGAKU band side (left), caudal = robot -X"]):
            cv2.putText(vis, line, (20, 40 + 32 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 5)
            cv2.putText(vis, line, (20, 40 + 32 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.imwrite(f"{tag}_plan.png", vis)
        log(f"Plan figure: {tag}_plan.png")

        # 2. orient + move above the start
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
        fb, tb = [], []
        t0 = time.time()
        while time.time() - t0 < 1.0:
            fb.append(fs.get_raw_force())
            tb.append(fs.get_torque())
            time.sleep(0.005)
        f_off, t_off = np.mean(fb, 0), np.mean(tb, 0)
        log("FT zeroed in the tilted pose")

        # 3. display + record
        cap = cv2.VideoCapture(U.US_DEVICE)
        if not cap.isOpened():
            raise RuntimeError(f"Cannot open US capture device {U.US_DEVICE}")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1024)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 768)
        fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        l, t, r, b = U.US_ROI
        dw, dh = int((b - t) * 1.333), b - t
        sw, sh = int(dw * U.DISPLAY_SCALE), int((dh + 60) * U.DISPLAY_SCALE)
        pygame.init()
        U.place_us_window(sw)
        screen = pygame.display.set_mode((sw, sh))
        pygame.display.set_caption("Ultrasound Image")
        wr = cv2.VideoWriter(f"{tag}.mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps, (dw, dh + 60))
        wr_raw = cv2.VideoWriter(f"{tag}_raw.mp4", cv2.VideoWriter_fourcc(*"mp4v"), fps, (r - l, b - t))
        fcsv = open(f"{tag}_frames.csv", "w", newline="")
        cw = csv.writer(fcsv)
        cw.writerow(["frame", "time", "phase", "progress", "sweep_cm", "tip_x", "tip_y", "tip_z", "Fpress", "F_norm", "us_mean"])

        th = threading.Thread(target=control, args=(rc, rr, fs, axis, tdir, length, f_off, t_off, start, a.speed, a.hold),
                              daemon=True)
        th.start()
        last, k = 0, 0
        last_hold = None
        while not S.done:
            ok, frame = cap.read()
            if not ok:
                continue
            us = cv2.resize(frame[t:b, l:r], (dw, dh))
            bright = float(us.mean())
            panel = np.zeros((60, dw, 3), np.uint8)
            colr = (0, 255, 0) if S.fn <= U.F_LIMIT else (0, 0, 255)
            cv2.putText(panel, f"{S.phase}  Fpress={S.fp:4.2f} N  |F|={S.fn:4.2f} N (max {U.F_LIMIT})",
                        (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colr, 1)
            cv2.putText(panel, f"sweep {S.prog*length*100:5.1f}/{length*100:.1f} cm  img mean {bright:5.1f}",
                        (8, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            out = np.vstack([us, panel])
            rgb = cv2.cvtColor(cv2.resize(out, (sw, sh)), cv2.COLOR_BGR2RGB)
            screen.blit(pygame.image.frombuffer(rgb.tobytes(), (sw, sh), "RGB"), (0, 0))
            pygame.display.flip()
            if S.phase == "HOLD":
                last_hold = frame[t:b, l:r].copy()
            if S.phase in ("SETTLE", "SCAN", "HOLD"):
                wr.write(out)
                wr_raw.write(np.ascontiguousarray(frame[t:b, l:r]))
                cw.writerow([k, f"{time.time():.3f}", S.phase, f"{S.prog:.4f}", f"{S.prog*length*100:.2f}",
                             *[f"{x:.4f}" for x in S.tip], f"{S.fp:.2f}", f"{S.fn:.2f}", f"{bright:.1f}"])
                k += 1
            if time.time() - last > 1.0:
                last = time.time()
                print(f"  {S.phase:8s} Fpress={S.fp:4.2f} |F|={S.fn:4.2f} lateral={S.fl:4.2f} "
                      f"sweep={S.prog*length*100:5.1f} cm US mean={bright:5.1f}", flush=True)
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT or (ev.type == pygame.KEYDOWN and ev.key in (pygame.K_q, pygame.K_ESCAPE)):
                    if not S.abort:
                        log("User abort")
                        S.abort = True
        wr.release()
        wr_raw.release()
        fcsv.close()
        if last_hold is not None:
            cv2.imwrite(f"{tag}_hold_last.png", last_hold)
            log(f"Ultrasound image at the hold position: {tag}_hold_last.png")
        th.join(timeout=5)
        log(f"Finished. Files: {tag}*")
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
    ap.add_argument("--lat", type=float, default=0.06, help="m lateral to the spine (patient left)")
    ap.add_argument("--s0", type=float, default=-0.04, help="m along the spine (caudal +) sweep start")
    ap.add_argument("--s1", type=float, default=0.08, help="m along the spine sweep end")
    ap.add_argument("--speed", type=float, default=0.004, help="m/s sweep speed")
    ap.add_argument("--hold", type=float, default=0.0, help="s to hold contact at the sweep end")
    main(ap.parse_args())
