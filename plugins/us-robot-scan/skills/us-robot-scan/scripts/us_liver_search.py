"""
Liver lesion search (supine phantom): force-controlled straight sweep between two surface
points with the probe perpendicular to the skin, recorded with tip positions; or hold at a
point until told to stop.

Modes
  sweep : approach (x0,y0) -> slide to (x1,y1) in contact -> return to start
  hold  : approach (x,y) and hold until the file STOP_HOLD appears (or --hold-max s) -> return

--rot rotates the probe about its own axis (deg) before approach (0: image lateral = robot +Y).
--plan-only: compute target/normal, save the plan figure, run precheck, do not move.

--end-hold (sweep): stay at the end point until STOP_HOLD (or --hold-max s). Use it to revisit a
  target found in a sweep: start 1.5-2 cm before it on the same line, with the SAME --normal-at as
  the sweep, so the gel is dragged along and the image plane is the same.
Dark image while holding (sector mean < --bright-min): press harder in 0.3 N steps up to
  --push-max, but never while |F| > --push-fn-max (slopes add side force).
Detected round lesions are drawn on the live image, logged to <tag>_lesions.csv and saved as
  <tag>_lesion_hyper_x<mm>_y<mm>.png.

Run:
  python us_liver_search.py sweep --x0 0.09 --y0 -0.35 --x1 0.165 --y1 -0.35 --force 1.2
  python us_liver_search.py sweep --x0 0.106 --y0 -0.35 --x1 0.120 --y1 -0.35 \
         --normal-at 0.1275 -0.35 --force 1.2 --end-hold --hold-max 10
  python us_liver_search.py hold --x 0.12 --y -0.35 --hold-max 600     # stop: touch STOP_HOLD
"""
import argparse
import csv
import os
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
import us_kidney_views as KV
from aft200_sensor import c_AFT200ForceSensor
import lesion_detect as LD

S = KV.S
log = KV.log
STOP_FILE = "STOP_HOLD"


def hold_until_stop(robot, rc, a):
    """Hold in contact until STOP_FILE. If the image is dark (gel wiped off), push harder along
    the probe axis (= skin normal) in steps, up to --push-max N (|F| > F_LIMIT still retreats)."""
    log(f"HOLD until {STOP_FILE} exists (max {a.hold_max:.0f} s), bright target {a.bright_min}")
    axis = robot.axis()
    S.phase = "HOLD"
    t_end = time.time() + a.hold_max
    t_check = time.time() + 2.0
    while not S.abort and time.time() < t_end and not os.path.exists(STOP_FILE):
        t0 = rc.initPeriod()
        fp, fn, tip = robot.read()
        if time.time() > t_check:
            t_check = time.time() + 2.0
            b = getattr(S, "bright", 99.0)
            if S.phase == "PUSH" and S.fn > a.push_fn_max:
                # on a slope the side force adds up: back off instead of pushing harder
                robot.f_target = max(a.force, robot.f_target - 0.3)
                log(f"|F| {S.fn:.2f} N > {a.push_fn_max} N -> press back to {robot.f_target:.1f} N "
                    "(dark image here is probably the contact angle, not the gel)")
            elif b < a.bright_min and robot.f_target < a.push_max - 1e-6 and S.fn < a.push_fn_max - 0.3:
                robot.f_target = min(a.push_max, robot.f_target + 0.3)
                S.phase = "PUSH"
                log(f"image dark (bright {b:.1f}) -> push {robot.f_target:.1f} N")
            elif b >= a.bright_min and S.phase == "PUSH":
                S.phase = "HOLD"
                log(f"image OK (bright {b:.1f}) at {robot.f_target:.1f} N")
        robot.step(robot.force_v(axis, fp, fn), t0)
    rc.speedStop(0.5)


def control(robot, rc, rr, start, a, d, dist):
    try:
        robot.approach_settle()
        if a.mode == "sweep":
            if a.pre_hold > 0:
                robot.hold(a.pre_hold, "HOLD0")
            log(f"Sweep {dist*100:.1f} cm")
            robot.slide(d, dist, "SWEEP")
            if a.end_hold:
                hold_until_stop(robot, rc, a)
            elif a.post_hold > 0:
                robot.hold(a.post_hold, "HOLD1")
        else:
            hold_until_stop(robot, rc, a)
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
    rc = rr = fs = cap = cam1 = None
    stamp = time.strftime("%Y%m%d_%H%M%S")
    tag = f"us_liver_{a.mode}_{a.tag + '_' if a.tag else ''}{stamp}"
    start = None
    moved = False
    if os.path.exists(STOP_FILE):
        os.remove(STOP_FILE)
    try:
        rr = rtde_receive.RTDEReceiveInterface(U.ROBOT_IP)
        rc = rtde_control.RTDEControlInterface(U.ROBOT_IP)
        start = rr.getActualTCPPose()
        cam1 = U.Cam1()
        col, dep = cam1.grab()
        pb, m = U.depth_to_base(dep, cam1.K, start)
        if a.mode == "sweep":
            A = KS.surface_at(pb, m, np.array([a.x0, a.y0, 0.0]))
            B = KS.surface_at(pb, m, np.array([a.x1, a.y1, 0.0]))
        else:
            A = B = KS.surface_at(pb, m, np.array([a.x, a.y, 0.0]))
        if a.normal_at is not None:
            Mn = KS.surface_at(pb, m, np.array([a.normal_at[0], a.normal_at[1], 0.0]))
        else:
            Mn = KS.surface_at(pb, m, (A + B) / 2)
        _, n, res = U.fit_plane(pb[m], Mn, KS.NORMAL_FIT_R)
        tilt = np.degrees(np.arccos(n[2]))
        log(f"Start {np.round(start, 4)}; A {np.round(A, 4)} B {np.round(B, 4)}; "
            f"normal {np.round(n, 3)} tilt {tilt:.1f} deg")
        if tilt > U.MAX_TILT_DEG:
            raise RuntimeError("tilt too large")
        R_new = U.align_rot(Rot.from_rotvec(start[3:]).as_matrix(), n)
        if a.rot:
            R_new = R_new @ Rot.from_euler("z", a.rot, degrees=True).as_matrix()
        axis = R_new[:, 2]
        d = (B - A) - axis * np.dot(B - A, axis)
        dist = float(np.linalg.norm(d))
        d = d / dist if dist > 1e-6 else d

        # plan figure
        vis = col.copy()
        pts = np.array([A + (B - A) * t for t in np.linspace(0, 1, 20)])
        path = KS.project(pts, cam1.K, start)
        cv2.polylines(vis, [path.reshape(-1, 1, 2)], False, (0, 255, 0), 3)
        cv2.circle(vis, tuple(path[0]), 9, (0, 255, 0), -1)
        nv = KS.project(np.array([Mn, Mn + n * 0.04]), cam1.K, start)
        cv2.arrowedLine(vis, tuple(nv[0]), tuple(nv[1]), (255, 0, 255), 3, tipLength=0.3)
        # image-plane lateral direction (tool y: image right = +tool y) at A
        ix = KS.project(np.array([A - R_new[:, 1] * 0.03, A + R_new[:, 1] * 0.03]), cam1.K, start)
        cv2.line(vis, tuple(ix[0]), tuple(ix[1]), (0, 200, 255), 2)
        for k, line in enumerate([
                f"{a.mode}: A ({A[0]:.3f},{A[1]:.3f}) -> B ({B[0]:.3f},{B[1]:.3f})  {dist*100:.1f} cm",
                f"normal [{n[0]:.2f},{n[1]:.2f},{n[2]:.2f}] tilt {tilt:.1f} deg  rot {a.rot:.0f}",
                "green: path (dot = start)  orange: image plane at start  magenta: normal"]):
            cv2.putText(vis, line, (20, 40 + 32 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 0, 0), 5)
            cv2.putText(vis, line, (20, 40 + 32 * k), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.imwrite(f"{tag}_plan.png", vis)
        log(f"Plan figure: {tag}_plan.png")

        plan = [U.flange_pose_for_tip(A + n * U.STANDOFF * 2, R_new),
                U.flange_pose_for_tip(A + n * U.STANDOFF, R_new),
                U.flange_pose_for_tip(A - n * 0.01, R_new),
                U.flange_pose_for_tip(B - n * 0.01, R_new),
                U.flange_pose_for_tip(B + n * U.STANDOFF, R_new)]
        KV.precheck(rc, plan, rr.getActualQ(), ["above A", "standoff A", "contact A", "contact B", "standoff B"])
        if a.plan_only:
            log("plan only: not moving")
            return

        moved = True
        rc.moveL(plan[0], 0.02, 0.1)
        rc.moveL(plan[1], 0.02, 0.1)
        fs = c_AFT200ForceSensor(channel=getattr(U, "CAN_CHANNEL", "can0"), calibration_samples=100)
        fs.start()
        t0 = time.time()
        while not fs.is_calibrated():
            if time.time() - t0 > 5:
                raise RuntimeError("AFT200 calibration timeout (no CAN data)")
            time.sleep(0.05)
        KV.SLIDE_SPEED = a.speed
        robot = KV.Robot(rc, rr, fs, a.force)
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
        cw.writerow(["frame", "time", "phase", "tip_x", "tip_y", "tip_z", "Fpress", "F_norm"])
        th = threading.Thread(target=control, args=(robot, rc, rr, start, a, d, dist), daemon=True)
        th.start()
        k, last, snapped, hold_k0 = 0, 0, False, None
        tracker = LD.LesionTracker()
        bmask = LD.sector_mask((rh, rw))
        bmask[:40] = False
        flog = open(f"{tag}_lesions.csv", "w", newline="")
        lw = csv.writer(flog)
        lw.writerow(["frame", "tip_x", "tip_y", "tip_z", "kind", "cx_px", "cy_px", "d_mm", "contrast"])
        best = {}
        while not S.done:
            ok, frame = cap.read()
            if not ok:
                continue
            roi = np.ascontiguousarray(frame[t:b, l:r])
            gsec = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)[bmask]
            S.bright = 0.8 * getattr(S, "bright", float(gsec.mean())) + 0.2 * float(gsec.mean())
            dets = []
            if S.phase not in ("INIT", "APPROACH", "RETURN"):
                dets = tracker.update(LD.detect_lesions(roi))
            us = cv2.resize(LD.draw_lesions(roi, dets), (dw, dh))
            panel = np.zeros((60, dw, 3), np.uint8)
            colr = (0, 255, 0) if S.fn <= U.F_LIMIT else (0, 0, 255)
            cv2.putText(panel, f"{S.phase}  Fpress={S.fp:4.2f} N (target {a.force})  |F|={S.fn:4.2f} N",
                        (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colr, 1)
            cv2.putText(panel, f"tip {np.round(S.tip*1000).astype(int)} mm  bright {getattr(S, 'bright', 0):.0f}",
                        (8, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            out = np.vstack([us, panel])
            rgb = cv2.cvtColor(cv2.resize(out, (sw, sh)), cv2.COLOR_BGR2RGB)
            screen.blit(pygame.image.frombuffer(rgb.tobytes(), (sw, sh), "RGB"), (0, 0))
            pygame.display.flip()
            if S.phase not in ("INIT", "APPROACH", "RETURN"):
                wr.write(out)
                wr_raw.write(roi)
                cw.writerow([k, f"{time.time():.3f}", S.phase, *[f"{x:.4f}" for x in S.tip],
                             f"{S.fp:.2f}", f"{S.fn:.2f}"])
                for d in dets:
                    lw.writerow([k, *[f"{x:.4f}" for x in S.tip], d["kind"], int(d["center"][0]),
                                 int(d["center"][1]), f"{d['d_mm']:.1f}", f"{d['contrast']:.2f}"])
                    key = (d["kind"], round(S.tip[0] * 100), round(S.tip[1] * 100))
                    if d["kind"] == "hyper" and d["score"] > best.get(key, (0,))[0]:
                        best[key] = (d["score"], k)
                        cv2.imwrite(f"{tag}_lesion_{d['kind']}_x{S.tip[0]*1000:.0f}_y{S.tip[1]*1000:.0f}.png",
                                    LD.draw_lesions(roi, dets))
                k += 1
                if S.phase in ("HOLD", "PUSH") and hold_k0 is None:
                    hold_k0 = k
                if hold_k0 is not None and not snapped and k - hold_k0 > 90:     # ~3 s after the hold starts
                    cv2.imwrite(f"{tag}_hold.png", roi)
                    log(f"Saved {tag}_hold.png")
                    snapped = True
            if time.time() - last > 1.0:
                last = time.time()
                print(f"  {S.phase:8s} Fpress={S.fp:4.2f} |F|={S.fn:4.2f} tip={np.round(S.tip, 4)}", flush=True)
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT or (ev.type == pygame.KEYDOWN and ev.key in (pygame.K_q, pygame.K_ESCAPE)):
                    if not S.abort:
                        log("User abort")
                        S.abort = True
        wr.release()
        wr_raw.release()
        fcsv.close()
        flog.close()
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
    ap.add_argument("mode", choices=["sweep", "hold"])
    ap.add_argument("--x0", type=float)
    ap.add_argument("--y0", type=float)
    ap.add_argument("--x1", type=float)
    ap.add_argument("--y1", type=float)
    ap.add_argument("--x", type=float)
    ap.add_argument("--y", type=float)
    ap.add_argument("--normal-at", type=float, nargs=2, default=None, help="X Y where the skin normal is fitted")
    ap.add_argument("--rot", type=float, default=0.0, help="deg, probe rotation about its axis")
    ap.add_argument("--force", type=float, default=1.0)
    ap.add_argument("--speed", type=float, default=0.003, help="m/s sweep speed")
    ap.add_argument("--pre-hold", type=float, default=1.0)
    ap.add_argument("--post-hold", type=float, default=1.0)
    ap.add_argument("--hold-max", type=float, default=300.0)
    ap.add_argument("--end-hold", action="store_true", help="sweep: hold at the end until STOP_HOLD")
    ap.add_argument("--bright-min", type=float, default=12.0, help="sector mean below this = poor coupling")
    ap.add_argument("--push-max", type=float, default=2.5, help="N, max press force when the image is dark")
    ap.add_argument("--push-fn-max", type=float, default=2.7, help="N, stop pushing when |F| exceeds this")
    ap.add_argument("--tag", default="")
    ap.add_argument("--plan-only", action="store_true")
    main(ap.parse_args())
