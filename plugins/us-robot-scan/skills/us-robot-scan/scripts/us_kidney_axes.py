"""
Kidney short/long axis at a given position (prone phantom), using the force-controlled
motions of us_kidney_views.py.

Modes
  explore : probe rotated 90 deg (image plane cranio-caudal), lateral sweep along robot Y
            from --y0 to --y1 at x=--x. Recorded with tip positions -> pick the Y where the
            kidney long axis is largest.
  views   : at (--x, --y): SHORT axis hold --view-time s, rotate 90 deg, LONG axis hold.

The skin normal at the target is fitted from camera1 depth at the start pose.

Run:
  conda run -n USRobot python us_kidney_axes.py explore --x 0.095 --y0 -0.314 --y1 -0.264
  conda run -n USRobot python us_kidney_axes.py views   --x 0.095 --y -0.29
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
import us_kidney_views as KV
from aft200_sensor import c_AFT200ForceSensor

S = KV.S
log = KV.log


def control(robot, rc, rr, start, a):
    try:
        if a.mode == "explore":
            robot.rotate_about_axis(90.0)
            time.sleep(0.3)
            robot.zero_ft()
            robot.approach_settle()
            d = np.array([0.0, np.sign(a.y1 - a.y0), 0.0])
            log(f"Lateral sweep {abs(a.y1 - a.y0)*100:.1f} cm (long-axis plane)")
            robot.slide(d, abs(a.y1 - a.y0), "EXPLORE")
        else:
            robot.approach_settle()
            log(f"SHORT axis view for {a.view_time:.0f} s")
            S.snap_request = ("short", time.time() + a.view_time - 0.5)
            robot.hold(a.view_time, "SHORT")
            log("Rotating the probe 90 deg about its axis")
            S.phase = "ROTATE"
            robot.retract(KV.RETRACT_ROT)
            robot.rotate_about_axis(90.0)
            time.sleep(0.3)
            robot.zero_ft()
            robot.approach_settle()
            log(f"LONG axis view for {a.view_time:.0f} s")
            S.snap_request = ("long", time.time() + a.view_time - 0.5)
            robot.hold(a.view_time, "LONG")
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
    tag = f"us_kidney_{a.mode}_{stamp}"
    start = None
    moved = False
    try:
        rr = rtde_receive.RTDEReceiveInterface(U.ROBOT_IP)
        rc = rtde_control.RTDEControlInterface(U.ROBOT_IP)
        start = rr.getActualTCPPose()
        cam1 = U.Cam1()
        view = start
        if abs(a.view_dy) > 0:
            view = start[:]
            view[1] += a.view_dy
            KV.precheck(rc, [view], rr.getActualQ(), ["camera view"])
            moved = True
            rc.moveL(view, 0.03, 0.1)
            view = rr.getActualTCPPose()
        col, dep = cam1.grab()
        pb, m = U.depth_to_base(dep, cam1.K, view)
        y_first = a.y0 if a.mode == "explore" else a.y
        P = KS.surface_at(pb, m, np.array([a.x, y_first, 0.0]))
        y_n = a.normal_y if a.normal_y is not None else ((a.y0 + a.y1) / 2 if a.mode == "explore" else a.y)
        Pm = KS.surface_at(pb, m, np.array([a.x, y_n, 0.0]))
        _, n, _ = U.fit_plane(pb[m], Pm, KS.NORMAL_FIT_R)
        tilt = np.degrees(np.arccos(n[2]))
        log(f"Start pose {np.round(start, 4)}; target {np.round(P, 4)} normal {np.round(n, 3)} tilt {tilt:.1f}")
        if tilt > U.MAX_TILT_DEG:
            raise RuntimeError("tilt too large")
        R_new = U.align_rot(Rot.from_rotvec(start[3:]).as_matrix(), n)
        R90 = R_new @ Rot.from_euler("z", 90, degrees=True).as_matrix()
        ys = [a.y0, a.y1] if a.mode == "explore" else [a.y]
        plan, names = [U.flange_pose_for_tip(P + n * U.STANDOFF * 2, R_new)], ["above target"]
        for yy in ys:
            Q = KS.surface_at(pb, m, np.array([a.x, yy, 0.0]))
            for RR, nm in ((R_new, "short"), (R90, "rotated")):
                plan.append(U.flange_pose_for_tip(Q - n * 0.01, RR))
                names.append(f"{nm} contact y={yy:.3f}")
                plan.append(U.flange_pose_for_tip(Q + n * U.STANDOFF, RR))
                names.append(f"{nm} standoff y={yy:.3f}")
        KV.precheck(rc, plan, rr.getActualQ(), names)
        moved = True
        rc.moveL(U.flange_pose_for_tip(P + n * U.STANDOFF * 2, R_new), 0.02, 0.1)
        rc.moveL(U.flange_pose_for_tip(P + n * U.STANDOFF, R_new), 0.02, 0.1)
        fs = c_AFT200ForceSensor(channel=U.CAN_CHANNEL, calibration_samples=100)
        fs.start()
        t0 = time.time()
        while not fs.is_calibrated():
            if time.time() - t0 > 5:
                raise RuntimeError("AFT200 calibration timeout (no CAN data)")
            time.sleep(0.05)
        robot = KV.Robot(rc, rr, fs, a.force)
        robot.zero_ft()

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
        th = threading.Thread(target=control, args=(robot, rc, rr, start, a), daemon=True)
        th.start()
        k, last = 0, 0
        while not S.done:
            ok, frame = cap.read()
            if not ok:
                continue
            roi = np.ascontiguousarray(frame[t:b, l:r])
            if S.snap_request and time.time() >= S.snap_request[1]:
                cv2.imwrite(f"{tag}_{S.snap_request[0]}_axis.png", roi)
                log(f"Saved {tag}_{S.snap_request[0]}_axis.png")
                S.snap_request = None
            us = cv2.resize(roi, (dw, dh))
            panel = np.zeros((60, dw, 3), np.uint8)
            colr = (0, 255, 0) if S.fn <= U.F_LIMIT else (0, 0, 255)
            cv2.putText(panel, f"{S.phase}  Fpress={S.fp:4.2f} N (target {a.force})  |F|={S.fn:4.2f} N",
                        (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, colr, 1)
            cv2.putText(panel, f"tip {np.round(S.tip*1000).astype(int)} mm",
                        (8, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            out = np.vstack([us, panel])
            rgb = cv2.cvtColor(cv2.resize(out, (sw, sh)), cv2.COLOR_BGR2RGB)
            screen.blit(pygame.image.frombuffer(rgb.tobytes(), (sw, sh), "RGB"), (0, 0))
            pygame.display.flip()
            if S.phase not in ("INIT", "APPROACH", "RETURN", "ROTATE"):
                wr.write(out)
                wr_raw.write(roi)
                cw.writerow([k, f"{time.time():.3f}", S.phase, *[f"{x:.4f}" for x in S.tip],
                             f"{S.fp:.2f}", f"{S.fn:.2f}"])
                k += 1
            if time.time() - last > 1.0:
                last = time.time()
                print(f"  {S.phase:8s} Fpress={S.fp:4.2f} |F|={S.fn:4.2f} tip_y={S.tip[1]:.4f}", flush=True)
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
    ap.add_argument("mode", choices=["explore", "views"])
    ap.add_argument("--x", type=float, required=True, help="robot X of the kidney section (m)")
    ap.add_argument("--y", type=float, default=-0.29, help="views: robot Y (m)")
    ap.add_argument("--y0", type=float, default=-0.314, help="explore: lateral sweep start Y")
    ap.add_argument("--y1", type=float, default=-0.264, help="explore: lateral sweep end Y")
    ap.add_argument("--force", type=float, default=0.5)
    ap.add_argument("--view-time", type=float, default=10.0)
    ap.add_argument("--view-dy", type=float, default=0.0, help="m, move along robot Y to take the planning image")
    ap.add_argument("--normal-y", type=float, default=None,
                    help="robot Y where the skin normal (probe orientation) is fitted; default: target/middle")
    main(ap.parse_args())
