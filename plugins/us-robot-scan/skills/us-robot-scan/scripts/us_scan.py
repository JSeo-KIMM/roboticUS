"""
UR3e + AFT200 + ultrasound probe: automatic contact & 5 cm force-limited scan.

Sequence
  1. Zero the AFT200 with the probe in free air (start pose = home).
  2. Approach: move straight down (base -Z) slowly until contact force is detected.
  3. Scan: move SCAN_DIR * SCAN_LENGTH (toward the abdomen, below the ribs) while
     regulating the contact force to F_TARGET (< 3 N) along Z.
  4. Lift off and return to the home pose.

Safety
  - |F| > F_LIMIT (3 N)  -> immediate retreat upward (overrides scan motion)
  - |F| > F_ABORT        -> abort, lift off, go home
  - |T| > T_ABORT        -> abort
  - Approach travel limited to MAX_DESCENT
  - 'q' / ESC in the ultrasound window, or Ctrl+C -> abort, lift off, go home

Run:  conda run -n USRobot python us_scan.py
      conda run -n USRobot python us_scan.py --dx -0.117 --dy -0.003 --scan 0 --hold 15   # xiphoid (명치)
"""
import argparse
import math
import sys
import threading
import time

import cv2
import numpy as np
import pygame
import rtde_control
import rtde_receive

import us_config  # noqa: E402

_CFG = us_config.load()
sys.path.insert(0, _CFG["ft_sensor"]["lib_path"])
from aft200_sensor import c_AFT200ForceSensor  # noqa: E402

ROBOT_IP = _CFG["robot_ip"]
US_DEVICE = _CFG["ultrasound"]["capture_device"]
US_ROI = tuple(_CFG["ultrasound"]["roi"])
CAN_CHANNEL = _CFG["ft_sensor"].get("can_channel", "can0")

# Force (N) / torque (Nm)
F_CONTACT = 0.8                     # contact: pressing force (-Fz) above this ...
CONTACT_CYCLES = 15                 # ... for this many consecutive cycles (~0.12 s)
F_TARGET = 1.8                      # regulated pressing force (|F| incl. sliding friction must stay < 3 N)
F_BAND = 0.4                        # settle band around F_TARGET
F_MIN_SCAN = 1.2                    # below this, pause sideways motion and press again
F_LIMIT = 3.0                       # above this: retreat
F_ABORT = 5.0                       # above this: abort
T_ABORT = 1.0
LPF_ALPHA = 0.3

# Motion
APPROACH_SPEED = 0.008              # m/s
MAX_DESCENT = 0.15                  # m below home
SCAN_DIR = np.array([1.0, 0.0])     # base +X = toward abdomen (verified with overview camera)
SCAN_LENGTH = 0.05                  # m
SCAN_SPEED = 0.004                  # m/s
SETTLE_TIME = 1.0                   # s inside the force band before scanning
SETTLE_TIMEOUT = 15.0               # s
KP_FORCE = 0.004                    # m/s per N
VZ_MAX = 0.01                       # m/s
RETREAT_SPEED = 0.02                # m/s
LIFT_HEIGHT = 0.03                  # m lifted after scan before going home
DT = 0.008                          # 125 Hz control loop
DISPLAY_SCALE = 2.0                 # ultrasound window size (recordings keep the original size)


class State:
    def __init__(self):
        self.lock = threading.Lock()
        self.phase = "INIT"
        self.force = (0.0, 0.0, 0.0)
        self.fnorm = 0.0
        self.tnorm = 0.0
        self.progress = 0.0
        self.abort = False
        self.done = False
        self.msg = ""
        self.fmax_scan = 0.0


S = State()


def log(m):
    print(f"[{time.strftime('%H:%M:%S')}] {m}", flush=True)
    S.msg = m


def control_thread(rc, rr, fs, home):
    f_filt = np.zeros(3)
    t_filt = np.zeros(3)
    t_off = np.array(fs.get_torque())       # torque zero, taken with the probe in free air
    z_floor = home[2] - MAX_DESCENT
    start_xy = None
    scan_dist = 0.0
    settle_t0 = None
    in_band_t0 = None
    contact_cnt = 0

    def read_ft():
        nonlocal f_filt, t_filt
        f = np.array(fs.get_force())
        t = np.array(fs.get_torque()) - t_off
        f_filt = LPF_ALPHA * f + (1 - LPF_ALPHA) * f_filt
        t_filt = LPF_ALPHA * t + (1 - LPF_ALPHA) * t_filt
        # AFT200 Fz is negative when the probe is pressed onto the surface
        return float(np.linalg.norm(f_filt)), float(np.linalg.norm(t_filt)), float(-f_filt[2])

    if abs(ARGS.dx) > 0 or abs(ARGS.dy) > 0:
        tgt = home[:]
        tgt[0] += ARGS.dx
        tgt[1] += ARGS.dy
        S.phase = "MOVE"
        log(f"Moving to target above surface: dx={ARGS.dx:+.3f} dy={ARGS.dy:+.3f}")
        try:
            rc.moveL(tgt, 0.03, 0.1)
        except Exception as e:
            log(f"Move error: {e}")
            S.abort = True
    hold_t0 = None

    S.phase = "APPROACH"
    log("Approach: moving down until contact...")
    try:
        while not S.abort:
            t0 = rc.initPeriod()
            fn, tn, fp = read_ft()
            pose = rr.getActualTCPPose()
            with S.lock:
                S.force, S.fnorm, S.tnorm = tuple(f_filt), fn, tn

            if fn > F_ABORT or tn > T_ABORT:
                log(f"ABORT: |F|={fn:.2f} N |T|={tn:.2f} Nm exceeded")
                S.abort = True
                break

            v = [0.0] * 6
            if S.phase == "APPROACH":
                contact_cnt = contact_cnt + 1 if fp >= F_CONTACT else 0
                if contact_cnt >= CONTACT_CYCLES:
                    log(f"Contact detected at z={pose[2]:.4f} (Fpress={fp:.2f} N)")
                    S.phase = "SETTLE"
                    settle_t0 = time.time()
                elif pose[2] <= z_floor:
                    log("ABORT: no contact within max descent")
                    S.abort = True
                    break
                else:
                    v[2] = -APPROACH_SPEED

            if S.phase in ("SETTLE", "HOLD", "SCAN"):
                if fn > F_LIMIT:
                    v[2] = RETREAT_SPEED          # pull away, never press harder
                else:
                    v[2] = float(np.clip(KP_FORCE * (fp - F_TARGET), -VZ_MAX, VZ_MAX))

            if S.phase == "SETTLE":
                if abs(fp - F_TARGET) < F_BAND:
                    in_band_t0 = in_band_t0 or time.time()
                else:
                    in_band_t0 = None
                if time.time() - settle_t0 > SETTLE_TIMEOUT:
                    log("ABORT: could not settle at target force")
                    S.abort = True
                    break
            if S.phase == "SETTLE" and in_band_t0 and time.time() - in_band_t0 > SETTLE_TIME:
                log(f"Force settled at {fp:.2f} N, z={pose[2]:.4f}")
                S.phase = "HOLD" if HOLD_TIME > 0 else "SCAN"
                hold_t0 = time.time()
                if S.phase == "HOLD":
                    log(f"Holding contact for {HOLD_TIME:.0f} s")
            if S.phase == "HOLD":
                S.fmax_scan = max(S.fmax_scan, fn)
                if time.time() - hold_t0 >= HOLD_TIME:
                    if SCAN_LENGTH <= 0:
                        log(f"Hold complete (max |F|={S.fmax_scan:.2f} N)")
                        break
                    S.phase = "SCAN"
            if S.phase == "SCAN" and start_xy is None:
                start_xy = np.array(pose[:2])
                log(f"Scanning {SCAN_LENGTH*100:.0f} cm along {SCAN_DIR} at F~{F_TARGET} N")

            if S.phase == "SCAN":
                S.fmax_scan = max(S.fmax_scan, fn)
                scan_dist = float(np.dot(np.array(pose[:2]) - start_xy, SCAN_DIR))
                S.progress = max(0.0, min(1.0, scan_dist / SCAN_LENGTH))
                if scan_dist >= SCAN_LENGTH:
                    log(f"Scan complete ({scan_dist*100:.1f} cm, max |F|={S.fmax_scan:.2f} N)")
                    break
                # move sideways only while in good contact and below the limit
                k = 1.0 if (F_MIN_SCAN <= fp and fn <= F_LIMIT) else 0.0
                v[0] = SCAN_DIR[0] * SCAN_SPEED * k
                v[1] = SCAN_DIR[1] * SCAN_SPEED * k

            rc.speedL(v, 0.1, DT)
            rc.waitPeriod(t0)
    except Exception as e:
        log(f"Control error: {e}")
        S.abort = True
    finally:
        rc.speedStop(0.5)

    # Lift off and go home
    S.phase = "RETURN"
    try:
        pose = rr.getActualTCPPose()
        lift = pose[:]
        lift[2] = min(home[2], pose[2] + LIFT_HEIGHT)
        log("Lifting off...")
        rc.moveL(lift, 0.02, 0.1)
        above_home = lift[:]
        above_home[2] = home[2]
        rc.moveL(above_home, 0.03, 0.1)
        rc.moveL(home, 0.03, 0.1)
        log(f"Returned home: {[round(x, 4) for x in rr.getActualTCPPose()]}")
    except Exception as e:
        log(f"Return error: {e}")
    S.phase = "DONE"
    S.done = True


def main():
    rc = rr = fs = cap = None
    try:
        rr = rtde_receive.RTDEReceiveInterface(ROBOT_IP)
        rc = rtde_control.RTDEControlInterface(ROBOT_IP)
        home = rr.getActualTCPPose()
        log(f"Home pose: {[round(x, 4) for x in home]}")

        fs = c_AFT200ForceSensor(channel=CAN_CHANNEL, calibration_samples=200)
        fs.start()
        t0 = time.time()
        while not fs.is_calibrated():
            if time.time() - t0 > 5:
                raise RuntimeError("AFT200 calibration timeout (no CAN data)")
            time.sleep(0.05)
        time.sleep(0.3)

        cap = cv2.VideoCapture(US_DEVICE)
        if not cap.isOpened():
            raise RuntimeError(f"Cannot open US capture device {US_DEVICE}")
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1024)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 768)

        l, t, r, b = US_ROI
        disp_w, disp_h = int((b - t) * 1.333), b - t
        # OpenCV in this env is headless -> display with pygame
        pygame.init()
        sw, sh = int(disp_w * DISPLAY_SCALE), int((disp_h + 60) * DISPLAY_SCALE)
        import os
        os.environ["SDL_VIDEO_WINDOW_POS"] = f"{max(0, pygame.display.Info().current_w - sw - 30)},0"
        screen = pygame.display.set_mode((sw, sh))
        pygame.display.set_caption("Ultrasound Image")

        def show(img):
            img = cv2.resize(img, (int(img.shape[1] * DISPLAY_SCALE), int(img.shape[0] * DISPLAY_SCALE)))
            rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)
            surf = pygame.image.frombuffer(rgb.tobytes(), (rgb.shape[1], rgb.shape[0]), "RGB")
            screen.blit(surf, (0, 0))
            pygame.display.flip()

        def key_pressed():
            pressed = False
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT:
                    pressed = True
                elif ev.type == pygame.KEYDOWN and ev.key in (pygame.K_q, pygame.K_ESCAPE):
                    pressed = True
            return pressed

        stamp = time.strftime("%Y%m%d_%H%M%S")
        fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
        fps = fps if 5 <= fps <= 60 else 30.0
        writer = cv2.VideoWriter(f"{ARGS.tag}_{stamp}.mp4", cv2.VideoWriter_fourcc(*"mp4v"),
                                 fps, (disp_w, disp_h + 60))
        writer_raw = cv2.VideoWriter(f"{ARGS.tag}_{stamp}_raw.mp4", cv2.VideoWriter_fourcc(*"mp4v"),
                                     fps, (r - l, b - t))   # US ROI only, original resolution, no overlay

        for i in range(3, 0, -1):
            log(f"Starting in {i}... (q/ESC in US window to abort)")
            t_c = time.time()
            while time.time() - t_c < 1.0:
                ok, frame = cap.read()
                if ok:
                    show(cv2.resize(frame[t:b, l:r], (disp_w, disp_h)))
                if key_pressed():
                    raise KeyboardInterrupt

        th = threading.Thread(target=control_thread, args=(rc, rr, fs, home), daemon=True)
        th.start()

        last_print = 0
        while not S.done:
            ok, frame = cap.read()
            if not ok:
                continue
            us = cv2.resize(frame[t:b, l:r], (disp_w, disp_h))
            bright = float(us.mean())
            panel = np.zeros((60, disp_w, 3), np.uint8)
            col = (0, 255, 0) if S.fnorm <= F_LIMIT else (0, 0, 255)
            cv2.putText(panel, f"{S.phase}  |F|={S.fnorm:4.2f} N (target {F_TARGET}, max {F_LIMIT})",
                        (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.55, col, 1)
            cv2.putText(panel, f"scan {S.progress*100:5.1f}%  img mean {bright:5.1f}  |T|={S.tnorm:.2f}",
                        (8, 48), cv2.FONT_HERSHEY_SIMPLEX, 0.55, (255, 255, 255), 1)
            out = np.vstack([us, panel])
            show(out)
            if S.phase in ("SETTLE", "HOLD", "SCAN"):
                writer.write(out)
                writer_raw.write(np.ascontiguousarray(frame[t:b, l:r]))
            if time.time() - last_print > 1.0:
                last_print = time.time()
                f = S.force
                print(f"  {S.phase:8s} F=({f[0]:5.2f},{f[1]:5.2f},{f[2]:5.2f}) |F|={S.fnorm:4.2f} N "
                      f"|T|={S.tnorm:.2f} scan={S.progress*100:4.0f}% US mean={bright:5.1f}", flush=True)
            if key_pressed() and not S.abort:
                log("User abort")
                S.abort = True
        writer.release()
        writer_raw.release()
        th.join(timeout=5)
        log("Finished. Press any key in the US window to close (auto-close in 10 s).")
        t_end = time.time()
        while time.time() - t_end < 10:
            ok, frame = cap.read()
            if ok:
                show(cv2.resize(frame[t:b, l:r], (disp_w, disp_h)))
            if key_pressed():
                break
    except KeyboardInterrupt:
        S.abort = True
        log("Interrupted")
        while not S.done and S.phase != "INIT":
            time.sleep(0.1)
    except Exception as e:
        S.abort = True
        log(f"ERROR: {e}")
        raise
    finally:
        if cap is not None:
            cap.release()
        pygame.quit()
        if fs is not None:
            fs.stop()
        if rc is not None:
            try:
                rc.stopScript()
            except Exception:
                pass
            rc.disconnect()
        if rr is not None:
            rr.disconnect()


ARGS = None
HOLD_TIME = 0.0

if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--dx", type=float, default=0.0, help="m, move from start pose (at start height) before approach")
    ap.add_argument("--dy", type=float, default=0.0)
    ap.add_argument("--scan", type=float, default=SCAN_LENGTH, help="m, scan length (0 = no scan)")
    ap.add_argument("--hold", type=float, default=0.0, help="s, hold contact before scanning")
    ap.add_argument("--tag", default="us_scan", help="video file prefix")
    ARGS = ap.parse_args()
    SCAN_LENGTH = ARGS.scan
    HOLD_TIME = ARGS.hold
    main()
