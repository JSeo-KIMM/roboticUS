"""
Small always-on monitoring window for the USB webcam watching the experiment.

Experiment-monitoring webcam (the original lab calls it "실모캠").
Recording is controlled by a flag file: while <out>/REC_ON exists the camera is recorded to
<out>/monitor_YYYYmmdd_HHMMSS.mp4; deleting the file stops and closes the video.
Keys (window focused): s = snapshot, r = toggle recording, q / ESC / close = quit.

Run:  python monitor_cam.py [--dev PATH] [--width 400] [--out exp_recording]
      start/stop recording from another shell: touch exp_recording/REC_ON / rm exp_recording/REC_ON
"""
import argparse
import subprocess
import os
import queue
import threading
import time

import cv2
import numpy as np
import pygame

try:                                   # monitor_cam.device in us_robot_config.yaml
    import us_config
    _MC = us_config.load().get("monitor_cam", {}) or {}
except Exception:
    _MC = {}
DEFAULT_DEV = _MC.get("device", "/dev/video0")   # prefer a /dev/v4l/by-id/... path (stable)


def main(a):
    dev = os.path.realpath(a.dev)
    # keep a fixed frame rate (auto exposure may otherwise lower it in dim light)
    subprocess.run(["v4l2-ctl", "-d", dev, "-c", "exposure_dynamic_framerate=0"], capture_output=True)
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if not cap.isOpened():
        raise SystemExit(f"cannot open monitor camera {a.dev} ({dev})")
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))   # 1080p30 needs MJPG (YUYV: 5 fps)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, a.cap_w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, a.cap_h)
    cap.set(cv2.CAP_PROP_FPS, 30)
    ok, f = cap.read()
    if not ok:
        raise SystemExit("monitor camera gives no frames")
    h0, w0 = f.shape[:2]
    w = a.width
    h = int(round(w * h0 / w0))
    os.environ.setdefault("SDL_VIDEO_WINDOW_POS", f"{a.x},{a.y}")
    pygame.init()
    screen = pygame.display.set_mode((w, h))
    pygame.display.set_caption("Experiment monitor")
    fps = cap.get(cv2.CAP_PROP_FPS) or 30.0
    t0, n = time.time(), 0
    while time.time() - t0 < 2.0:                  # measure the real frame rate for the recording
        n += cap.read()[0]
    fps = n / (time.time() - t0) if n > 10 else fps
    print(f"monitor camera {dev} {w0}x{h0} @ {fps:.0f} fps -> window {w}x{h}", flush=True)
    os.makedirs(a.out, exist_ok=True)
    flag = os.path.join(a.out, "REC_ON")
    q = queue.Queue(maxsize=120)
    state = {"wr": None, "path": None, "n": 0}

    def writer():
        while True:
            item = q.get()
            if item is None:
                break
            kind, val = item
            if kind == "open":
                state["wr"] = cv2.VideoWriter(val, cv2.VideoWriter_fourcc(*"mp4v"), fps, (w0, h0))
                state["path"], state["n"] = val, 0
            elif kind == "close" and state["wr"] is not None:
                state["wr"].release()
                print(f"saved {state['path']} ({state['n']} frames, {state['n']/fps:.1f} s)", flush=True)
                state["wr"] = None
            elif kind == "frame" and state["wr"] is not None:
                state["wr"].write(val)
                state["n"] += 1

    th = threading.Thread(target=writer, daemon=True)
    th.start()
    rec = False
    last_flag = 0.0

    def start_rec():
        p = os.path.join(a.out, time.strftime("monitor_%Y%m%d_%H%M%S.mp4"))
        q.put(("open", p))
        print("recording", p, flush=True)
        return True

    try:
        while True:
            if time.time() - last_flag > 0.2:
                last_flag = time.time()
                want = os.path.exists(flag)
                if want and not rec:
                    rec = start_rec()
                elif not want and rec:
                    q.put(("close", None))
                    rec = False
            ok, f = cap.read()
            if not ok:
                time.sleep(0.05)
                continue
            if rec:
                try:
                    q.put_nowait(("frame", f))
                except queue.Full:
                    print("warning: recording queue full, frame dropped", flush=True)
            small = cv2.resize(f, (w, h), interpolation=cv2.INTER_AREA)
            txt = time.strftime("%H:%M:%S") + ("  REC" if rec else "")
            cv2.putText(small, txt, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 0, 0), 3)
            cv2.putText(small, txt, (6, 18), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                        (0, 0, 255) if rec else (255, 255, 255), 1)
            rgb = cv2.cvtColor(small, cv2.COLOR_BGR2RGB)
            screen.blit(pygame.image.frombuffer(rgb.tobytes(), (w, h), "RGB"), (0, 0))
            pygame.display.flip()
            for ev in pygame.event.get():
                if ev.type == pygame.QUIT or (ev.type == pygame.KEYDOWN and ev.key in (pygame.K_q, pygame.K_ESCAPE)):
                    return
                if ev.type == pygame.KEYDOWN and ev.key == pygame.K_s:
                    p = os.path.join(a.out, time.strftime("monitor_%Y%m%d_%H%M%S.png"))
                    cv2.imwrite(p, f)
                    print("snapshot", p, flush=True)
                if ev.type == pygame.KEYDOWN and ev.key == pygame.K_r:
                    if os.path.exists(flag):
                        os.remove(flag)
                    else:
                        open(flag, "w").close()
    finally:
        if rec:
            q.put(("close", None))
        q.put(None)
        th.join(timeout=10)
        cap.release()
        pygame.quit()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--dev", default=DEFAULT_DEV)
    ap.add_argument("--width", type=int, default=400, help="window width (recording keeps full size)")
    ap.add_argument("--cap-w", type=int, default=int(_MC.get("width", 1920)))
    ap.add_argument("--cap-h", type=int, default=int(_MC.get("height", 1080)))
    ap.add_argument("--out", default="exp_recording", help="folder for recordings/snapshots")
    ap.add_argument("--x", type=int, default=20, help="window position (screen px)")
    ap.add_argument("--y", type=int, default=40)
    main(ap.parse_args())
