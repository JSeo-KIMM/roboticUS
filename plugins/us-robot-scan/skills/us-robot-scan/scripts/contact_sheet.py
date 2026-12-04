"""
Contact sheet: thumbnails of a recorded sweep at fixed position steps, for judging by eye.

Run:  python contact_sheet.py <tag> [--step 0.004] [--axis x|y] [--cols 6] [--out sheet.png]
      <tag> = recording prefix (needs <tag>_raw.mp4 and <tag>_frames.csv)
"""
import argparse
import csv

import cv2
import numpy as np


def main(a):
    rows = list(csv.DictReader(open(a.tag + "_frames.csv")))
    cap = cv2.VideoCapture(a.tag + "_raw.mp4")
    frames = []
    while True:
        ok, f = cap.read()
        if not ok:
            break
        frames.append(f)
    rows = rows[:len(frames)]
    key = "tip_" + a.axis
    idx, last = [], None
    for i, r in enumerate(rows):
        if r["phase"] not in a.phases.split(","):
            continue
        v = float(r[key])
        if last is None or abs(v - last) >= a.step:
            idx.append(i)
            last = v
    if not idx:
        raise SystemExit("no frames in the selected phases")
    tiles = []
    for i in idx:
        t = cv2.resize(frames[i], (300, 282))
        cv2.putText(t, f"#{i} {a.axis}={float(rows[i][key])*1000:.0f}", (5, 20), 0, 0.55, (0, 255, 255), 1)
        tiles.append(t)
    while len(tiles) % a.cols:
        tiles.append(np.zeros_like(tiles[0]))
    sheet = np.vstack([np.hstack(tiles[k:k + a.cols]) for k in range(0, len(tiles), a.cols)])
    out = a.out or a.tag + "_sheet.png"
    cv2.imwrite(out, sheet)
    print(f"{len(idx)} tiles -> {out}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("tag")
    ap.add_argument("--step", type=float, default=0.004, help="m between tiles")
    ap.add_argument("--axis", choices=["x", "y", "z"], default="x")
    ap.add_argument("--phases", default="SWEEP", help="comma-separated phases to include")
    ap.add_argument("--cols", type=int, default=6)
    ap.add_argument("--out", default="")
    main(ap.parse_args())
