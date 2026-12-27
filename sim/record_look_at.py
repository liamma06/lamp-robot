"""
Renders look_at tests from the sim into demos/posture/look_at_tests_<posture>.mp4 (needs ffmpeg on PATH).
Red ball = target, green rod = where the head is looking (should pass through the ball).

Run from the repo root:  sim/.venv/Scripts/python.exe sim/record_look_at.py [BC|C|Cup]   (default C)
"""
import sys

import numpy as np

from record import ROOT, Recorder  # also puts robot/ on the path
from look_at import FOV_HALF, MAX_ROLL, aim_error, look_at

CAMERA = dict(target=(0.22, 0, 0.3), distance=1.15, yaw=50, pitch=-18)

# arm postures to try (degrees J1..J6), see demos/posture/posture_options.png
POSTURES = {
    "BC": [0, -10, 8, 0, 0, 0],
    "C":  [0, -20, 15, 0, 0, 0],
    "Cup": [0, -30, 60, 0, 0, 0],
}
OUT_DIR = ROOT / "demos" / "posture"

# (label, target xyz in metres from the base)
# glances work when looking clearly down (desk) or up (face); level targets make the body turn
TESTS = [
    ("1 desk ahead",                  (0.50, 0.00, 0.02)),
    ("2 desk - glance left",          (0.50, 0.13, 0.02)),
    ("3 desk ahead",                  (0.50, 0.00, 0.02)),
    ("4 desk - glance right",         (0.50, -0.13, 0.02)),
    ("5 face ahead - out of view",    (0.55, 0.00, 0.60)),
    ("6 face - glance left",          (0.55, 0.15, 0.60)),
    ("7 face ahead",                  (0.55, 0.00, 0.60)),
    ("8 face - glance right",         (0.55, -0.15, 0.60)),
    ("9 level ahead",                 (0.60, 0.00, 0.25)),
    ("10 level left - body turns",    (0.60, 0.16, 0.25)),
    ("11 45deg left - out of view",   (0.42, 0.42, 0.30)),
]


def main():
    name = sys.argv[1] if len(sys.argv) > 1 else "C"
    posture = np.radians(POSTURES[name]).tolist()

    rec = Recorder(OUT_DIR / f"look_at_tests_{name}.mp4", camera=CAMERA)
    rec.robot._send(posture)  # jump straight to the start pose
    summary = []
    for label, target in TESTS:
        rec.label(label)
        rec.ball = target
        rec.sleep(0.4)  # pause: see the new target first
        how = look_at(rec.robot, target, duration=1.0)
        rec.sleep(0.8)  # hold: check the aim

        q = rec.robot.read_joints()
        err = np.degrees(aim_error(q, target))
        summary.append((label, target, how, np.degrees(q), err))
        print(f"{label:32s} {how:6s} aim error {err:5.2f} deg", flush=True)
    rec.save()

    # results table next to the video
    lines = [f"# look_at tests: posture {name}", "",
             f"Video: `look_at_tests_{name}.mp4`. Posture J2/J3 = {np.degrees(posture[1]):.0f}/{np.degrees(posture[2]):.0f} deg, "
             f"FOV half = {np.degrees(FOV_HALF):.0f} deg, max glance roll = {np.degrees(MAX_ROLL):.0f} deg. Red ball = target, green rod = head forward (+x).", "",
             "| Test | Target (m) | How | J1 | J4 | J5 | J6 | Aim error |",
             "|---|---|---|---|---|---|---|---|"]
    for label, target, how, qd, err in summary:
        lines.append(f"| {label} | {target} | {how} | {qd[0]:.0f} | {qd[3]:.0f} | {qd[4]:.0f} | {qd[5]:.0f} | {err:.2f} deg |")
    (OUT_DIR / f"look_at_tests_{name}.md").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
