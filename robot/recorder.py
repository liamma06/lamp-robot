import time
import csv 
from pathlib import Path

FPS = 30 #record lamp joint pos 30 times a sec
RECORDINGS_DIR = Path(__file__).parent / "recordings"

def record(robot, name:str, duration: float) -> None:
    """
        record action "name" for duration at set FPS and save to CSV  
    """

    for i in range(3):
        print(i+1)
        time.sleep(1)
    print("recording")

    csv_path = RECORDINGS_DIR / f"{name}.csv"

    RECORDINGS_DIR.mkdir(exist_ok=True)
    with open(csv_path, "x", newline="") as f:
        writer = csv.writer(f)

        writer.writerow(["t","J1","J2","J3","J4","J5","J6"])

        t0 = time.monotonic()

        total_frames = 0
        elapsed = 0

        while elapsed < duration:
            elapsed = time.monotonic() - t0

            q = robot.read_joints()
            writer.writerow([elapsed] + q)
            total_frames += 1
            time.sleep(1 / FPS)

        print(f"frames collected: {total_frames}")
