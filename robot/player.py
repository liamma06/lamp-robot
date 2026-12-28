import time
import csv
from motion import move_steps, run
from recorder import RECORDINGS_DIR

def load(name: str) -> list[tuple[float,list[float]]]:
    """
        helper function to load csv
    """

    file_path = RECORDINGS_DIR / f"{name}.csv"
    frames = []

    with open(file_path, "r", newline="") as f:
        reader = csv.reader(f)
        next(reader) #ignore headers 

        for row in reader:
            t = float(row[0])
            q = [float(x) for x in row[1:] ]
            frames.append((t,q))
    return frames

def play(robot, name: str, speed = 1.0):
    """
        ease into the first position then play the action at the
        right times 
    """
    frames = load(name)

    if len(frames) == 0:
        print("No frames found")
        return

    #ease first q
    run(move_steps(robot, frames[0][1], 1.0))

    t0 = time.monotonic()

    for t,q in frames:
        due = t0 + t / speed # when frame should happen
        wait = due - time.monotonic() # how long until then 
        if wait > 0:
            time.sleep(wait)
        robot.write_joints(q)

