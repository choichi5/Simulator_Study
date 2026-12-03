import argparse
import csv
import math
import time
from contextlib import nullcontext
from pathlib import Path

import mujoco

ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["passive", "torque", "pd"])
    parser.add_argument("--view", action="store_true")
    parser.add_argument("--target", type=float, default=30)
    parser.add_argument("--kp", type=float, default=8)
    parser.add_argument("--kd", type=float, default=0.6)
    parser.add_argument("--torque", type=float, default=0.4)
    args = parser.parse_args()
    model = mujoco.MjModel.from_xml_path(str(ROOT / "arm.xml"))
    data = mujoco.MjData(model)
    data.joint("shoulder").qpos[0] = math.radians(-45)
    mujoco.mj_forward(model, data)
    dt = model.opt.timestep
    output = ROOT / "results"
    output.mkdir(exist_ok=True)
    filename = output / f"{args.mode}.csv"
    window = nullcontext()
    if args.view:
        import mujoco.viewer as viewer
        window = viewer.launch_passive(model, data)
    with window as gui, filename.open("w", newline="") as stream:
        rows = csv.writer(stream)
        rows.writerow(["time_s", "angle_deg", "speed_rad_s", "command_Nm", "tip_z_m"])
        for _ in range(round(5 / dt)):
            if gui and not gui.is_running():
                break
            start = time.monotonic()
            angle = data.sensor("angle").data[0]
            speed = data.sensor("speed").data[0]
            torque = 0.0
            if args.mode == "torque":
                torque = args.torque
            elif args.mode == "pd":
                error = math.radians(args.target) - angle
                torque = args.kp * error - args.kd * speed
            command = max(-2.0, min(2.0, torque))
            data.actuator("drive").ctrl[0] = command
            rows.writerow([data.time, math.degrees(angle), speed, command,
                           data.site("tip").xpos[2]])
            mujoco.mj_step(model, data)
            mujoco.mj_forward(model, data)
            if gui:
                gui.sync()
                time.sleep(max(0, dt - (time.monotonic() - start)))
    print(filename)


if __name__ == "__main__":
    main()
