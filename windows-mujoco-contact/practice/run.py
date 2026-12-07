import argparse
import csv
import time
from contextlib import nullcontext
from pathlib import Path

import mujoco

from contacts import box_loads
from motion import command

ROOT = Path(__file__).resolve().parent

def run(mode, grip, view):
    model = mujoco.MjModel.from_xml_path(str(ROOT / "scene.xml"))
    for name in ("pad_l", "pad_r"):
        model.geom(name).friction[0] = grip
    data = mujoco.MjData(model)
    dt = model.opt.timestep
    folder = ROOT / "results"
    folder.mkdir(exist_ok=True)
    path = folder / f"{mode}-mu{grip:g}.csv"
    window = nullcontext()
    if view:
        import mujoco.viewer as viewer
        window = viewer.launch_passive(model, data)
    with window as gui, path.open("w", newline="") as stream:
        rows = csv.writer(stream)
        rows.writerow(["t_s", "x_m", "z_m", "lift_m", "points",
                       "table_N", "left_N", "right_N", "pad_z_N"])
        if gui:
            gui.cam.lookat[:] = [0, 0, 0.075]
            gui.cam.distance = 0.58
            gui.cam.azimuth = 120
            gui.cam.elevation = -20
            
        for step in range(round(4.0 / dt)):
            if gui and not gui.is_running():
                break
            tick = time.monotonic()
            x, z, jaw = command(data.time, mode)
            for name, ref in zip(("x_ref", "z_ref", "l_ref", "r_ref"),
                                 (x, z, jaw, jaw)):
                data.actuator(name).ctrl[0] = ref
            if step % 5 == 0:
                mujoco.mj_forward(model, data)
                points, normal, pad_z = box_loads(model, data)
                pos = data.body("block").xpos
                lift = data.joint("lift").qpos[0]
                rows.writerow([data.time, pos[0], pos[2], lift, points,
                               normal["table"], normal["pad_l"], normal["pad_r"], pad_z])
                if gui:
                    gui.sync()
            mujoco.mj_step(model, data)
            if gui:
                time.sleep(max(0, dt - (time.monotonic() - tick)))
    print(path)
if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("mode", choices=["push", "grasp"])
    parser.add_argument("--grip", type=float, default=0.8)
    parser.add_argument("--view", action="store_true")
    args = parser.parse_args()
    if args.grip < 0:
        parser.error("--grip must be nonnegative")
    run(args.mode, args.grip, args.view)