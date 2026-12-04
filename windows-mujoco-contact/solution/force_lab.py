from pathlib import Path

import mujoco
import numpy as np

from contacts import box_loads
from motion import command

model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("scene.xml")))
data = mujoco.MjData(model)
dt = model.opt.timestep
target_N = 2.0
jaw = 0.0
for step in range(round(4.0 / dt)):
    mujoco.mj_forward(model, data)
    _, normal, pad_z = box_loads(model, data)
    x, z, _ = command(data.time, "grasp")
    measured = (normal["pad_l"] + normal["pad_r"]) / 2
    if data.time >= 1.5:
        speed = np.clip(0.04 * (target_N - measured), -0.06, 0.06)
        jaw = np.clip(jaw + speed * dt, 0.0, 0.042)
    for name, ref in zip(("x_ref", "z_ref", "l_ref", "r_ref"), (x, z, jaw, jaw)):
        data.actuator(name).ctrl[0] = ref
    if step in (750, 1100, 1950):
        height = data.body("block").xpos[2]
        print(f"{data.time:.2f}s jaw={jaw:.4f}m normal={measured:.3f}N "
              f"pad_z={pad_z:.3f}N box_z={height:.4f}m")
    mujoco.mj_step(model, data)
