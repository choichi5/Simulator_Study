from pathlib import Path

import mujoco

model = mujoco.MjModel.from_xml_path(str(Path(__file__).with_name("scene.xml")))
data = mujoco.MjData(model)
for _ in range(250):
    mujoco.mj_step(model, data)
mujoco.mj_forward(model, data)
print(f"time={data.time:.3f} s, z={data.body('block').xpos[2]:.5f} m")
for i in range(data.ncon):
    c = data.contact[i]
    print(model.geom(c.geom1).name, model.geom(c.geom2).name,
          f"distance={c.dist:.6f} m")
