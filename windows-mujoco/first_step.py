import math
import mujoco

model = mujoco.MjModel.from_xml_path("arm.xml")
data = mujoco.MjData(model)
data.joint("shoulder").qpos[0] = math.radians(-45)
mujoco.mj_forward(model, data)
print("start", data.time, data.site("tip").xpos[2])
for _ in range(500):
    mujoco.mj_step(model, data)
mujoco.mj_forward(model, data)
print("end", data.time, data.site("tip").xpos[2])
