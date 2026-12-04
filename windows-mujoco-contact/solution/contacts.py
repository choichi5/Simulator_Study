import mujoco
import numpy as np


def box_loads(model, data):
    box_id = model.geom("box").id
    normal = {"table": 0.0, "pad_l": 0.0, "pad_r": 0.0}
    pad_z = 0.0
    count = 0
    wrench = np.zeros(6)
    for i in range(data.ncon):
        contact = data.contact[i]
        if box_id not in (contact.geom1, contact.geom2):
            continue
        other = contact.geom2 if contact.geom1 == box_id else contact.geom1
        name = model.geom(other).name
        if name in normal:
            mujoco.mj_contactForce(model, data, i, wrench)
            normal[name] += wrench[0]
            if name in ("pad_l", "pad_r"):
                axes = contact.frame.reshape(3, 3)
                force_on_geom2 = axes.T @ wrench[:3]
                sign = 1 if contact.geom2 == box_id else -1
                pad_z += sign * force_on_geom2[2]
            count += 1
    return count, normal, pad_z
