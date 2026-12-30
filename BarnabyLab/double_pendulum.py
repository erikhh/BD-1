import mujoco
import mujoco.viewer
import time
import math
import numpy as np

def forward_kinematics(hip, knee):
    length = 0.5

    knee_x = length * math.cos(hip)
    knee_z = 1.5 - length * math.sin(hip)
    knee_foot_x = length * math.cos(hip + knee)
    knee_foot_z = length * math.sin(hip + knee)
    x = knee_x + knee_foot_x
    z = knee_z - knee_foot_z

    return x, z

def inverse_kinematics(x, z):
    length = 0.5

    dx = x
    dz = 1.5 - z

    distance = math.sqrt(dx**2 + dz**2)

    if distance > 2 * length:
        raise ValueError("Target is out of reach")

    half_distance = distance / 2
    knee = 2 * math.acos(half_distance / length)
    direction = math.atan2(dz, dx)
    hip = direction - knee / 2

    return np.array([hip, knee])


model = mujoco.MjModel.from_xml_path("double_pendulum.xml")
data = mujoco.MjData(model)

print("Bias forces:", data.qfrc_bias)
print(forward_kinematics(*np.radians([45, 90])))

print("Positions:", model.nq)
print("Velocities:", model.nv)
print("Actuators:", model.nu)
print("Joint angles:", data.qpos)

with mujoco.viewer.launch_passive(model, data) as viewer:
    with viewer.lock():
        viewer.cam.lookat[:] = [0, 0, 0.75]
        viewer.cam.distance = 3.0
        viewer.cam.azimuth = 90
        viewer.cam.elevation = 0

    target = target = inverse_kinematics(-0.2, 0.8)
    kp = 200
    kd = 20

    while viewer.is_running():
        stride_length = 0.4
        step_height = 0.1
        frequency = 3.0  # cycles per second

        phase = 2 * math.pi * frequency * data.time

        x = (stride_length / 2) * math.sin(phase)
        z = 0.8 + step_height * max(0, math.cos(phase))

        target = inverse_kinematics(x, z)

        data.ctrl[:] = data.qfrc_bias + kp * (target - data.qpos) - kd * data.qvel

        mujoco.mj_step(model, data)
        mujoco.mj_forward(model, data)

        viewer.sync()
        time.sleep(model.opt.timestep)
