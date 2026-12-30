import mujoco
import mujoco.viewer
import numpy as np
import time
import math
import matplotlib.pyplot as plt

scene = "../simulation/Open_Duck_Playground/playground/open_duck_mini_v2/xmls/scene_flat_terrain.xml"

model = mujoco.MjModel.from_xml_path(scene)
data = mujoco.MjData(model)

timestamps = []
gyro_data = []
accel_data = []

print("Positions:", model.nq)
print("Velocities:", model.nv)
print("Actuators:", model.nu)
print("Sensors:", model.nsensor)
print("Joint positions:", data.qpos)
print("Control inputs:", data.ctrl)
for i in range(model.nsensor):
    sensor = model.sensor(i)
    print(i, sensor.name, sensor.dim[0])

for i in range(model.nu):
    actuator = model.actuator(i)
    print(i, actuator.name)

with mujoco.viewer.launch_passive(model, data) as viewer:
    while viewer.is_running():
        data.ctrl[7] = math.radians(30) * math.sin(data.time)
        mujoco.mj_step(model, data)
        viewer.sync()
        time.sleep(model.opt.timestep)
        timestamps.append(data.time)
        gyro_data.append(data.sensor("gyro").data.copy())
        accel_data.append(data.sensor("accelerometer").data.copy())

fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

axes[0].plot(timestamps, gyro_data)
axes[0].set_title("Gyroscope")
axes[0].set_ylabel("Angular velocity (rad/s)")
axes[0].legend(["X", "Y", "Z"])
axes[0].grid()

axes[1].plot(timestamps, accel_data)
axes[1].set_title("Accelerometer")
axes[1].set_ylabel("Acceleration (m/s²)")
axes[1].set_xlabel("Time (s)")
axes[1].legend(["X", "Y", "Z"])
axes[1].grid()

axes[0].set_xlim(2, 17)
axes[0].set_ylim(-0.005, 0.005)
axes[1].set_ylim(-0.2, 0.2)

plt.tight_layout()
plt.show()
