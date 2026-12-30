import mujoco
import mujoco.viewer
import time
import math

model = mujoco.MjModel.from_xml_path("ball.xml")
data = mujoco.MjData(model)

print("Positions:", model.nq)
print("Velocities:", model.nv)
print("Actuators:", model.nu)
print("Timestep:", model.opt.timestep)

print("Current position:", data.qpos)
print("Current velocity:", data.qvel)
print("Control input:", data.ctrl)

with mujoco.viewer.launch_passive(model, data) as viewer:
    with viewer.lock():
        viewer.cam.lookat[:] = [0, 0, 0.75]
        viewer.cam.distance = 2.0
        viewer.cam.azimuth = 90
        viewer.cam.elevation = 0

    kp = 100
    kd = 10
    target_angle = 0.0
    gear_ratio = model.actuator_gear[0, 0]

    while viewer.is_running():
        current_angle = data.qpos[0]
        current_velocity = data.qvel[0]

        torque = (
            kp * (target_angle - current_angle)
            - kd * current_velocity
            - 5.3955 * math.cos(current_angle)
        )
        data.ctrl[0] = torque / gear_ratio
        mujoco.mj_step(model, data)
        print(
            f"Motor: {data.actuator_force[0]:.3f} Nm | "
            f"Joint: {data.qfrc_actuator[0]:.3f} Nm"
        )

        viewer.sync()
        time.sleep(model.opt.timestep)

        if data.time < 2:
            target_angle = 0.0
        elif data.time < 4:
            target_angle = 0.5
        elif data.time < 6:
            target_angle = -0.5
        else:
            target_angle = 0.0
