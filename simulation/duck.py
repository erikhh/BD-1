"""Barnaby in MuJoCo. All observations and actions stay inside the simulation."""
from pathlib import Path
import math
import numpy as np
import mujoco as mj
import onnxruntime as ort

ROOT = Path(__file__).resolve().parent
XML = ROOT / "Open_Duck_Playground/playground/open_duck_mini_v2/xmls"
DT = 0.02
SCENES = {"flat": "flat_terrain", "play": "flat_terrain_backlash",
          "rough": "rough_terrain_backlash", "steps": "flat_terrain_backlash"}


def source_for(scene, mm=6):
    """Private scene XML and its files, before compiling."""
    # Load a private copy so the upstream robot and scene files stay untouched.
    xml = (XML / ("scene_" + SCENES[scene] + ".xml")).read_text()
    xml = xml.replace('file="assets/hfield.png"', 'file="hfield.png"')
    xml = xml.replace('shadowsize="8192"', 'shadowsize="2048"')
    xml = xml.replace('rgb1="1 1 1" rgb2="1 1 1" markrgb="0 0 0"',
                      'rgb1=".24 .33 .38" rgb2=".29 .39 .44" markrgb=".50 .65 .67"')
    xml = xml.replace('rgb1="1 1 1" rgb2="1 1 1"', 'rgb1=".18 .27 .34" rgb2=".75 .85 .88"')
    xml = xml.replace('reflectance=".8"', 'reflectance="0"')
    xml = xml.replace('<body name="floor">', '<light pos="0 -1 3" dir="0 .3 -1" type="directional" diffuse=".4 .4 .4"/><body name="floor">')
    if scene == "steps":
        # Alternating raised strips across the track. mm is height, not half-height.
        strips = []
        for i in range(18):
            h = mm * (1 if i % 2 == 0 else .6) / 1000
            strips.append(f'<geom name="strip{i}" type="box" pos="{.25+i*.26} 0 {h/2}" '
                          f'size=".058 .65 {h/2}" contype="1" conaffinity="0" priority="1" '
                          'friction=".6" condim="3" rgba=".89 .58 .22 1"/>')
        xml = xml.replace('<body name="floor">', '<body name="floor">' + ''.join(strips))
    assets = {p.name: p.read_bytes() for p in [*XML.glob("*.xml"), *XML.glob("assets/*.stl"),
                                               XML / "assets/hfield.png"]}
    return xml, assets


def compile_model(xml, assets):
    model = mj.MjModel.from_xml_string(xml, assets=assets)
    model.opt.timestep = .002
    return model


def model_for(scene, mm=6):
    return compile_model(*source_for(scene, mm))


class Duck:
    def __init__(self, scene="flat", mm=6, model=None):
        self.scene = scene
        self.m = m = model_for(scene, mm) if model is None else model
        self.d = mj.MjData(m)
        options = ort.SessionOptions()
        options.intra_op_num_threads = 1
        options.inter_op_num_threads = 1
        self.net = ort.InferenceSession(str(ROOT / "BEST_WALK_ONNX_2.onnx"), options,
                                         providers=["CPUExecutionProvider"])
        assert self.net.get_inputs()[0].shape == [1,101] and m.nu == 14
        assert self.net.get_outputs()[0].shape == [1,14]
        self.home = m.keyframe("home").ctrl.copy()
        ids = m.actuator_trnid[:,0]
        self.qindex, self.vindex = m.jnt_qposadr[ids], m.jnt_dofadr[ids]
        self.base = m.body("base").id
        self.floor = m.body("floor").id
        self.feet = [m.body(name).id for name in ("foot_assembly", "foot_assembly_2")]
        self.reset()

    def reset(self):
        mj.mj_resetDataKeyframe(self.m, self.d, self.m.keyframe("home").id)
        mj.mj_forward(self.m,self.d)
        # The supplied home pose starts below the contact surface. Keep x,y and joint angles.
        for _ in range(5):
            depth = -min(self.d.contact.dist, default=0.)
            if depth <= 1e-6:
                break
            self.d.qpos[2] += depth + .0002
            mj.mj_forward(self.m,self.d)
        if min(self.d.contact.dist, default=0.) < -1e-5:
            raise ValueError("Both soles must start clear of the ground")
        self.history = np.zeros((3,14))
        self.target = self.home.copy()
        self.tick = 0
        self.cmd = np.zeros(7)
        self.phase = np.array([1.,0.])
        self.touch = np.zeros(2)
        self.shove = 0.
        self.shove_ticks = 0
        self.tilt = 0.
        self.fallen = False

    def push(self, force):
        self.shove, self.shove_ticks = force, 6  # 120 ms lateral force at the torso

    def step(self, correction=None):
        d, m = self.d, self.m
        d.xfrc_applied[self.base,1] = self.shove if self.shove_ticks else 0.
        self.shove_ticks = max(0, self.shove_ticks-1)
        mj.mj_step(m, d, nstep=10)
        self.tick += 1
        # Same clock and 101-value input order as Playground's mujoco_infer.py.
        # The reference file has a 0.54 s gait cycle at 50 Hz (27 samples).
        phase = math.tau * (self.tick % 27) / 27
        self.phase[:] = math.cos(phase), math.sin(phase)
        self.touch[:] = self.feet_down()
        gyro, accel, _ = self.imu()
        obs = np.concatenate([gyro, accel,
                              self.cmd, d.qpos[self.qindex]-self.home, d.qvel[self.vindex]*.05,
                              self.history.ravel(), self.target, self.touch, self.phase])
        action = self.net.run(None, {"obs": obs[None,:].astype(np.float32)})[0][0]
        if not np.isfinite(action).all():
            raise FloatingPointError("Invalid policy output")
        self.history[1:] = self.history[:-1].copy()
        self.history[0] = action
        wanted = self.home + .25*action
        if correction is not None:
            # Small extra target angles, ankle and hip roll on each side.
            wanted[[1,4,10,13]] += .045*np.clip(correction,-1,1)
        self.target = np.clip(wanted, self.target-5.24*DT, self.target+5.24*DT)
        d.ctrl[:] = self.target
        self.check_fall()
        if not np.isfinite(d.qpos).all() or abs(d.time-self.tick*DT)>1e-5:
            raise FloatingPointError("Unexpected simulation reset")

    def imu(self):
        """Gyro, accelerometer and upright component. The offset compensates for the IMU mount."""
        d = self.d
        return d.sensor("gyro").data, d.sensor("accelerometer").data + [1.3,0,0], d.xmat[self.base,8]

    def feet_down(self):
        pairs = self.m.geom_bodyid[self.d.contact.geom]
        on_floor = (pairs == self.floor).any(1)
        return [bool(((pairs == foot).any(1) & on_floor).any()) for foot in self.feet]

    def check_fall(self):
        self.tilt = math.degrees(math.acos(np.clip(self.d.xmat[self.base,8], -1, 1)))
        self.fallen = self.tilt > 55 or self.d.qpos[2] < .075
        return self.fallen

    def features(self):
        # The added policy sees IMU, foot contacts, gait clock and speed request only.
        return np.clip(np.r_[self.d.sensor("gyro").data*.4,
                             self.d.sensor("accelerometer").data*.1,
                             self.touch, self.phase, self.cmd[0]*8],-5,5).astype(np.float32)
