"""Barnaby with a foam ball and a goal. Simulation only.

The ball starts at x = 0 on the goal's centre line. The goal is ahead, towards +x.
"""
from dataclasses import dataclass
from xml.etree import ElementTree as ET
import math

import mujoco as mj
import numpy as np

from duck import Duck, compile_model, source_for

ROBOT = "open_duck_mini_v2.xml"
BALL_TO_LINE = .50
CLEARANCE = .0005  # Duck.reset lifts Barnaby if anything starts inside the floor.
# Contact bits (contype, conaffinity). Bit 2 belongs to the ball and goal, so it
# adds no contact between Barnaby's own parts or between his body and the floor.
SOLE, BODY, BALL, FRAME = ("1", "3"), ("0", "2"), ("2", "3"), ("2", "0")
SURFACE = dict(friction=".6", condim="3", priority="1")  # Same as the floor.
ANTENNA_MOUNT = np.array([0., .0624, .1243])  # Left holder centre in the head frame.


@dataclass(frozen=True)
class Setup:
    """Ball, goal and floor values in SI units. Replace them with measurements."""
    ball_diameter: float = .12
    ball_mass: float = .050
    goal_width: float = .60
    goal_height: float = .50
    post: float = .025
    slowdown: float = .2  # Rolling deceleration in m/s2.


def numbers(values):
    return " ".join(f"{v:.9g}" for v in values)


def fold(antenna, side):
    """Turn an antenna a quarter turn forward about its mount."""
    pos = np.array(antenna.get("pos").split(), float)
    quat = np.array(antenna.get("quat").split(), float)
    mount = ANTENNA_MOUNT * [1, side, 1]
    turn = np.array([math.sqrt(.5), 0, math.sqrt(.5), 0])
    moved, turned = np.zeros(3), np.zeros(4)
    mj.mju_rotVecQuat(moved, pos - mount, turn)
    mj.mju_mulQuat(turned, turn, quat)
    antenna.set("pos", numbers(mount + moved))
    antenna.set("quat", numbers(turned))


def football_model(setup):
    xml, assets = source_for("flat")
    robot = ET.fromstring(assets[ROBOT])
    shapes = list(robot.find("worldbody").iter("geom"))
    for geom in shapes:
        if geom.get("class") == "collision":
            bits = SOLE
        elif geom.get("mesh") == "foot_bottom_tpu":
            continue  # Visual copy of a sole.
        else:
            bits = BODY
        geom.set("contype", bits[0])
        geom.set("conaffinity", bits[1])
    left, right = (geom for geom in shapes if geom.get("mesh") == "antenna")
    fold(left, 1)
    fold(right, -1)
    assets[ROBOT] = ET.tostring(robot)

    scene = ET.fromstring(xml)
    world = scene.find("worldbody")

    def add(parent, tag, **attributes):
        return ET.SubElement(parent, tag, {k: str(v) for k, v in attributes.items()})

    def shape(body, name, bits, **attributes):
        add(body, "geom", name=name, contype=bits[0], conaffinity=bits[1], **SURFACE, **attributes)

    # Added after the robot, so its state comes last and existing indices stay valid.
    radius = setup.ball_diameter / 2
    start = [0, 0, radius + CLEARANCE]
    ball = add(world, "body", name="ball", pos=numbers(start))
    add(ball, "freejoint", name="ball")
    shape(ball, "ball", BALL, type="sphere", size=radius, mass=setup.ball_mass, rgba=".95 .42 .10 1")
    key = scene.find("keyframe/key")
    pose = [float(v) for v in key.get("qpos").split()]
    pose[0] = -1.  # Clear of the ball until an attempt places him.
    key.set("qpos", numbers([*pose, *start, 1, 0, 0, 0]))

    # A separate body. Inside the floor body, a foot on a post would count as ground contact.
    goal = add(world, "body", name="goal", pos=numbers([BALL_TO_LINE - setup.post / 2, 0, 0]))
    side = (setup.goal_width + setup.post) / 2
    top = setup.goal_height + setup.post
    bar = setup.goal_height + setup.post / 2
    for name, ends in (("left_post", [0, side, 0, 0, side, top]),
                       ("right_post", [0, -side, 0, 0, -side, top]),
                       ("crossbar", [0, -side, bar, 0, side, bar])):
        shape(goal, name, FRAME, type="cylinder", fromto=numbers(ends), size=setup.post / 2, rgba="1 1 1 1")
    return compile_model(ET.tostring(scene, encoding="unicode"), assets)


class Football(Duck):
    def __init__(self, setup=Setup()):
        self.setup = setup
        super().__init__(model=football_model(setup))
        m = self.m
        self.slowdown = setup.slowdown
        self.radius = setup.ball_diameter / 2
        self.line = BALL_TO_LINE
        self.ball = m.geom("ball").id
        self.floor_geom = m.geom("floor").id
        self.ball_pos = m.joint("ball").qposadr[0]
        self.ball_dof = m.joint("ball").dofadr[0]
        self.ball_body = m.body("ball").id
        self.goal_geoms = np.flatnonzero(m.geom_bodyid == m.body("goal").id)
        self.soles = [m.geom(f"{side}_foot_bottom_tpu").id for side in ("left", "right")]
        self.robot_geoms = np.flatnonzero(m.body_rootid[m.geom_bodyid] == self.base)

    def place(self, x, y, heading):
        """Stand Barnaby at a spot on the floor. Heading is in radians, left positive."""
        self.reset()
        self.d.qpos[:2] = x, y
        self.d.qpos[3:7] = math.cos(heading / 2), 0, 0, math.sin(heading / 2)
        mj.mj_forward(self.m, self.d)

    def roll(self):
        """One physics step, slowing the ball while it is on the floor.

        MuJoCo's rolling friction lets a slow ball roll much too far here. A force
        at the centre of a solid ball that does not slip also slows its spin, so it
        needs 7/5 of the force for a sliding body.
        """
        m, d = self.m, self.d
        force = d.xfrc_applied[self.ball_body]
        force[:2] = 0
        on_floor = any(self.ball in pair and self.floor_geom in pair for pair in d.contact.geom.tolist())
        velocity = d.qvel[self.ball_dof:self.ball_dof + 2]
        speed = math.hypot(*velocity)
        if on_floor and speed:
            # Never more than what stops the ball within this step.
            slowdown = min(self.slowdown, speed / m.opt.timestep)
            force[:2] = -1.4 * self.setup.ball_mass * slowdown / speed * velocity
        mj.mj_step(m, d)
