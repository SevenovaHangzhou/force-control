"""MuJoCo test-only 15-axis plant with four or ten compliant pads and a stationary box face."""

import xml.etree.ElementTree as ET

import mujoco as mj
import numpy as np
from scipy.spatial.transform import Rotation

from fixture import make_model, arm_fixture

# The RPZ synthetic fixture calls the M2 'updown' axis 'lift'. Reorder by name.
NAMES = tuple(f"{s}_joint{i}" for s in ("right", "left") for i in range(1, 8)) + (
    "lift",
)


def numbers(v):
    return " ".join(map(str, v))


def xyzquat(r):
    return numbers(np.roll(Rotation.from_matrix(r).as_quat(), 1))


class Plant:
    def __init__(
        self,
        mode,
        gap=0.008,
        tilt_deg=0.0,
        *,
        side="right",
        model=None,
        ten=False,
        tilt_axis="roll",
    ):
        self.side, self.ten = side, ten
        self.tilt_axis = {"roll": "x", "pitch": "y"}[tilt_axis]
        self.fixture = arm_fixture(model or make_model(), side)
        r = self.fixture
        self.model = r.solver.model
        self.chain = self.model.chains[side]
        self.p = r.session.p.copy()
        self.normal = np.array([0.0, 1.0, 0.0] if mode == "side" else [0.0, 0.0, -1.0])
        t, _ = self.chain.fk_jacobian(np.array([self.p[n] for n in self.chain.names]))
        self.cup = np.eye(4)
        # Cup +Z points into the box. The simulator sensor frame is the synthetic TCP.
        face = Rotation.from_euler(
            "x", -90 if mode == "side" else 180, degrees=True
        ).as_matrix()
        self.cup[:3, :3] = t[:3, :3].T @ face
        self.cup[:3, 3] = t[:3, :3].T @ (self.normal * 0.10)
        r.solver.tcp_cup = self.cup
        r.solver.axis = self.normal
        params = r.solver.params
        params["surface_mode"] = "horizontal_side" if mode == "side" else "top_suction"
        params["forward"]["axis_reference"] = self.normal.tolist()
        params["r_sc_m"] = self.cup[:3, 3].tolist()
        params["q_c_s_xyzw"] = (
            Rotation.from_matrix(self.cup[:3, :3].T).as_quat().tolist()
        )
        self.center = (t @ self.cup)[:3, 3]
        self.radius = 0.006
        self.attached = False
        self.pad_offsets = [
            (x, y, -self.radius) for x in (-0.06, 0.06) for y in (-0.06, 0.06)
        ]
        if ten:
            self.pad_offsets = [
                (x, y, -self.radius)
                for x in (-0.06, 0.06)
                for y in np.linspace(-0.06, 0.06, 5)
            ]
        self.data_model = self._build(face, gap, tilt_deg)
        m = self.data_model
        self.data = mj.MjData(m)
        self.qid = [m.joint(n).qposadr[0] for n in NAMES]
        self.vid = [m.joint(n).dofadr[0] for n in NAMES]
        self.actid = [m.actuator(n).id for n in NAMES]
        self.data.qpos[self.qid] = self.data.ctrl[self.actid] = [
            self.p[n] for n in NAMES
        ]
        mj.mj_forward(m, self.data)
        self.pad_geoms = {
            m.geom("tip" + str(i)).id for i in range(len(self.pad_offsets))
        }
        self.box_id = m.geom("box").id
        np.testing.assert_allclose(self.pose(), t @ self.cup, rtol=0, atol=1e-10)

    def _build(self, face, gap, tilt):
        doc = ET.Element("mujoco", model="synthetic_rpz")
        ET.SubElement(doc, "compiler", angle="radian")
        ET.SubElement(
            doc,
            "option",
            gravity="0 0 0",
            timestep=".001",
            integrator="implicitfast",
            iterations="80",
            tolerance="1e-11",
        )
        world = ET.SubElement(doc, "worldbody")
        bodies = {"world": world}
        motors = ET.SubElement(doc, "actuator")
        for joint in ET.fromstring(self.model.xml).findall("joint"):
            parent = bodies[joint.find("parent").get("link")]
            name = joint.get("name")
            child = joint.find("child").get("link")
            body = bodies[child] = ET.SubElement(
                parent, "body", name=child, pos=joint.find("origin").get("xyz")
            )
            ET.SubElement(
                body, "inertial", pos="0 0 0", mass=".15", diaginertia=".002 .002 .002"
            )
            ET.SubElement(
                body,
                "joint",
                name=name,
                type="slide" if name == "lift" else "hinge",
                axis=joint.find("axis").get("xyz"),
                armature=".12",
                damping="200",
                limited="true",
                range="-2 2",
            )
            ET.SubElement(motors, "position", joint=name, name=name, kp="60000")
        mount = ET.SubElement(
            bodies[self.side + "_link7"],
            "body",
            name="cup",
            pos=numbers(self.cup[:3, 3]),
            quat=xyzquat(self.cup[:3, :3]),
        )
        if self.ten:
            ET.SubElement(
                mount, "inertial", pos="0 0 0", mass=".1", diaginertia=".001 .001 .001"
            )
            ET.SubElement(mount, "site", name="ft", pos="0 0 -.1")
            sensors = ET.SubElement(doc, "sensor")
            for kind in ("force", "torque"):
                ET.SubElement(sensors, kind, name=kind, site="ft")
        for i, p in enumerate(self.pad_offsets):
            pad = ET.SubElement(mount, "body", name=f"pad{i}", pos=numbers(p))
            ET.SubElement(
                pad,
                "joint",
                type="slide",
                axis="0 0 1",
                stiffness="300" if self.ten else "750",
                damping="3",
            )
            ET.SubElement(
                pad,
                "geom",
                name=f"tip{i}",
                type="sphere",
                size=str(self.radius),
                mass=".015",
                condim="1",
                solref=".003 1",
            )
        rot = face @ Rotation.from_euler(self.tilt_axis, tilt, degrees=True).as_matrix()
        self.box_normal = rot[:, 2]
        ET.SubElement(
            world,
            "geom",
            name="box",
            type="box",
            size=".3 .3 .05",
            condim="1",
            pos=numbers(self.center + self.normal * gap + rot[:, 2] * 0.05),
            quat=xyzquat(rot),
            solref=".003 1",
        )
        self.xml = doc
        return mj.MjModel.from_xml_string(ET.tostring(doc, encoding="unicode"))

    def attach(self):
        """Synthetic pickup only. Weld the box at its measured transform, with a test mass."""
        self.attached = True
        d = self.data
        pose = self.pose()
        center = pose[:3, :3].T @ (d.geom("box").xpos - pose[:3, 3])
        rotation = pose[:3, :3].T @ d.geom("box").xmat.reshape(3, 3)
        world = self.xml.find("worldbody")
        box = world.find('geom[@name="box"]')
        world.remove(box)
        body = ET.SubElement(
            world.find('.//body[@name="cup"]'),
            "body",
            name="payload",
            pos=numbers(center),
            quat=xyzquat(rotation),
        )
        # The rigid payload belongs to the cup; do not collide with its own pads.
        ET.SubElement(
            body,
            "geom",
            name="box",
            type="box",
            size=box.get("size"),
            mass=".5",
            contype="0",
            conaffinity="0",
        )
        m = mj.MjModel.from_xml_string(ET.tostring(self.xml, encoding="unicode"))
        self.data_model = m
        self.data = mj.MjData(m)
        self.data.qpos[:] = d.qpos
        self.data.qvel[:] = d.qvel
        self.data.ctrl[:] = d.ctrl
        self.data.xfrc_applied[m.body("payload").id, 2] = -0.5 * 9.80665
        mj.mj_forward(m, self.data)
        np.testing.assert_allclose(
            self.data.geom("box").xpos, d.geom("box").xpos, atol=1e-9
        )

    def feedback(self):
        return self.data.qpos[self.qid].copy(), self.data.qvel[self.vid].copy()

    def pose(self):
        b = self.data.body("cup")
        pose = np.eye(4)
        pose[:3, :3] = b.xmat.reshape(3, 3)
        pose[:3, 3] = b.xpos
        return pose

    def wrench(self):
        if self.ten:
            force, moment = -self.data.sensordata.reshape(2, 3)
            return np.r_[force, moment - np.cross([0, 0, 0.1], force)]
        pose = self.pose()
        out = np.zeros(6)
        contact = np.zeros(6)
        for i, c in enumerate(self.data.contact):
            if self.box_id not in c.geom or not any(
                int(g) in self.pad_geoms for g in c.geom
            ):
                continue
            mj.mj_contactForce(self.data_model, self.data, i, contact)
            # MuJoCo contact force acts on geom2. Convert to the cup centre and axes.
            sign = 1.0 if c.geom[0] == self.box_id else -1.0
            force = sign * c.frame.reshape(3, 3).T @ contact[:3]
            out[:3] += force
            out[3:] += np.cross(c.pos - pose[:3, 3], force)
        return np.r_[pose[:3, :3].T @ out[:3], pose[:3, :3].T @ out[3:]]

    def step(self, command):
        self.data.ctrl[self.actid] = command
        mj.mj_step(self.data_model, self.data)
        # mj_step advances qpos after computing site transforms and contact forces.
        # Refresh both before the same-clock RPZ sample or a payload attachment.
        mj.mj_forward(self.data_model, self.data)
        if not np.isfinite(self.data.qpos).all() or any(
            w.number for w in self.data.warning
        ):
            raise RuntimeError("INVALID_SIMULATION")
