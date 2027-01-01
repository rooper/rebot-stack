"""Gravity torques from the URDF (Pinocchio), optionally with a payload at the last link."""

import numpy as np
import pinocchio as pin


class GravityModel:
    def __init__(self, urdf, joint_names, payload_mass=0.0, payload_com=(0, 0, 0), payload_link=None,
                 strip_links=()):
        """strip_links: URDF links that are not fitted (e.g. the gripper, swapped for another tool);
        their mass is removed, their frames stay."""
        if strip_links:
            import re
            xml = open(urdf).read()
            for name in strip_links:
                m = re.search(rf'<link\s+name="{re.escape(name)}"\s*>.*?</link>', xml, re.S)
                if not m:
                    raise ValueError(f"strip_links: no link {name!r} in {urdf}")
                xml = xml[:m.start()] + re.sub(r"<inertial>.*?</inertial>", "", m.group(0), flags=re.S) + xml[m.end():]
            self.model = pin.buildModelFromXML(xml)
        else:
            self.model = pin.buildModelFromUrdf(urdf)
        self.joint_names = joint_names
        self.qi, self.vi = [], []
        for n in joint_names:
            if not self.model.existJointName(n):
                raise ValueError(f"joint {n} not in URDF {urdf}")
            j = self.model.joints[self.model.getJointId(n)]
            self.qi.append(j.idx_q)
            self.vi.append(j.idx_v)
        # the configured payload (the fitted tool's mass) is part of the arm; set_payload() adds to it
        self.set_payload(payload_mass, payload_com, payload_link)
        self._base_inertia = [self.model.inertias[i].copy() for i in range(self.model.njoints)]

    def set_payload(self, mass, com=(0, 0, 0), link=None):
        """Add a point mass rigidly attached to `link` (default: parent of the last arm joint)."""
        self.data = None
        m = self.model
        if not hasattr(self, "_base_inertia"):
            self._base_inertia = [m.inertias[i].copy() for i in range(m.njoints)]
        for i in range(m.njoints):
            m.inertias[i] = self._base_inertia[i].copy()
        if mass > 0:
            c = np.array(com, float)
            if link is None:
                jid = m.getJointId(self.joint_names[-1])
            else:
                if not m.existFrame(link):
                    raise ValueError(f"payload link {link!r} not in the model")
                f = m.frames[m.getFrameId(link)]
                jid, c = f.parentJoint, f.placement.act(c)     # com is given in the link's own frame
            m.inertias[jid] = m.inertias[jid] + pin.Inertia(mass, c, np.zeros((3, 3)))
        self.data = m.createData()

    def __call__(self, q):
        """Gravity torque for each joint in joint_names, given their positions."""
        qf = pin.neutral(self.model)
        for i, x in zip(self.qi, q):
            qf[i] = x
        g = pin.computeGeneralizedGravity(self.model, self.data, qf)
        return [float(g[i]) for i in self.vi]
