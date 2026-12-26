"""Gravity torques from the URDF (Pinocchio), optionally with a payload at the last link."""

import numpy as np
import pinocchio as pin


class GravityModel:
    def __init__(self, urdf, joint_names, payload_mass=0.0, payload_com=(0, 0, 0), payload_link=None):
        self.model = pin.buildModelFromUrdf(urdf)
        self.joint_names = joint_names
        self.qi, self.vi = [], []
        for n in joint_names:
            if not self.model.existJointName(n):
                raise ValueError(f"joint {n} not in URDF {urdf}")
            j = self.model.joints[self.model.getJointId(n)]
            self.qi.append(j.idx_q)
            self.vi.append(j.idx_v)
        self.set_payload(payload_mass, payload_com, payload_link)

    def set_payload(self, mass, com=(0, 0, 0), link=None):
        """Add a point mass rigidly attached to `link` (default: parent of the last arm joint)."""
        self.data = None
        m = self.model
        if not hasattr(self, "_base_inertia"):
            self._base_inertia = [m.inertias[i].copy() for i in range(m.njoints)]
        for i in range(m.njoints):
            m.inertias[i] = self._base_inertia[i].copy()
        if mass > 0:
            jid = m.getJointId(self.joint_names[-1]) if link is None else m.frames[m.getFrameId(link)].parentJoint
            m.inertias[jid] = m.inertias[jid] + pin.Inertia(mass, np.array(com, float), np.zeros((3, 3)))
        self.data = m.createData()

    def __call__(self, q):
        """Gravity torque for each joint in joint_names, given their positions."""
        qf = pin.neutral(self.model)
        for i, x in zip(self.qi, q):
            qf[i] = x
        g = pin.computeGeneralizedGravity(self.model, self.data, qf)
        return [float(g[i]) for i in self.vi]
