"""CAD-frame forward and damped least-squares inverse leg kinematics.

Uses compiled joint transforms and toe sites, rather than assumed segment lengths.
The base stays fixed during an IK solve; all coordinates are world-frame meters.
"""
import numpy as np


class LegKinematics:
    def __init__(self, model, leg):
        import mujoco
        self.mj=mujoco
        self.model=model
        self.data=mujoco.MjData(model)
        self.joints=[model.joint(leg+'_'+part).id for part in ('hip','knee')]
        self.qids=[int(model.jnt_qposadr[j]) for j in self.joints]
        self.dofs=[int(model.jnt_dofadr[j]) for j in self.joints]
        self.site=model.site(leg+'_toe').id

    def forward(self, angles):
        angles=np.asarray(angles,dtype=float)
        if angles.shape!=(2,) or not np.all(np.isfinite(angles)):
            raise ValueError('Angles must be two finite radians')
        self.data.qpos[self.qids]=angles
        self.mj.mj_forward(self.model,self.data)
        return self.data.site_xpos[self.site].copy()

    def inverse(self, target, initial=(0.,0.), tolerance=1e-5, iterations=100):
        target=np.asarray(target,dtype=float)
        if target.shape!=(3,) or not np.all(np.isfinite(target)):
            raise ValueError('Target must be three finite world coordinates')
        q=np.asarray(initial,dtype=float).copy()
        limits=self.model.jnt_range[self.joints]
        if q.shape!=(2,) or not np.all(np.isfinite(q)) or np.any(q<limits[:,0]) or np.any(q>limits[:,1]):
            raise ValueError('IK initial angles must be two finite radians within joint limits')
        if not np.isfinite(tolerance) or tolerance<=0 or not isinstance(iterations,int) or iterations<1:
            raise ValueError('IK tolerance and iteration count must be positive')
        for _ in range(iterations):
            error=target-self.forward(q)
            if np.linalg.norm(error)<tolerance:return q
            jac=np.zeros((3,self.model.nv))
            self.mj.mj_jacSite(self.model,self.data,jac,None,self.site)
            j=jac[:,self.dofs]
            step=j.T@np.linalg.solve(j@j.T+np.eye(3)*1e-6,error)
            q=np.clip(q+np.clip(step,-.15,.15),limits[:,0],limits[:,1])
        residual=float(np.linalg.norm(target-self.forward(q)))
        raise ValueError(f'IK target unreachable within limits; residual {residual:.6g} m')
