"""Reuse only unchanged post-observation position/velocity computations.

The full measured forward pass still runs after every integration. MuJoCo's
split second stage then applies the NEW controls with the same implicitfast
integrator. No measured sample, force, reference or freshness is cached here.
Model parameters are immutable for an admitted owner, as in MujocoPlant.
"""
import mujoco

POLICY='post_observation_position_velocity_reuse_v1'

class ObservedStageReuse:
    fields=('qpos','qvel','act','eq_active','mocap_pos','mocap_quat','userdata')
    def __init__(self,model):
        self.model=model;self.snapshot=None;self.reused=self.full=0
        self.options=(model.opt.timestep,model.opt.integrator,model.opt.disableflags,model.opt.enableflags)
        if (mujoco.mj_versionString()!='3.14.0' or model.opt.integrator!=mujoco.mjtIntegrator.mjINT_IMPLICITFAST
                or model.nplugin or model.nflex or model.nmocap):
            raise ValueError('declared_observed_stage_model_required')
        self.validate()
    def validate(self):
        m=self.model
        if self.options!=(m.opt.timestep,m.opt.integrator,m.opt.disableflags,m.opt.enableflags):
            raise ValueError('immutable_observed_stage_options_required')
        if any(getattr(mujoco,'get_mjcb_'+name)()is not None for name in('control','sensor','passive')):
            raise ValueError('observed_stage_callbacks_not_supported')
    def capture_after_full_forward(self,data):
        # Private immutable exact bytes avoid temporary NumPy comparison
        # arrays. Any bit change, including signed zero, takes the full path.
        self.snapshot=(data.time,tuple(getattr(data,name).tobytes()for name in self.fields))
    def advance(self,data):
        self.validate();snapshot=self.snapshot;self.snapshot=None
        unchanged=(snapshot is not None and data.time==snapshot[0]
            and all(getattr(data,name).tobytes()==value for name,value in zip(self.fields,snapshot[1])))
        if unchanged:
            # Full forward already prepared these exact position/velocity
            # stages. Preserve source checks and recompute actuation, forces,
            # acceleration, constraints and acceleration-stage sensors.
            mujoco.mj_checkPos(self.model,data);mujoco.mj_checkVel(self.model,data)
            mujoco.mj_step2(self.model,data);self.reused+=1
        else:
            mujoco.mj_step(self.model,data);self.full+=1
