"""Estimate-only analytical return planning; independent continuous MuJoCo execution."""
import numpy as np
import mujoco as m
from .forward_flight import BallState, predict_states
from .inverse_contact import solve_contact
from .surface_contact import ContactLaw
from .rgb_table_scene import scene_xml, launch
from .ball_physics import MASS, RADIUS, Aerodynamics, CONTACT_SOLIMP
from .inverse_contact_dynamics import _quat_from_z
from .contact_comparison import STIFFNESS, DAMPING


def plan_return(fit, deadline_s):
    """Use the accepted exact-target contact inverse, no simulator trials.

    Goal is a return VELOCITY (-5 x, +3 z, mirrored for reverse incoming),
    retaining estimated spin. This is not an optimized landing target.
    """
    state = predict_states(BallState(fit.position,fit.velocity,fit.spin,fit.epoch),[1+deadline_s],dt=fit.dt)[0]
    direction = -1. if state.velocity[0] >= 0 else 1.
    desired = np.array([5*direction,0.,3.])
    solved = solve_contact(state.velocity,state.spin,desired,state.spin,ContactLaw(.8,.3))
    if solved.status != 'solved':
        return None
    requested_states=predict_states(BallState(state.position,desired,state.spin,1+deadline_s),np.linspace(1+deadline_s,1+deadline_s+.65,41),dt=.002)
    return dict(requested_outgoing_path=[s.position.tolist() for s in requested_states],
                contact_position=state.position.tolist(),normal=solved.surface.normal.tolist(),
                surface_velocity=solved.surface.point_velocity.tolist(),deadline_s=deadline_s,
                estimated_incoming_velocity=state.velocity.tolist(),estimated_incoming_spin=state.spin.tolist(),
                requested_outgoing_velocity=desired.tolist(),predicted_outgoing_velocity=solved.replay.velocity.tolist(),
                planner='accepted analytical solve_contact; velocity goal, no landing/net optimization')


def world_xml():
    racket = '''<body name="racket" pos="0 0 -10"><freejoint/><inertial pos="0 0 0" mass="1000000" diaginertia="1000000 1000000 1000000"/><geom name="racket_geom" type="cylinder" size=".12 .008" rgba=".8 .12 .18 1" contype="0" conaffinity="0"/></body>'''
    pair = f'<contact><pair geom1="ball" geom2="racket_geom" condim="3" friction=".3 .3 0 0 0" solref="{-STIFFNESS} {-DAMPING}" solimp="{CONTACT_SOLIMP}"/></contact>'
    return scene_xml().replace('</worldbody>',racket+'</worldbody>').replace('</mujoco>',pair+'</mujoco>')


def execute_return(seed, case, updates, config, policy='aware', follow=.65):
    """Latest effective plan until fixed 40 ms pre-hit commit, then one stroke.

    Unconstrained prescribed racket positioning at activation is explicit; after
    commitment it translates continuously through the predicted contact point.
    No ball assignment except its launch. No truth feedback into selection/motion.
    """
    xml = world_xml(); model=m.MjModel.from_xml_string(xml); data=m.MjData(model)
    ball=model.body('ball').id; racket=model.body('racket').id
    bq=model.jnt_qposadr[model.body_jntadr[ball]]; bv=model.jnt_dofadr[model.body_jntadr[ball]]
    rq=model.jnt_qposadr[model.body_jntadr[racket]]; rv=model.jnt_dofadr[model.body_jntadr[racket]]
    p,v,w=launch(seed,case)
    data.qpos[bq:bq+3]=p; data.qvel[bv:bv+3]=v; data.qvel[bv+3:bv+6]=w
    data.qpos[rq:rq+3]=[0,0,-10]
    cutoff=max(.31,config.hit_time_s-.04)
    candidates=[u for u in updates if u['effective_s'] <= cutoff and u['result'].get('return_plan') is not None and u.get(policy+'_point') is not None]
    candidates.sort(key=lambda u:u['effective_s'])
    chosen=candidates[-1] if candidates else None
    active=None; outgoing=None; onset=None; count=0; was=False; env=[]; prev=set()
    names=('times','positions','velocities','spins','quaternions','racket_positions','racket_quaternions','contact')
    samples={k:[] for k in names}
    aero=Aerodynamics(); vel=np.zeros(6); gb=model.geom('ball').id; gr=model.geom('racket_geom').id
    duration=config.hit_time_s+follow; dt=.0001; total=round(duration/dt); stride=round(1/(120*dt))
    for k in range(total+1):
        t=k*dt
        # Only a command whose effect time has elapsed can move the racket.
        if t >= cutoff-1e-12 and chosen is not None:
            active=chosen
        if active is not None:
            plan=active['result']['return_plan']; n=np.asarray(plan['normal']); u=np.asarray(plan['surface_velocity'])
            anchor=np.asarray(active[policy+'_point'])-(RADIUS+.008)*n
            data.qpos[rq:rq+3]=anchor+u*(t-config.hit_time_s)
            data.qpos[rq+3:rq+7]=_quat_from_z(n)
            data.qvel[rv:rv+3]=u; data.qvel[rv+3:rv+6]=0
        else:
            data.qpos[rq:rq+3]=[0,0,-10]; data.qvel[rv:rv+6]=0
        m.mj_forward(model,data); m.mj_objectVelocity(model,data,m.mjtObj.mjOBJ_BODY,ball,vel,0)
        others=set()
        for j in range(data.ncon):
            c=data.contact[j]; ids={int(c.geom1),int(c.geom2)}
            if gb in ids: others.update(ids-{gb})
        touching=gr in others
        if touching and not was:
            count+=1
            if onset is None: onset=t
        if was and not touching and outgoing is None:
            outgoing=dict(time_s=t,position=data.qpos[bq:bq+3].tolist(),velocity=vel[3:].tolist(),spin=vel[:3].tolist())
        for other in others-prev-{gr}:
            env.append(dict(time_s=t,object=model.geom(other).name,position=data.qpos[bq:bq+3].tolist()))
        if k%stride==0 or k==total:
            vals=(t,data.qpos[bq:bq+3],vel[3:],vel[:3],data.qpos[bq+3:bq+7],data.qpos[rq:rq+3],data.qpos[rq+3:rq+7],touching)
            for name,value in zip(names,vals):samples[name].append(np.asarray(value).tolist())
        if k==total:break
        force,torque=aero.wrench(vel[3:],vel[:3]); data.xfrc_applied[ball,:3]=force; data.xfrc_applied[ball,3:]=torque
        m.mj_step(model,data); was=touching; prev=others
    return dict(xml=xml,**samples,contact_count=count,contact_time=onset,outgoing=outgoing,environment_contacts=env,
                committed_update=None if chosen is None else chosen['id'],commit_cutoff_s=cutoff,
                activation_s=None if chosen is None else cutoff,
                note='Independent native contact; only launch initializes ball. Latest effective plan before deadline-40ms frozen; unconstrained placement at fixed commit time then continuous translation. No world feedback.')
