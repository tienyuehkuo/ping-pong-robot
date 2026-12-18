"""Finite two-peer rally: real RGB, unchanged return callbacks, one native world."""
from dataclasses import asdict, replace
from time import perf_counter
import mujoco as m
import numpy as np
from ..controller_callbacks import controller_callbacks
from ..virtual_time import TimingConfig, run_pipeline
from ..bounce_receive import CAPTURE_END_S
from ..world_profile import WORLD_PROFILE
from ..ball_physics import RADIUS
from .rgb_table_scene import capture_schedule
from .rgb_demo import png, validate
from .return_targets import scenario_target, TARGET_GALLERY_VERSION
from .rally_world import RallyWorld, LiveCapture


class ReturnPeer:
    """Same receive system on each side; private segment state and history."""
    def __init__(self,side,cameras,config):
        self.side,self.cameras=side,cameras
        self.config=replace(config,receiving_side=side,receive_after_bounce=True,
            scheduler='concurrent',hit_time_s=1.2,anytime=False,rail_loops=False,estimator_refresh=False)
        self.legs=[]
        self.busy_until_s=0.

    def receive(self,world,renderer,seed,case,turn):
        origin=world.time
        target=scenario_target(seed,case+2*turn,self.side)
        # A commanded handoff starts a new flight segment, not a truth contact.
        callbacks=controller_callbacks(self.cameras,self.config,True,target)
        source=LiveCapture(world,renderer,self.side,origin)
        schedules=capture_schedule(seed,case+turn,end_s=CAPTURE_END_S)
        captures=[dict(id=f'{turn}:{c}:{i}',camera=c,capture_s=float(t))
            for c,ts in enumerate(schedules) for i,t in enumerate(ts)]
        pipeline=run_pipeline(captures,self.config,callbacks['detect'],callbacks['solve'],
            seed=seed+case+turn,plan=callbacks['plan'],capture_provider=source)
        # Do not move world to callback drain time: opponent observes while this
        # finite segment drains. Costs/trace remain reported, never erased.
        end=max((t['end_s'] for t in pipeline['trace']),default=0.)
        self.busy_until_s=origin+end
        commitment=source.commitment
        chosen=None if commitment is None else next(u for u in pipeline['updates'] if u['id']==commitment['update_id'])
        leg=dict(turn=turn,side=self.side,origin_s=origin,target=asdict(target),
            config=asdict(self.config),acquisition=source.captured,
            commitment=commitment,metrics=pipeline['metrics'],
            trace=pipeline['trace'],estimates=pipeline['estimates'],updates=pipeline['updates'],
            observations=pipeline['observations'],drain_until_s=self.busy_until_s)
        self.legs.append(leg)
        return leg,chosen


def rally_failure(events,side,begin,end):
    """Evaluator-only; never used to choose interception or racket motion."""
    relevant=[e for e in events if begin-1e-9<=e['time_s']<=end+1e-9]
    hits=[e for e in relevant if e['object'] in ('racket_geom','racket_negative_geom')]
    expected='racket_geom' if side==1 else 'racket_negative_geom'
    if any(e['object'] not in ('table','racket_geom','racket_negative_geom') for e in relevant):
        return 'net_or_environment_contact'
    if len(hits)!=1 or hits[0]['object']!=expected:return 'missed_or_multiple_racket_contacts'
    tables=[e for e in relevant if e['object']=='table' and e['time_s']<hits[0]['time_s']]
    if len(tables)!=1 or side*tables[0]['position'][0]<=0:return 'invalid_receive_bounce'
    return None


def make_batch(config):
    from threadpoolctl import threadpool_limits
    # Match the existing process lanes' single-thread numerical libraries.
    with threadpool_limits(limits=1):
        return _make_batch(config)


def _make_batch(config):
    seed,case,mode=config['seed'],config['case'],config['mode']
    validate(seed,case,mode)
    if mode!='clean':raise ValueError('Simple rally currently supports clean RGB only')
    turns=int(config.get('rally_turns',8))
    if not 1<=turns<=24:raise ValueError('rally_turns must be 1..24')
    timing=TimingConfig(**config['timing'])
    started=perf_counter();world=RallyWorld(seed,case)
    peers={s:ReturnPeer(s,world.cameras(s),timing) for s in (1,-1)}
    side=1 if case%2==0 else -1
    legs=[];failure=None;successful=0
    with m.Renderer(world.model,height=480,width=640) as renderer:
        for turn in range(turns):
            peer=peers[side]
            # If the same peer is still draining its previous segment, it cannot
            # start a fresh owner early. Waiting advances the physical world.
            if peer.busy_until_s>world.time:world.advance(peer.busy_until_s)
            leg,chosen=peer.receive(world,renderer,seed,case,turn)
            legs.append(leg)
            if chosen is None:
                world.advance(max(world.time,leg['origin_s']+1.2))
                failure=('net_or_environment_contact' if any(
                    e['time_s']>=leg['origin_s'] and e['object'] not in
                    ('table','racket_geom','racket_negative_geom') for e in world.events)
                    else 'no_valid_return_before_deadline');break
            hit=leg['origin_s']+chosen['result']['return_plan']['deadline_s']
            world.advance(hit+.06)
            failure=rally_failure(world.events,side,leg['origin_s'],world.time)
            leg['failure']=failure
            if failure:break
            successful+=1
            # Transition is scheduled from the command deadline, never actual hit
            # time/velocity. World contact truth may only end an invalid rally.
            side=-side
    playback_end=finish_outgoing_flight(world)
    world.record_final_sample()
    # Remove private fit objects before JSON export. No truth trajectory goes to peers.
    for peer in peers.values():
        for leg in peer.legs:
            for value in leg['estimates']+leg['updates']:value['result'].pop('_fit',None)
    samples=world.samples
    returns=return_landings(world.events,legs)
    assets=render_playback(world.xml,samples,legs)
    return dict(settings=dict(seed=seed,case=case,mode=mode),duration_s=world.time,
        samples=samples,events=world.events,legs=legs,playback_end=playback_end,
        return_landings=returns,
        contact_diagnostics=dict(max_penetration_m=world.max_penetration,
            activation_overlap=list(world.activation_overlap.values())),
        summary=dict(legal_receives=successful,opponent_table_returns=sum(r['landed_in'] for r in returns),
            attempted_receives=len(legs),
            stop_reason=failure or 'turn_limit',offline_generation_wall_s=perf_counter()-started),
        target_gallery_version=TARGET_GALLERY_VERSION,
        timing_scope='Finite alternating receive windows. Measured callback costs in modeled concurrent lanes; not production process/IPC throughput. Rendering excluded. Earlier acquired frames drain; peers own separate flight segments.',
        world_scope='One continuous MuJoCo world, two prescribed finite rackets, one ball initialization. Real current-world RGB only; no fitted-state sharing, world-state planning or outcome-based retries.'),assets


def finish_outgoing_flight(world, timeout_s=2.):
    """Record the last outgoing outcome, without any further controller commands.

    A fixed short tail can end before a legal table landing. Outcome truth only
    decides recording duration here, after all controller work has ended.
    """
    hits=[e for e in world.events if e['object'] in ('racket_geom','racket_negative_geom')]
    hit=hits[-1] if hits else None
    deadline=world.time+timeout_s
    while hit:
        contact=next((e for e in world.events if e['time_s']>hit['time_s']
            and e['object'] not in ('racket_geom','racket_negative_geom')),None)
        if contact:
            world.advance(max(world.time,contact['time_s']+.25))
            return dict(reason='outgoing_contact',contact=contact)
        if world.time>=deadline-1e-9:
            return dict(reason='outgoing_timeout',contact=None)
        world.advance(min(deadline,world.time+1/60))
    world.advance(world.time+.25)
    return dict(reason='no_racket_contact',contact=None)


def return_landings(events,legs):
    """First outgoing environment contact, scored independently from target aims."""
    result=[]
    rackets={"racket_geom":1,"racket_negative_geom":-1}
    for i,event in enumerate(events):
        if event["object"] not in rackets:continue
        side=rackets[event["object"]]
        later=[]
        for other in events[i+1:]:
            if other["object"] in rackets:break
            later.append(other)
        first=later[0] if later else None
        landed=bool(first and first["object"]=="table" and side*first["position"][0]<0
            and abs(first["position"][0])<=WORLD_PROFILE.table_length_m/2
            and abs(first["position"][1])<=WORLD_PROFILE.table_width_m/2
            and first["position"][2]>=WORLD_PROFILE.table_surface_z_m+RADIUS-.005)
        leg=next((l for l in reversed(legs) if l["side"]==side and l["origin_s"]<=event["time_s"]),None)
        error=None
        if first and first["object"]=="table" and leg:
            error=float(np.linalg.norm(np.asarray(first["position"][:2])-
                [leg["target"]["x"],leg["target"]["y"]]))
        result.append(dict(side=side,hit_time_s=event["time_s"],landed_in=landed,
            first_environment_contact=first,target_error_xy_m=error,
            target_met=landed and error is not None and error<=leg["target"]["tolerance_m"]))
    return result


def render_playback(xml,samples,legs):
    """Native render-only replay; recorded poses never feed the controllers."""
    model=m.MjModel.from_xml_string(xml);data=m.MjData(model)
    camera=m.MjvCamera();camera.lookat[:]=[0,0,.15]
    camera.distance=4.8;camera.azimuth=120;camera.elevation=-26
    assets={}
    from .timing_render import add_target, add_path
    with m.Renderer(model,height=400,width=640) as renderer:
        for i,sample in enumerate(samples):
            data.qpos[:]=sample['qpos'];m.mj_forward(model,data)
            renderer.update_scene(data,camera=camera)
            add_path(renderer.scene,[s['position'] for s in samples[:i+1]], [1,.8,.15,1])
            begun=[leg for leg in legs if leg['origin_s']<=sample['time_s']]
            if begun:add_target(renderer.scene,[begun[-1]['target'][k] for k in ('x','y','z')],[1,.2,.7,1])
            assets[(2,i,False)]=png(renderer.render().copy())
    return assets
