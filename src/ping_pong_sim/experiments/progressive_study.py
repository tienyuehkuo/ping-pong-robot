"""Paired pilot of fixed and progressively refined flight integration.
Run with PYTHONPATH=src python -m ping_pong_sim.experiments.progressive_study.
"""
from __future__ import annotations
import argparse
from dataclasses import replace, asdict
import hashlib
import json
from pathlib import Path
import platform
import time
import numpy as np
from PIL import Image, ImageDraw
from ..forward_flight import BallState, predict_states
from ..inverse_shot import ShotCandidate, search_shot, score_state, _target_met
from .convergence_study import make_case, CONFIG
from .convergence_backprop import font

VARIANTS = {'fixed_4ms': (), 'fixed_8ms': (), 'fixed_16ms': (),
            'staged_16ms': (.016,.008,.004,.002), 'staged_8ms': (.008,.004,.002)}
THRESHOLDS = {'staged_16ms': (16.,4.,1.5), 'staged_8ms': (4.,1.5)}
FIXED_DT = {'fixed_4ms': .004, 'fixed_8ms': .008, 'fixed_16ms': .016}

def common_start(launch, target):
    """Uses requested target only, never the generating witness velocity/spin."""
    duration = float(target.arrival_time.value)
    velocity = (target.position.value-launch.position)/duration - .5*np.array([0.,0.,-9.81])*duration
    velocity *= min(1., CONFIG.max_speed/max(np.linalg.norm(velocity),1e-30))
    spin = np.zeros(3)
    if target.spin_rate is not None:
        direction = target.spin_direction.value if target.spin_direction is not None else np.array([0.,1.,0.])
        spin = direction*target.spin_rate.value
    state = BallState(launch.position,velocity,spin)
    return ShotCandidate(state,state,duration,float('inf'),{},{},None,0.)

def run(output, count=200, seed=20261215):
    if count < 10:
        raise ValueError('count must be at least 10 to include all target cohorts')
    output=Path(output);output.mkdir(parents=True,exist_ok=True)
    path=output/'rows.jsonl'
    if path.exists(): raise FileExistsError('Use a fresh output directory; never overwrite raw rows')
    source=Path(__file__).parents[1]/'inverse_shot.py'
    protocol=dict(count=count,seed=seed,variants=VARIANTS,thresholds=THRESHOLDS,fixed_dt=FIXED_DT,config=asdict(CONFIG),
                  solver_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                  python=platform.python_version(), independent_dt=.00025,
                  shared_start='target-only ballistic velocity, requested spin; no witness',
                  ordering='rotate variants by target index; single process; BLAS one thread')
    (output/'protocol.json').write_text(json.dumps(protocol,indent=2))
    # Warm interpreter/backprop path outside measurement.
    launch,target,_=make_case(seed,0)
    search_shot(launch.position,target,config=replace(CONFIG,gradient_mode='backprop',wall_time_s=.05),warm_start=common_start(launch,target))
    with path.open('w') as stream:
        for index in range(count):
            launch,target,metadata=make_case(seed,index)
            warm=common_start(launch,target)
            names=list(VARIANTS); names=names[index%len(names):]+names[:index%len(names)]
            initials=[]
            for name in names:
                cfg=replace(CONFIG,gradient_mode='backprop',dt=FIXED_DT.get(name,.004),
                            timestep_schedule=VARIANTS[name],
                            refinement_tolerance_multipliers=THRESHOLDS.get(name,()))
                trace=[];start=time.perf_counter()
                result=search_shot(launch.position,target,config=cfg,warm_start=warm,trace=trace)
                elapsed=1000*(time.perf_counter()-start)
                errors={};hit=False
                if result.candidate is not None:
                    c=result.candidate
                    arrival=predict_states(c.launch,[c.duration],dt=.00025)[0]
                    _,errors,_=score_state(arrival,c.duration,target)
                    hit=_target_met(target,errors)
                initial=next(t['x'] for t in trace if t['event']=='evaluation');initials.append(initial)
                row=dict(index=index,kind=metadata['kind'],subtype=metadata['subtype'],variant=name,
                         elapsed_ms=elapsed,independent_met=hit,configured_met=result.status=='target_met',
                         errors=errors,evaluations=result.evaluations,gradients=result.gradient_evaluations,
                         termination=result.termination,reports=result.optimizer_reports,trace=trace)
                stream.write(json.dumps(row)+'\n');stream.flush()
            assert all(x==initials[0] for x in initials), 'Paired initial decisions must match exactly'
            if (index+1)%10==0: print(f'Completed {index+1}/{count} targets',flush=True)
    return analyze(output)

def analyze(output):
    output=Path(output);rows=[json.loads(l) for l in (output/'rows.jsonl').read_text().splitlines()]
    summary={}
    for name in VARIANTS:
        group=[r for r in rows if r['variant']==name and r['kind']!='conflicting']
        lat=[r['elapsed_ms'] for r in group]
        base={r['index']:r for r in rows if r['variant']=='fixed_4ms' and r['kind']!='conflicting'}
        speedup=[base[r['index']]['elapsed_ms']/r['elapsed_ms'] for r in group]
        summary[name]=dict(n=len(group),hits=sum(r['independent_met'] for r in group),
            configured_only=sum(r['configured_met'] and not r['independent_met'] for r in group),
            median_ms=float(np.median(lat)),p95_ms=float(np.percentile(lat,95)),
            median_evaluations=float(np.median([r['evaluations'] for r in group])),
            hit_by_frame=sum(r['independent_met'] and r['elapsed_ms']<=1000/30 for r in group),
            paired_median_speedup=float(np.median(speedup)),
            before_only=sum(base[r['index']]['independent_met'] and not r['independent_met'] for r in group),
            after_only=sum(r['independent_met'] and not base[r['index']]['independent_met'] for r in group),
            conflicting_hits=sum(r['independent_met'] for r in rows if r['variant']==name and r['kind']=='conflicting'))
    (output/'summary.json').write_text(json.dumps(summary,indent=2))
    image=Image.new('RGB',(1500,350+200*len(VARIANTS)),'#101925');d=ImageDraw.Draw(image)
    d.text((40,25),'Coarse-to-fine flight search: paired pilot',font=font(32),fill='white')
    d.text((40,75),'Same target-only starts | SLSQP backprop | independent 0.25 ms replay | no MuJoCo',font=font(18),fill='#b7c6d9')
    colors=['#79cfff','#bfaaff','#ed9ac2','#f0ae55','#8fdf9c']
    for k,(name,s) in enumerate(summary.items()):
        y=140+k*200;color=colors[k]
        d.text((40,y),name,font=font(27),fill=color)
        d.text((40,y+45),f"Success {s['hits']}/{s['n']} | median {s['median_ms']:.1f} ms | p95 {s['p95_ms']:.1f} ms",font=font(23),fill='white')
        d.text((40,y+85),f"Within 33.3 ms and successful: {s['hit_by_frame']}/{s['n']} | paired speedup {s['paired_median_speedup']:.2f}x",font=font(23),fill='white')
        width=int(1300*s['hits']/max(s['n'],1));d.rectangle((40,y+130,40+width,y+150),fill=color)
    d.text((40,150+200*len(VARIANTS)),'Exploratory pilot, not a production real-time guarantee. Includes failed solves in timing.',font=font(20),fill='#b7c6d9')
    d.text((40,190+200*len(VARIANTS)),'Conflicting targets reported separately; one timing measurement per target/variant.',font=font(20),fill='#b7c6d9')
    image.save(output/'overview.png')
    print(json.dumps(summary,indent=2),flush=True)
    return summary

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);p.add_argument('--count',type=int,default=200);p.add_argument('--seed',type=int,default=20261215)
    a=p.parse_args();run(a.output,a.count,a.seed)
