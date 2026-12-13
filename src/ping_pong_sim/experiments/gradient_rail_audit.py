"""Sequential measured default-vs-continuous-gradient rail comparison."""
import argparse,json
from pathlib import Path
from .rail_loop_audit import summarize


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--seed',type=int,default=20261213)
    p.add_argument('--cases',type=int,nargs='+',default=[140,124])
    p.add_argument('--repeats',type=int,default=2)
    p.add_argument('--policies',nargs='+',choices=['finish','gradient'],default=['finish','gradient'])
    a=p.parse_args()
    if a.repeats<1:p.error('repeats must be positive')
    from ..demos.timing_demo import make_batch
    from ..virtual_time import TimingConfig
    policies=tuple(dict.fromkeys(a.policies));runs=[];a.output.parent.mkdir(parents=True,exist_ok=True)
    for repeat in range(a.repeats):
        for index,case in enumerate(a.cases):
            offset=(repeat+index)%len(policies)
            for policy in policies[offset:]+policies[:offset]:
                batch,_=make_batch(seed=a.seed,case=case,physical=True,config=TimingConfig(gradient_rails=policy=='gradient'))
                entry=dict(repeat=repeat,case=case,policy=policy,summary=summarize(batch),batch=batch)
                runs.append(entry)
                a.output.write_text(json.dumps(dict(seed=a.seed,runs=runs,
                    caveat='Small alternating-order shared-host comparison, not speedup/hit-rate statistics. World outcomes are scoring only.'),allow_nan=False)+'\n')
                s=entry['summary']
                print(json.dumps(dict(repeat=repeat,case=case,policy=policy,
                    first_flight=s['first_usable_flight_s'],first_solution=s['first_solution_available_s'],
                    committed=s['committed_id'],contacts=s['physical_contact_count'],
                    error_m=s['physical_target_error_m'],errors=s['errors'],metrics=s['metrics'])),flush=True)


if __name__=='__main__':main()
