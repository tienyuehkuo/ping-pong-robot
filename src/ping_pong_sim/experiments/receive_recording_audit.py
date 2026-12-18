"""Replay recorded camera bearings; native truth is evaluation-only.

Run: python -m ping_pong_sim.experiments.receive_recording_audit recording.json
No RGB re-rendering or production-throughput claim is made by this audit.
"""
import argparse
import json
from types import SimpleNamespace
from pathlib import Path
import numpy as np
from ..multiview_bearing import Observer
from ..controller_callbacks import controller_callbacks
from ..virtual_time import TimingConfig, run_pipeline
from ..demos.timing_demo import plan_points
from ..timing_return import execute_return, ReturnTarget


def cameras():
    # Same static supplied camera calibration as rgb_table_scene; no ball truth.
    result=[]
    for i,y in enumerate((-.6,.6)):
        p=np.array([2.25,y,.85]);forward=np.array([0.,0.,.25])-p
        forward/=np.linalg.norm(forward);right=np.cross(forward,[0.,0.,1.]);right/=np.linalg.norm(right)
        up=np.cross(right,forward)
        rotation=np.column_stack((right,-up,forward))
        result.append(SimpleNamespace(observer=Observer(p,rotation,clock_offset_s=.023*i)))
    return result


def replay(recording, *, modeled_costs=False):
    cfg=TimingConfig(**recording["timing"])
    callbacks=controller_callbacks(cameras(),cfg,True,ReturnTarget(**recording["target"]))
    detections={d["id"]:d for d in recording["detections"]}
    def detect(capture):
        value=detections[capture["id"]]
        return value,value["measured_wall_s"]
    captures=[dict(c,payload=None) for c in recording["captures"]]
    def timed(name,cost):
        def callback(value):
            completed=callbacks[name](value)
            if completed is None:
                return None
            result,measured=completed
            return result,cost if modeled_costs else measured
        return callback
    pipeline=run_pipeline(captures,cfg,detect,timed("solve",.01),recording["settings"]["seed"],plan=timed("plan",.04))
    for u in pipeline["updates"]:
        p=u["result"].get("return_plan")
        u["aware_point"],u["ignored_point"]=plan_points(u,p["deadline_s"]) if p else (None,None)
    r=execute_return(recording["settings"]["seed"],recording["settings"]["case"],pipeline["updates"],cfg,estimates=pipeline["estimates"],follow=.3)
    return pipeline,r


def summary(pipeline,r):
    chosen=next((u for u in pipeline["updates"] if u["id"]==r["committed_update"]),None)
    outcome={k:r[k] for k in ("committed_update","commit_cutoff_s","hit_time_s","contact_count","contact_time","legal_receive","outgoing","activation_overlap_m","max_racket_penetration_m")}
    if chosen is not None:
        p=chosen["result"]["return_plan"];t=p["target_time_s"]
        actual=np.array([np.interp(t,r["times"],np.array(r["positions"])[:,i]) for i in range(3)])
        outcome.update(receive=chosen["result"]["receive"],target_error_m=float(np.linalg.norm(actual-p["target_position"])),
            requested_velocity=p["requested_outgoing_velocity"],predicted_error_m=p["predicted_target_error_m"],
            physical_target_met=bool(r["outgoing"] is not None and np.linalg.norm(actual-p["target_position"])<=p["target"]["tolerance_m"]))
    return outcome


def main():
    parser=argparse.ArgumentParser(__doc__);parser.add_argument("recording");parser.add_argument("--output")
    args=parser.parse_args();recording=json.loads(Path(args.recording).read_text())
    pipeline,r=replay(recording);out=summary(pipeline,r)
    print(json.dumps(out,indent=2))
    if args.output:Path(args.output).write_text(json.dumps(out,indent=2)+"\n")


if __name__=="__main__":main()
