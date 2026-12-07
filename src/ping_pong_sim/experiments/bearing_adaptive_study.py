"""Paired numerical-backend pilot; frozen conditions, unchanged statistical model."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
from time import perf_counter
import numpy as np
from ..bearing_aero import estimate
from .bearing_study import make_case
from .bearing_study_report import quantiles,wilson,bootstrap_ci

CONDITIONS=[(.1,13,.001),(.3,37,.001),(.5,16,.001),(.5,61,.001),(.5,16,0.)]


def success(row):
    return row["status"]!="failed" and row.get("future_error_m") is not None and row["future_error_m"]<=.1


def run(output,cases=30):
    output=Path(output);output.mkdir(parents=True,exist_ok=False)
    paths=[Path(__file__)]+[Path(__file__).parents[1]/name for name in ["bearing_aero.py","adaptive_flight.py","flight_sensitivities.py","forward_flight.py"]]
    meta=dict(seed=20261212,cases=cases,conditions=CONDITIONS,variants=["rk4","adaptive"],
              prior_sigma_rad_s=100,max_nfev_per_stage=100,
              protocol="Numerical-backend pilot only. Paired identical observations, spin prior and initialization. Alternating method order. Forecast errors evaluated with common original RK4 prediction. No truth seeds. Adaptive sensitivity is continuous-ODE, not exact discrete-RK4 derivative. Failure-inclusive success rates; not a device/real-time certificate.",
              source_sha256={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in paths})
    (output/"meta.json").write_text(json.dumps(meta,indent=2));rows=[]
    with (output/"metrics.jsonl").open("w") as stream:
        for case in range(cases):
            for window,count,noise in CONDITIONS:
                _,obs,target,_,fingerprint=make_case(meta["seed"],case,window,count,noise)
                methods=meta["variants"][::1 if case%2==0 else -1]
                for method in methods:
                    row=dict(case=case,window_s=window,count=count,noise_rad=noise,method=method,input_sha256=fingerprint)
                    started=perf_counter()
                    try:
                        fit=estimate(obs,jacobian="sensitivity",integration=method,spin_sigma_rad_s=100,
                                     angular_sigma_rad=max(noise,1e-6),max_nfev=100)
                        elapsed=(perf_counter()-started)*1000
                        row.update(status=fit.status,evaluations=fit.evaluations,angular_rms_rad=fit.angular_rms_rad,
                                   future_error_m=float(np.linalg.norm(fit.predict([window+.2])[0]-target)))
                    except (ValueError,RuntimeError,np.linalg.LinAlgError) as exc:
                        elapsed=(perf_counter()-started)*1000
                        row.update(status="failed",failure=str(exc),future_error_m=None)
                    row["fit_ms"]=elapsed;rows.append(row);stream.write(json.dumps(row)+chr(10));stream.flush()
            print(json.dumps(dict(completed=len(rows),expected=cases*len(CONDITIONS)*2)),flush=True)
    summary=[]
    for w,n,noise in CONDITIONS:
        base={r["case"]:r for r in rows if (r["window_s"],r["count"],r["noise_rad"],r["method"])==(w,n,noise,"rk4")}
        for method in meta["variants"]:
            group=[r for r in rows if (r["window_s"],r["count"],r["noise_rad"],r["method"])==(w,n,noise,method)]
            k=sum(map(success,group))
            summary.append(dict(window_s=w,count=n,noise_rad=noise,method=method,n=len(group),within_10cm=k,
                                wilson95=wilson(k,len(group)),statuses=dict(Counter(r["status"] for r in group)),
                                fit_ms=quantiles([r["fit_ms"] for r in group]),future_error_m_returned=quantiles([r["future_error_m"] for r in group]),
                                paired_success_difference95=bootstrap_ci([int(success(r))-int(success(base[r["case"]])) for r in group],"mean"),
                                paired_speedup95=bootstrap_ci([base[r["case"]]["fit_ms"]/r["fit_ms"] for r in group],"median")))
    (output/"summary.json").write_text(json.dumps(summary,indent=2));print(json.dumps(summary),flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__);p.add_argument("--output",required=True);p.add_argument("--cases",type=int,default=30);args=p.parse_args()
    if args.cases<1:p.error("positive cases required")
    run(args.output,args.cases)
