#!/usr/bin/env python3
"""Independently audit physical extrema of every committed constant-jerk cubic."""
from __future__ import annotations

import argparse
import json
import math
from pathlib import Path


def audit_command_limits(result, tolerance=1e-9):
    if not math.isfinite(tolerance) or tolerance < 0:
        raise ValueError("invalid physical comparison tolerance")
    limits=result["joint_limits"]
    dof=limits["dof"]
    period=result["control_period_s"]
    if not isinstance(dof,int) or isinstance(dof,bool) or dof<1 or not math.isfinite(period) or period<=0:
        raise ValueError("invalid dimensions/control period")
    current=result["initial_state"]
    largest={name:0.0 for name in ("q","v","a","jerk")}
    for cycle,step in enumerate(result["trace"]):
        for axis in range(dof):
            q,v,a=(current[k][axis] for k in ("q","v","a"))
            jerk=step["jerk"][axis]
            lo,hi=limits["q_min"][axis],limits["q_max"][axis]
            vmax,amax,jmax=(limits[k][axis] for k in ("v_max","a_max","jerk_max"))
            if not all(math.isfinite(x) for x in (q,v,a,jerk,lo,hi,vmax,amax,jmax)) or lo>hi or min(vmax,amax,jmax)<0:
                raise ValueError("nonfinite or invalid command/limit")
            q_times=[0.0,period]
            v_times=[0.0,period]
            if jerk:
                v_times.append(-a/jerk)
                discriminant=a*a-2*jerk*v
                if discriminant>=0:
                    root=math.sqrt(discriminant)
                    # Stable quadratic roots for v + a*t + jerk*t^2/2.
                    numerator=-a-math.copysign(root,a)
                    if numerator:
                        q_times.extend((numerator/jerk,2*v/numerator))
                    else:
                        q_times.append(0.0)
            elif a:
                q_times.append(-v/a)
            positions=[q+v*t+a*t*t/2+jerk*t*t*t/6 for t in q_times if 0<=t<=period]
            velocities=[v+a*t+jerk*t*t/2 for t in v_times if 0<=t<=period]
            accelerations=[a,a+jerk*period]
            values={"q":max(0.0,lo-min(positions),max(positions)-hi),
                    "v":max(0.0,max(map(abs,velocities))-vmax),
                    "a":max(0.0,max(map(abs,accelerations))-amax),
                    "jerk":max(0.0,abs(jerk)-jmax)}
            for name,value in values.items():
                if not math.isfinite(value) or value>tolerance:
                    raise ValueError(f"physical {name} violation cycle={cycle} axis={axis}: {value}")
                largest[name]=max(largest[name],value)
            end=(q+v*period+a*period**2/2+jerk*period**3/6,
                 v+a*period+jerk*period**2/2,a+jerk*period)
            if any(not math.isfinite(step[k][axis]) or abs(step[k][axis]-expected)>1e-8
                   for k,expected in zip(("q","v","a"),end)):
                raise ValueError(f"analytic endpoint mismatch cycle={cycle} axis={axis}")
        current=step
    if not result["trace"] or len(result["trace"])!=result["cycles"]:
        raise ValueError("missing or inconsistent committed trace")
    return {"passed":True,"cycles":result["cycles"],"dof":dof,
            "comparison_tolerance":tolerance,"max_physical_violation":largest,
            "scope":"all continuous cubic extrema; committed commands only; no collision certificate"}


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result",type=Path)
    args=parser.parse_args()
    print(json.dumps(audit_command_limits(json.loads(args.result.read_text())),indent=2,allow_nan=False))


if __name__=="__main__":main()
