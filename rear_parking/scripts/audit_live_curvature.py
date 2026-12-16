"""Read-only diagnostic of real trial logs; never sends vehicle commands.

Reports effective yaw response against a nominal rear-axle bicycle. This does
not identify the cause or certify the vehicle pose reference/steering geometry.
"""
import argparse
import json
import math
from pathlib import Path
import numpy as np


def audit(path):
    events=[json.loads(line) for line in Path(path).open()]
    states=[];telemetry=[]
    for event in events:
        if event['kind']!='input':continue
        data=event['data']
        if event['topic']=='state':
            q=data['pose']['orientation'];stamp=data['header']['stamp']
            yaw=math.atan2(2*(q['w']*q['z']+q['x']*q['y']),1-2*(q['y']**2+q['z']**2))
            states.append([stamp['sec']+stamp['nanosec']/1e9,yaw,data['twist']['linear']['x']])
        elif event['topic']=='telemetry':
            data=json.loads(data['data']);telemetry.append([data['stamp_sec'],math.radians(data['front_steer_angle_deg_raw']),data['gear']])
    s=np.array(sorted(states));t=np.array(sorted(telemetry));ratios=[]
    for i in range(len(s)):
        j=int(np.searchsorted(s[:,0],s[i,0]+.6))
        if j>=len(s):continue
        segment=s[i:j+1];elapsed=segment[-1,0]-segment[0,0]
        if not .6<=elapsed<=.8 or np.max(np.diff(segment[:,0]))>.15:continue
        indices=np.abs(t[:,0,None]-segment[:,0]).argmin(axis=0);tel=t[indices]
        if np.max(np.abs(tel[:,0]-segment[:,0]))>.1:continue
        if np.any(segment[:,2]<=.1) or np.any(tel[:,2]!=4) or np.any(tel[:,1]>=-.2):continue
        if np.ptp(tel[:,1])>.03:continue
        expected=float(np.sum((segment[1:,2]+segment[:-1,2])*.5*np.diff(segment[:,0])))*math.tan(float(np.median(tel[:,1])))/2.7
        delta=math.atan2(math.sin(segment[-1,1]-segment[0,1]),math.cos(segment[-1,1]-segment[0,1]))
        if abs(expected)>.01:ratios.append(delta/expected)
    return dict(source=str(path),overlapping_windows=len(ratios),yaw_response_ratio_p10_p50_p90=np.percentile(ratios,[10,50,90]).tolist() if ratios else None,
                window_s=.6,scope='Forward/right turn only; overlapping windows are not independent trials; nominal wheelbase 2.7m. No parameter is automatically applied.')

if __name__=='__main__':
    parser=argparse.ArgumentParser();parser.add_argument('events',nargs='+');parser.add_argument('--output',required=True);args=parser.parse_args()
    result=[audit(p) for p in args.events]
    Path(args.output).write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
