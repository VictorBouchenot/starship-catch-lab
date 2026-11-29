"""Export the soft-lateral trajectory (24 fps) for the three.js display renderer. Display only; no physics here.
Run from repo root: python3 render3d/export_data.py > render3d/data.json ; then in render3d: npm i three puppeteer-core, node render.mjs 0 888, ffmpeg frames."""
import sys,json,numpy as np
sys.path.insert(0,'src')
from starship_catch.dynamics import matrix
h=np.loadtxt('examples/qualification/trajectory-alignment/soft-lateral-dt0.005.csv',delimiter=',')
tmax=max(float(np.max(np.abs(h[:,33]))),1.)
out=[]
for j in range(37*24):
    t=j/24;row=np.array([np.interp(t,h[:,0],h[:,k]) for k in range(h.shape[1])]);s=row[1:15];R=matrix(s[6:10])
    out.append(dict(t=round(t,3),pos=[round(float(x),3) for x in s[:3]],vel=[round(float(x),3) for x in s[3:6]],R=[round(float(x),5) for x in np.asarray(R).reshape(9)],thrust=float(row[19]),eng=[float(x) for x in row[27:30]],tilt=float(row[15]),vz=float(s[5]),flap=float(np.clip(row[33]/tmax,-1,1)),closed=float(row[25]),latched=bool(row[26]),cx=float(row[1])))
print(json.dumps(dict(frames=out,shape=json.load(open('web/src/ship-shape.json')))))
