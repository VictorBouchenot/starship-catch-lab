"""Export precomputed sensitivity replays for the private web viewer.

This does not identify real flight parameters. It keeps successes and failures.
"""
from pathlib import Path
import json
import numpy as np
from .dynamics import Config
from .contact import simulate_contact

KEEP=[0,1,2,3,6,7,8,9,10,14,15,16,19,21,22,25,26]

def main():
    root=Path(__file__).resolve().parents[2]
    h=np.loadtxt(root/'examples/contact-nominal.csv',delimiter=',')
    result=json.loads((root/'examples/contact-result.json').read_text())
    cases=[{'id':'nominal','label':'20 % supposés','note':'Scénario de référence. Réception calculée avec les hypothèses choisies, pas preuve de faisabilité réelle.','rows':np.round(h[::10,KEEP],5).tolist(),'result':result}]
    definitions=[
        ('throttle35','35 % supposés','Même masse, contrôleur et géométrie. Seule la poussée minimale change.',Config(attitude_kd=6.,min_throttle=.35)),
        ('throttle40','40 % supposés',"Même masse, contrôleur et géométrie. Cette valeur n'est pas non plus une mesure des Raptor de S42.",Config(attitude_kd=6.,min_throttle=.4)),
        ('wind','Vent 5 m/s','Même référence à 20 %, avec vent latéral de 5 m/s.',Config(attitude_kd=6.,wind_y=5.))]
    for ident,label,note,c in definitions:
        h,r=simulate_contact(c,dt=.02,end=37.)
        cases.append({'id':ident,'label':label,'note':note,'rows':np.round(h[::5,KEEP],5).tolist(),'result':r})
    path=root/'web/src/cases.json'
    path.write_text(json.dumps(cases,separators=(',',':')))
    print([(c['id'],len(c['rows']),c['result']['supported']) for c in cases])

if __name__=='__main__':main()
