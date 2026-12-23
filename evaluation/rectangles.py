"""Bounding disc versus oriented rectangle on the fixed Argoverse 2 subset.

Uses the 12 files, slices and exclusions of scenarios.py plus the recorded heading.
The dataset has no object dimensions: SIZES are assumed, not measured.
"""
import argparse
import hashlib
import itertools
import json
from pathlib import Path
import subprocess
import tempfile
import numpy as np
import pandas as pd
from scenarios import RADII,ROOT,independent_pair,slice_tracks,source_manifest

SIZES={'vehicle':(4.5,1.9),'bus':(12.,2.6),'pedestrian':(.6,.6),'motorcyclist':(2.2,.8),
       'cyclist':(1.8,.7),'riderless_bicycle':(1.8,.7)}
DEFAULT=(1.,1.)


def attach_heading(df,tracks,begin,end):
    """Adds unwrapped headings; drops tracks whose heading flips by about half a turn."""
    kept,flipped=[],0
    rows=df[(df.timestep>=begin)&(df.timestep<=end)].sort_values('timestep')
    headings={str(k):g.heading.to_numpy(dtype=float) for k,g in rows.groupby('track_id')}
    for track in tracks:
        heading=headings[track['source_id']]
        turn=np.abs((np.diff(heading)+np.pi)%(2*np.pi)-np.pi)
        if not np.isfinite(heading).all() or np.any(turn>np.pi-1e-6):
            flipped+=1
            continue
        kept.append({**track,'heading':np.unwrap(heading),'size':SIZES.get(track['type'],DEFAULT)})
    return kept,flipped


def corners(points,heading,size):
    c,s=np.cos(heading),np.sin(heading)
    half=np.array(size)/2*np.array([[1,1],[-1,1],[-1,-1],[1,-1]])
    return points[:,None]+np.stack([c[:,None]*half[:,0]-s[:,None]*half[:,1],
                                    s[:,None]*half[:,0]+c[:,None]*half[:,1]],axis=2)


def sampled_overlap(a,b,substeps=100):
    """Separating-axis test at dense samples. Independent of the C++ checker; any hit
    is a witness that the continuous checker must also report."""
    knots=np.arange(len(a['points']))
    fine=np.linspace(0,knots[-1],knots[-1]*substeps+1)
    def pose(t):
        return (np.stack([np.interp(fine,knots,t['points'][:,k]) for k in (0,1)],axis=1),
                np.interp(fine,knots,t['heading']))
    (pa,ha),(pb,hb)=pose(a),pose(b)
    reach=(np.hypot(*a['size'])+np.hypot(*b['size']))/2
    near=np.hypot(*(pa-pb).T)<=reach
    if not near.any():
        return False
    ca,cb=corners(pa[near],ha[near],a['size']),corners(pb[near],hb[near],b['size'])
    separated=np.zeros(near.sum(),dtype=bool)
    for angle in (ha[near],ha[near]+np.pi/2,hb[near],hb[near]+np.pi/2):
        axis=np.stack([np.cos(angle),np.sin(angle)],axis=1)[:,:,None]
        u,v=(ca@axis)[:,:,0],(cb@axis)[:,:,0]
        separated|=(u.max(1)<v.min(1))|(v.max(1)<u.min(1))
    return bool((~separated).any())


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--binary',default='build/rect_experiment')
    parser.add_argument('--output',default='docs/evidence/argoverse/rectangles.json')
    args=parser.parse_args()
    rows=[]
    for source in source_manifest():
        df=pd.read_parquet(ROOT/'data'/f"{source['split']}-{Path(source['key']).name}")
        for phase,begin,end in [('observed',0,49),('future',50,109)]:
            tracks,excluded=slice_tracks(df,begin,end)
            tracks,flipped=attach_heading(df,tracks,begin,end)
            with tempfile.TemporaryDirectory() as work:
                csv=Path(work)/'tracks.csv'
                csv.write_text(''.join(
                    f"{t['id']},{t['size'][0]},{t['size'][1]},{i/10:.1f},{x:.17g},{y:.17g},{h:.17g}\n"
                    for t in tracks for i,((x,y),h) in enumerate(zip(t['points'],t['heading']))),encoding='utf8')
                child=subprocess.run([str(Path(args.binary).resolve()),'audit',str(csv),'0'],
                                     capture_output=True,text=True,timeout=60)
            if child.returncode!=0:
                raise RuntimeError(child.stderr)
            native=json.loads(child.stdout)
            found={tuple(p) for p in native.pop('contacts')}
            if any((b,a) not in found for a,b in found):
                raise RuntimeError('contact depends on argument order')
            witnessed=fixed_disc=fixed_disc_misses=0
            for a,b in itertools.combinations(tracks,2):
                hit=(a['id'],b['id']) in found
                if sampled_overlap(a,b):
                    witnessed+=1
                    if not hit:
                        raise RuntimeError('false negative against the dense separating-axis test')
                # The fixed radii used by scenarios.py, which do not enclose these rectangles.
                disc=independent_pair(a['points'],b['points'],RADII.get(a['type'],.5)+RADII.get(b['type'],.5))[0]
                fixed_disc+=disc
                fixed_disc_misses+=hit and not disc
            # The binary counts ordered pairs; every figure below is per unordered pair.
            missed=native.pop('missed_by_sampling')
            rows.append({'scenario':str(df.scenario_id.iloc[0]),'split':source['split'],'phase':phase,
                         'tracks':len(tracks),'excluded':excluded,'excluded_half_turn':flipped,
                         **{k:v//2 for k,v in native.items()},
                         'missed_by_sampling':{k:v//2 for k,v in missed.items()},
                         'witnessed_by_dense_sampling':witnessed,
                         'fixed_radius_disc_contacts':fixed_disc,'fixed_radius_disc_misses':fixed_disc_misses})
    keys=('tracks','excluded_half_turn','pairs','rectangle_contacts','unresolved','disc_contacts','disc_only',
          'rectangle_only','witnessed_by_dense_sampling','fixed_radius_disc_contacts','fixed_radius_disc_misses')
    total={split:{**{k:sum(r[k] for r in rows if r['split']==split) for k in keys},
                  'missed_by_sampling':{dt:sum(r['missed_by_sampling'][dt] for r in rows if r['split']==split)
                                        for dt in rows[0]['missed_by_sampling']}} for split in ('train','val')}
    inputs=[Path(__file__),ROOT/'evaluation'/'scenarios.py',ROOT/'src'/'rect_experiment.cpp',
            *sorted((ROOT/'include'/'motion_guard').glob('*.hpp'))]
    report={'command':'python evaluation/rectangles.py','license':'Derived from Argoverse 2, CC BY-NC-SA 4.0; see DATA_LICENSE.md',
            'assumed_sizes_m':{**SIZES,'default':DEFAULT},'margin_m':0,'total':total,'slices':rows,
            'source_sha256':{str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest() for p in inputs}}
    Path(args.output).write_text(json.dumps(report,indent=1)+'\n',encoding='utf8')
    print(json.dumps(total,indent=1))


if __name__=='__main__':
    main()
