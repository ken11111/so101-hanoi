import csv
B='../../data/records/20261220_175533/'; T=1797757487.793  # 動画の帯の「ここで気づく」(映像の 65.6 秒)
eps=[e for e in csv.DictReader(open(B+'episodes.csv')) if float(e['start_unix'])<T<float(e['end_unix'])]; print(eps)
q=list(csv.DictReader(open(B+'motor.csv'))); last=-9; p=None
for r in q:
    t=float(r['unix'])-T
    if not -5<=t<=1: continue
    ph=(r['retry_phase'],r['search_phase'],r['state'])
    if ph!=p: print('段',round(t,2),ph); p=ph
    if t-last>=0.1:
        last=t; c=lambda k,j: float(r[k+'_'+j]); J=('shoulder_lift','elbow_flex','wrist_flex')
        print(f"{t:+.2f} 負荷 {c('load',J[0]):+5.1f} 目標", *[f"{c('target',j):.1f}" for j in J],'指令',*[f"{c('cmd',j):.1f}" for j in J],'実際',*[f"{c('present',j):.1f}" for j in J])
