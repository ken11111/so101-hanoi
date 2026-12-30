"""置く間の、押す向きの負荷の最大と、10 %・25 % を続けて越えた最長の時間を、手ごとに出す。前 = 061738 の 5・6 回目、後 = 12/18 23:11〜12/20 20:20
使い方: python3 集計.py → 手ごと.csv、出力.txt"""
import sys, glob, os
sys.path.insert(0,'../2026-12-21_記録だけの確かめ')
from lib_rec import *
def longest(t,mask):
    best=0;s=None;last=None
    for x,b in zip(t,mask):
        if b:
            if s is None: s=x
            last=x; best=max(best,last-s)
        else: s=None
    return best
recs=['20261212_061738']+[os.path.basename(p) for p in sorted(glob.glob(REC+'202612*')) if '20261218_231147'<=os.path.basename(p)[:15]<='20261220_194133' and os.path.exists(p+'/motor.csv')]
recs=[r for r in recs if r not in('20261219_191424','20261219_012602','20261219_005523','20261220_075112','20261220_175421','20261220_084510')]
out=[]
for rec in recs:
    m,e=load(rec); m=m.sort_values('unix'); e=e[e['mode'].astype(str).str.startswith('seven')].reset_index(drop=True) if 'mode' in e else e; R=runs(e)
    for i in range(len(e)):
        if rec=='20261212_061738' and R[i]<max(R)-1: continue
        rows,s0,ts=episode_rows(m,e,i)
        if len(rows)<20: continue
        w,z=place_window(rows,float(e['dst'].iloc[i]))
        if not w: continue
        q=rows.iloc[w[0]:w[1]]; t=q.unix.to_numpy(float); L=-q.load_shoulder_lift.to_numpy(float)
        out.append(dict(rec=rec,run=R[i],k=int(e['k'].iloc[i]),end=str(e['end_reason'].iloc[i])[:60],peak=L.max(),t10=longest(t,L>10),t25=longest(t,L>25),dur=t[-1]-t[0],hz=len(t)/max(t[-1]-t[0],.1),search=int((q.get('search_phase',pd.Series(['idle']*len(q),index=q.index)).fillna('idle')!='idle').any()),g=q.present_gripper.median()))
d=pd.DataFrame(out); d.to_csv('手ごと.csv',index=False)
d['前後']=np.where(d.rec=='20261212_061738','前','後'); d['hit']=d.t10>=0.15-0.021
print(d[d['前後']=='前'].to_string())
for a,g in d.groupby('前後'):
    h=g[g.hit]; n=g[~g.hit]
    print('\n==',a,'手',len(g),'周期Hz',round(g.hz.median(),1),'当たった手',len(h),'当たらない手',len(n))
    if len(h): print(' 当たった手: 最大の負荷 中央値/90%/最大',h.peak.median().round(1),h.peak.quantile(.9).round(1),h.peak.max(),' 10%越えの最長[s] 中央値/90%/最大',h.t10.median().round(2),h.t10.quantile(.9).round(2),h.t10.max().round(2),' 25%越え[s] 最大',h.t25.max().round(2),' 35%以上の手',int((h.peak>=35).sum()))
    print(' 当たらない手: 最大の負荷 中央値/95%/99%/最大',n.peak.median(),n.peak.quantile(.95).round(1),n.peak.quantile(.99).round(1),n.peak.max(),' t10最大',n.t10.max().round(2))
a=d[(d['前後']=='後')]
print('\n後の当たった手の終わり方'); print(a[a.hit].end.str.replace(r'[\d.\-]+','#',regex=True).value_counts().head(12))
print('\n後で 35 % 以上か 10%越え 0.6 s 以上の手'); print(a[(a.peak>=35)|(a.t10>=.6)].to_string())
