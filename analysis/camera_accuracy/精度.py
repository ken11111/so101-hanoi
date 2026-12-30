import csv,os,re,statistics as st,math
B='../../data/records/'; f=lambda v: float(v) if v not in('',None) else None
sd=[];post=[]
print('1・3: 記録 始め | 測る窓 枚数 中央値 SD | 動かした量 | 直した後 枚数 中央値 SD')
for r in('20261220_175533','20261220_181450','20261220_194133'):
    M=list(csv.DictReader(open(B+r+'/motor.csv')))
    for e in csv.DictReader(open(B+r+'/episodes.csv')):
        if e['k']!='7': continue
        q=[x for x in M if float(e['start_unix'])<=float(x['unix'])<=float(e['end_unix']) and x.get('cam_top_mm')]
        if not q: continue
        # 同じ画像の値が続くので、値が変わった行だけ取る
        s=[];pv=None
        for x in q:
            v=(x['cam_top_mm'],); 
            if v!=pv: s.append((float(x['unix']),float(x['cam_top_mm']),f(x.get('hover_dr_mm')) or 0,f(x.get('probe_dr_mm')) or 0)); pv=v
        t0=s[0][0]; w=[v for t,v,h,p in s if t<t0+.95 and not h and not p]; sd.append(st.stdev(w)); line=f"{r[9:]} {e['start_unix'][:10]} | {len(w)} {st.median(w):.2f} {st.stdev(w):.2f}"
        mv=[x for x in s if x[2]]
        if mv:
            t1=mv[0][0]; a=[v for t,v,h,p in s if h and t1+.9<t<t1+1.8]
            if len(a)>1: post.append((mv[0][2],st.median(w),st.median(a),st.stdev(a))); line+=f" | {mv[0][2]:.2f} | {len(a)} {st.median(a):.2f} {st.stdev(a):.2f}"
        print(line)
print('止まっている間の SD: 中央値 %.2f 最大 %.2f(n=%d)'%(st.median(sd),max(sd),len(sd)))
print('直した後 − 目標 10.5:',[round(a-10.5,2) for _,_,a,_ in post],' 手の mm に直すと',[round((a-10.5)/.75,2) for _,_,a,_ in post])
P=[]
for r in('20261220_175533','20261220_181450'):
    for e in csv.DictReader(open(B+r+'/events.csv')):
        if e['kind']=='試し A':
            v=[(float(a),float(b)) for a,b in re.findall(r'dr ([+-][\d.]+) mm: [^/]*?口 ([+-][\d.]+)',e['detail'])]
            if len(v)>=4: P.append(v)
print('\n2: 動かした量(mm)と、読みから逆算した動き (e0−e)/0.75'); er=[]
for v in P:
    e0=v[0][1]; o=[(d,(e0-x)/.75) for d,x in v[1:] if d]; er+=[(-d,m+d) for d,m in o]; print(' '.join('%.0f→%.1f'%(-d,m) for d,m in o))
for D in(2,4,6):
    z=[x for d,x in er if d==D]
    if z: print(D,'mm: 誤差の平均 %+.2f SD %.2f'%(st.mean(z),st.stdev(z)))
print('全部の二乗平均 %.2f mm、最大 %.2f mm(n=%d)'%(math.sqrt(st.mean(x*x for _,x in er)),max(abs(x) for _,x in er),len(er)))
