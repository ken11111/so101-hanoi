import csv,datetime as D,collections,re
B='../../data/records/'
print('7 手目: 時刻 / 口のずれ(寄せる前の始め 5 個の中央値) / 試し A の段 / 横・奥行きの別の補正')
for r in '20261220_150857 20261220_160937 20261220_175533 20261220_181450 20261220_192046 20261220_194133'.split():
    m=list(csv.DictReader(open(B+r+'/motor.csv')))
    for e in csv.DictReader(open(B+r+'/episodes.csv')):
        if e['k']!='7': continue
        a,b=float(e['start_unix']),float(e['end_unix']); q=[x for x in m if a<=float(x['unix'])<=b]
        g=lambda c:[float(x[c]) for x in q if x.get(c)]
        v=sorted(g('cam_top_mm')[:5])
        nz=lambda c:max(map(abs,g(c)),default=0)
        print(r,D.datetime.fromtimestamp(a,D.timezone(D.timedelta(hours=9))).strftime('%m/%d %H:%M'),'e',v[len(v)//2] if v else '-','probe',nz('probe_dr_mm'),'hover_dt',nz('hover_dt_mm'),'hover_dr',nz('hover_dr_mm'),'下ろし直し',int(any(x['retry_phase'] not in('','idle') for x in m if a<=float(x['unix'])<=b+60)))
print('\n対策 1 の前(12/16 19:22〜12/18 04:58、探しなし・当たりで止まる): 止まった理由')
c=collections.Counter();n=0;R=0
for r in '20261216_192231 20261217_042517 20261217_210549 20261217_211555 20261217_213207 20261218_044816 20261218_045818'.split():
    for e in csv.DictReader(open(B+r+'/episodes.csv')):
        n+=1; R+=e['k']=='1'; c['end' if e['end_reason']=='end' else re.sub(r'[\d.\-]+','#',e['end_reason'])[:60]]+=1
print('手',n,'回',R,c)
