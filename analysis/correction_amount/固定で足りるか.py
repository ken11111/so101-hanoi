import json,os,statistics as st
from math import comb
B='../../data/records/'
recs='20261219_124141 20261219_143440 20261219_155320 20261219_170723 20261219_191424 20261219_220336 20261220_084558_2 20261220_121315 20261220_125940 20261220_143145 20261220_150857 20261220_160937 20261220_175533 20261220_181450'.split(); base=None
print('7 手目に効く設定の移り変わり(違う所だけ)')
for r in recs:
    c=json.load(open(B+r+'/meta.json'))['config']; p=c['place']; g=lambda d:(d or {})
    s=dict(z=p.get('z_lift_mm'),置く=g(p.get('shift_move_mm')).get('7'),つかむ=g(p.get('pick_shift_move_mm')).get('7'),高さ=g(p.get('pick_lift_piece_mm')).get('ring_s'),高さk=p.get('pick_lift_mm'),閉じ=g(p.get('pick_close_move')).get('7'),五置く=g(p.get('shift_move_mm')).get('5'),五つかむ=g(p.get('pick_shift_move_mm')).get('5'),待つ=p.get('hold_above_rod_s'),下ろす=p.get('descend_rate'),零点=c.get('calib',{}).get('pan_zero_deg'),行き先6=g(p.get('shift_move_mm')).get('6'),行き先4=g(p.get('shift_move_mm')).get('4'))
    print(r,{k:v for k,v in s.items() if base is None or base.get(k)!=v}); base=s
R=[x for x in json.load(open('移り変わり_7.json')) if x['t']>='12/19 12:41']
# 124141 の 13:22 は「放す前の確かめ: 棒の先に乗っている」= 当たり
for x in R:
    if x['t']=='12/19 13:22': x['out']='当'
def n(d): q=[x for x in R if d(x['t']) and x['out'] in '当無']; return sum(x['out']=='無' for x in q),len(q)
a=n(lambda t:t<'12/20'); b=n(lambda t:'12/20'<=t<'12/20 19'); print('当たらずに入った: 12/19',a,' 12/20(画像の補正の前)',b)
K=a[0]+b[0]; N=a[1]+b[1]; print('片側 Fisher p=%.5f'%(sum(comb(a[1],i)*comb(b[1],K-i) for i in range(a[0],min(a[1],K)+1))/comb(N,K)))
for nm,d in(('12/19',lambda t:t<'12/20'),('12/20',lambda t:t>='12/20')):
    v=[x['lat'] for x in R if d(x['t']) and x['lat'] is not None and x['lat']>15]; print(nm,'棒の上の横のずれ lat n',len(v),'平均 %.2f SD %.2f'%(st.mean(v),st.stdev(v)))
e=[13.25,16.04,14.05,15.68,12.96]; q=[(x-10.5)/.75 for x in e]; e2=[13.96,13.99,14.40,13.49]; q2=[(x-10.5)/.75 for x in e2]; al=q+q2+[(17.13-10.5)/.75]
for nm,v in(('前 5',q),('後 4',q2),('全部 10',al)): print('要る量',nm,'平均 %.1f SD %.1f 範囲 %.1f〜%.1f'%(st.mean(v),st.stdev(v),min(v),max(v)))
v=[x['lat'] for x in json.load(open('移り変わり_4.json')) if x['lat'] is not None and x['t']>='12/19 22']; print('赤 4 手目 lat n',len(v),'平均 %.1f SD %.2f 範囲 %.1f'%(st.mean(v),st.stdev(v),max(v)-min(v)))
