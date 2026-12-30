import csv,re,json,collections
from math import comb
B='../../data/records/'
R=list(csv.DictReader(open('../../data/moves.csv',encoding='utf-8-sig')))
def fisher(a,b,c,d): # 片側: 後の成功 c/(c+d) が、これ以上に多く出る確率
    n1,n2,K=a+b,c+d,a+c
    return sum(comb(n2,x)*comb(n1,K-x) for x in range(c,min(n2,K)+1) if K-x<=n1)/comb(n1+n2,K)
def cls(r):
    s=r['search']not in('0','') or r['retry']not in('0','')
    if r['end']=='end': return '当' if s else '無'
    return '当' if (s or '置く間の当たり' in r['end']) else '外'
def top(rec):
    try: return bool(json.load(open(B+rec+'/meta.json'))['config']['place'].get('hover_top_by_k'))
    except FileNotFoundError: return False
rows=[r for r in R if r['record'][:15]>='20261219_124141']
for r in rows: r['c']=cls(r); r['a']=top(r['record'])
print('外した止まり',collections.Counter(re.sub(r'[\d.\-]+','#',r['end']) for r in rows if r['c']=='外'))
print('\n7 手目の全部')
for r in rows:
    if r['k']=='7': print(r['record'],r['run'],'後'if r['a']else'前',r['c'],r['end'][:46],'探',r['search'],'直',r['retry'],r['top_event'][:70])
def cnt(q): c=collections.Counter(r['c'] for r in q); return c['無'],c['当'],c['外']
for name,since in(('12/19 12:41〜','20261219_124141'),('12/20 だけ','20261220'),('直前の記録 150857〜','20261220_150857')):
    print('\n== 前の範囲:',name)
    for lab,ks in [(k,k) for k in '1234567']+[('1-6','123456')]:
        q=[r for r in rows if r['k'] in ks and r['record']>=since]
        b,a=cnt([r for r in q if not r['a']]),cnt([r for r in q if r['a']])
        print(lab,'前 無/当/外',b,'後',a,f"{b[0]/max(1,b[0]+b[1]):.0%} → {a[0]/max(1,a[0]+a[1]):.0%}",'p=%.4f'%fisher(b[0],b[1],a[0],a[1]))
