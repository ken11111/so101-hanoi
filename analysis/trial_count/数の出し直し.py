"""詳細版・提出版の「試行の数」を、data/trials.csv(始めた回 307)から出し直す。
除くのは 3 つ: 1 = すぐに止めた・動かなかった、2 = 機器・アプリの不具合、3 = 1 手目のあとに記録が途切れた
使い方: python3 数の出し直し.py"""
import csv, collections
import os
SOON={('20261212_040215',str(i)) for i in (1,2,3,4)}|{('20261212_054910','1'),('20261213_094248','5')}|{('20261219_005523',str(i)) for i in (2,3,4)}
def why(r):
    w=r['終わりの理由']
    if (r['記録'],r['回']) in SOON:return 1
    if r['止まりの種類']=='機器・操作' and any(x in w[:30] for x in('USB','角度が読めない','推論が間に合わない','画面の応答')) and '足しが大きすぎる' not in w:return 2
    if r['止まりの種類']=='途切れ' and r['最後のk']=='1':return 3
A = list(csv.DictReader(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'data', 'trials.csv'), encoding='utf-8-sig'))); K = [r for r in A if not why(r)]
ok = lambda L: sum(r['全部入ったか'] == 'yes' for r in L)
noh = [r for r in K if r['棒'].startswith('あり') and r['人の支え'].startswith('なし')]
c = [r for r in K if r['細かい段'] == '3c']; a = [r for r in c if r['記録'].startswith('20261220')]; b = [r for r in c if r['記録'].startswith('20261221')]
print('始めた回', len(A), '除いた', len(A) - len(K), '試行', len(K), '成功', ok(K), '| 12/20 まで・棒あり', len(noh), ok(noh))
print('対策をそろえた後(3c) 12/20', len(a), ok(a), '| 12/21', len(b), ok(b))
for d in '123':
    L = [r for r in noh if r['段'] == d]; st = [r for r in L if r['全部入ったか'] != 'yes' and r['七手目end'] != 'yes']
    print('段', d, '棒あり', len(L), '成功', ok(L), '途中で止まった', len(st), dict(collections.Counter(r['止まりの種類'] for r in st)), '手', dict(sorted(collections.Counter(r['原因の手'] for r in st).items())))
