# 見本(学習データ)の観測をそのままモデルに入れて、つかむときのハンドの位置の予測が、コマのずれに合わせて動くかを見る(シミュレーションは使わない)
#   python dbg_offline_pred.py モデル データ名 [rel]
import sys, os, math, numpy as np, torch, pandas as pd, glob
sys.path.insert(0, '/workspace/pick180/so101_gz')
import so101_kin as K
from lerobot.common.policies.act.modeling_act import ACTPolicy
PAN = (0.0388353, 0.0); M, D = sys.argv[1], sys.argv[2]
pol = ACTPolicy.from_pretrained(f'/home/ubuntu/checkpoints/train/hanoi_{M}').eval().cuda()
def hand_r(q):
    T = K.fk(np.asarray(q[:5], float)); p = T[:3, 3]; return math.hypot(p[0] - PAN[0], p[1] - PAN[1]) * 1000
def predict(st, en):
    b = pol.normalize_inputs({'observation.state': torch.tensor(st)[None].cuda(), 'observation.environment_state': torch.tensor(en)[None].cuda()})
    with torch.no_grad(): a = pol.model(b)[0]
    return pol.unnormalize_outputs({'action': a})['action'][0].cpu().numpy()
rows = []
for f in sorted(glob.glob(f'/home/ubuntu/dataset/lerobot_dataset/{D}/data/*/*.parquet')):
    d = pd.read_parquet(f)
    for ep, g in d.groupby('episode_index'):
        S = np.stack(g['observation.state'].values).astype(np.float32); E = np.stack(g['observation.environment_state'].values).astype(np.float32); A = np.stack(g['action'].values)
        if E[0, 7] > 0.016: continue
        c = next((i for i in range(len(A)) if math.degrees(A[i, 5]) < 60), None)
        if c is None or c < 40: continue
        dr0 = (E[0, 1] - float(os.environ.get('R_ROD', 0.25))) * 1000   # 2026-11-29: 棒の距離を環境変数で
        out = [dr0, hand_r(A[c])]
        for lead in (20, 40):                       # 1 秒前 / 2 秒前の観測から、つかむ時の指令を予測
            k0 = c - lead; j = lead // 2 + 1
            p = predict(S[k0], E[k0]); out.append(hand_r(p[j]))
            e2 = E[k0].copy(); e2[1] += 0.005
            if e2.shape[0] > 8: e2[8] += 0.005
            out.append(hand_r(predict(S[k0], e2)[j]) - out[-1])   # コマを外へ 5 mm ずらしたときの予測の変化
        rows.append(out)
a = np.array(rows); print(M, D, len(a), 'episodes (ring_s)')
fit = lambda x, y: np.polyfit(x, y, 1)
print('見本   : ハンドの位置 = %.2f × ずれ + 定数' % fit(a[:, 0], a[:, 1])[0])
for n, (ip, idf) in {'1秒前': (2, 3), '2秒前': (4, 5)}.items():
    print('%s から予測: ハンドの位置 = %.2f × ずれ + 定数、見本との差 平均 %.1f mm (最大 %.1f)、入力のコマだけ外へ 5 mm ずらすと予測は平均 %+.2f mm 動く'
          % (n, fit(a[:, 0], a[:, ip])[0], np.mean(np.abs(a[:, ip] - a[:, 1])), np.max(np.abs(a[:, ip] - a[:, 1])), np.mean(a[:, idf])))
