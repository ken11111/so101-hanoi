#!/usr/bin/env python3
"""[so101_gz 用] hanoi/hanoi_train.py の写し(元は変えない)に、state_noise= を足したもの(2026-11-21)。
  state_noise=度: 学習のときだけ、腕の関節 5個の角度の入力に、この標準偏差の雑音を足す(ハンドの開き具合には足さない)。
  モデルが「腕の今の角度」だけから先を続けるのを防ぎ、コマの位置の入力を使わせるため。0 なら元と同じ。
  env_norm=1: 環境の値(observation.environment_state)も平均・標準偏差で正規化する(2026-11-21 追加)。
    LeRobot の ACT の既定では、環境の値は正規化されない(VISUAL/STATE/ACTION だけ)。そのため m 単位のコマの位置の数 mm の差が、秒単位の時間などに埋もれていた。
    標準偏差が 0 に近い項目(目標の距離など一定の値)は 1e-3 にそろえる。最初からの学習のときだけ効く(init= のときは元のモデルの設定を引き継ぐ)。
[hanoi 用] ACT の学習(速い版)。データセットを全部 GPU のメモリに載せて、そこから直接バッチを作る。
two_blocks/train_two.py と同じモデル・同じ損失で、違いは次の3つ:
  - DataLoader を使わない(1ステップが速い。画像が無く、数値だけのデータなので全部メモリに載る)
  - 学習率を、最初の値から少しずつ下げていく(cosine)
  - 学習済みのモデルから続きを学習できる(init=)
  使い方(コンテナ内、pixi の環境で):
    python hanoi_train.py 名前 [steps=200000] [batch=64] [lr=0.0001] [chunk=32] [enc=6] [dec=4] [seed=1] [init=続きを学習するモデル] [data=crane_plus_hanoi] [save_every=0]
  → ~/checkpoints/train/hanoi_<名前> に保存する
指令列(chunk)は 0.1 秒おきで、先頭は 0.1 秒前の指令(two_blocks と同じ)。エピソードの外にはみ出した分は、端の値でうめて損失から外す。
"""
import os, sys, time, math, random
import numpy as np, torch
from lerobot.common.datasets.lerobot_dataset import LeRobotDataset
from lerobot.common.datasets.utils import dataset_to_policy_features
from lerobot.common.policies.act.configuration_act import ACTConfig
from lerobot.common.policies.act.modeling_act import ACTPolicy
from lerobot.configs.types import FeatureType, NormalizationMode
import copy

name = sys.argv[1]
kv = dict(a.split('=') for a in sys.argv[2:])
STEPS, BATCH, LR = int(kv.get('steps', 200000)), int(kv.get('batch', 64)), float(kv.get('lr', 1e-4))
CHUNK, ENC, DEC, SEED = int(kv.get('chunk', 32)), int(kv.get('enc', 6)), int(kv.get('dec', 4)), int(kv.get('seed', 1))
SAVE_EVERY = int(kv.get('save_every', 0))
SN = math.radians(float(kv.get('state_noise', 0)))
ENV_NORM = kv.get('env_norm', '0') == '1'
ROOT = os.path.expanduser('~/dataset/lerobot_dataset/' + kv.get('data', 'crane_plus_hanoi'))
OUT = os.path.expanduser('~/checkpoints/train/hanoi_' + name)
STRIDE = 2            # 20 Hz のデータを 0.1 秒おきに使う
random.seed(SEED); np.random.seed(SEED); torch.manual_seed(SEED)
dev = torch.device('cuda')

ds = LeRobotDataset('crane_plus_hanoi', root=ROOT)
h = ds.hf_dataset
E = torch.tensor(np.array(h['episode_index'])).to(dev)
ST, EN, AC = (torch.tensor(np.array(h[k], dtype=np.float32)).to(dev) for k in ('observation.state', 'observation.environment_state', 'action'))
N = len(E)
first = torch.zeros(int(E.max()) + 1, dtype=torch.long, device=dev); last = torch.zeros_like(first)
idx = torch.arange(N, device=dev)
first.scatter_reduce_(0, E, idx, 'amin', include_self=False); last.scatter_reduce_(0, E, idx, 'amax', include_self=False)
OFF = (torch.arange(CHUNK, device=dev) - 1) * STRIDE
print(f'state_noise {math.degrees(SN):.1f} deg')
print(f'frames {N} episodes {len(first)} steps {STEPS} batch {BATCH} (約 {STEPS * BATCH / N:.0f} 周)')

if 'init' in kv:
    policy = ACTPolicy.from_pretrained(os.path.expanduser(kv['init'])); print('続きから:', kv['init'])
else:
    feats = dataset_to_policy_features(ds.meta.features)
    outf = {k: f for k, f in feats.items() if f.type is FeatureType.ACTION}
    inf = {k: f for k, f in feats.items() if k not in outf}
    stats = copy.deepcopy(ds.meta.stats); nmap = {'VISUAL': NormalizationMode.MEAN_STD, 'STATE': NormalizationMode.MEAN_STD, 'ACTION': NormalizationMode.MEAN_STD}
    if ENV_NORM:
        nmap['ENV'] = NormalizationMode.MEAN_STD; e = stats['observation.environment_state']; e['std'] = np.maximum(np.asarray(e['std'], dtype=np.float32), 1e-3)
        print('env_norm: mean', np.round(np.asarray(e['mean']), 4), 'std', np.round(e['std'], 4))
    policy = ACTPolicy(ACTConfig(input_features=inf, output_features=outf, chunk_size=CHUNK, n_action_steps=1, dim_model=512, n_heads=8,
                                 dim_feedforward=3200, n_encoder_layers=ENC, n_decoder_layers=DEC, normalization_mapping=nmap), dataset_stats=stats)
policy.train().to(dev)
opt = torch.optim.Adam(policy.parameters(), lr=LR)
sched = torch.optim.lr_scheduler.LambdaLR(opt, lambda s: 0.01 + 0.99 * 0.5 * (1 + math.cos(math.pi * min(s, STEPS) / STEPS)))
t0 = time.time(); acc = []
for step in range(STEPS):
    i = torch.randint(0, N, (BATCH,), device=dev)
    j = i[:, None] + OFF[None, :]
    lo, hi = first[E[i]][:, None], last[E[i]][:, None]
    st = ST[i]
    if SN > 0: st = st + torch.cat([torch.randn(BATCH, 5, device=dev) * SN, torch.zeros(BATCH, st.shape[1] - 5, device=dev)], 1)
    batch = {'observation.state': st, 'observation.environment_state': EN[i],
             'action': AC[j.clamp(lo, hi)], 'action_is_pad': (j < lo) | (j > hi)}
    loss, _ = policy.forward(batch)
    loss.backward(); opt.step(); opt.zero_grad(); sched.step()
    acc.append(loss.item())
    if (step + 1) % 1000 == 0:
        print(f'step: {step + 1} loss: {np.mean(acc):.4f} lr: {sched.get_last_lr()[0]:.2e} {time.time() - t0:.0f}s', flush=True); acc = []
    if SAVE_EVERY and (step + 1) % SAVE_EVERY == 0 and step + 1 < STEPS:
        policy.save_pretrained(os.path.join(OUT, f'step_{step + 1:06d}'))
policy.save_pretrained(OUT)
print('policy saved to', OUT)
