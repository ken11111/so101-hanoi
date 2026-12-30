#!/usr/bin/env python3
"""学習済みの ACT(コンテナの lerobot で学習)を ONNX に変える。正規化も含める。
  python tools/export_onnx.py <safetensors> <出力.onnx>
入力 state(1,6)[rad], env(1,10) → 出力 actions(1,32,6)[rad]"""
import sys, torch
from safetensors.torch import load_file
from lerobot.configs.types import FeatureType, PolicyFeature
from lerobot.policies.act.configuration_act import ACTConfig
from lerobot.policies.act.modeling_act import ACT
src, out = sys.argv[1:3]; w = load_file(src)
F = lambda t, n: PolicyFeature(type=t, shape=(n,))
cfg = ACTConfig(input_features={'observation.state': F(FeatureType.STATE, 6), 'observation.environment_state': F(FeatureType.ENV, 10)}, output_features={'action': F(FeatureType.ACTION, 6)},
                chunk_size=32, n_action_steps=1, n_decoder_layers=4, n_encoder_layers=6, device='cpu')
m = ACT(cfg); r = m.load_state_dict({k[6:]: v for k, v in w.items() if k.startswith('model.')}, strict=True); print('重みの読み込み', r); m.eval()
class Net(torch.nn.Module):
    def __init__(s):
        super().__init__(); s.m = m
        for n, k in (('s', 'normalize_inputs.buffer_observation_state'), ('e', 'normalize_inputs.buffer_observation_environment_state'), ('a', 'unnormalize_outputs.buffer_action')):
            for q in ('mean', 'std'): s.register_buffer(f'{n}_{q}', w[f'{k}.{q}'])
    def forward(s, state, env):
        x = s.m({'observation.state': (state - s.s_mean) / (s.s_std + 1e-8), 'observation.environment_state': (env - s.e_mean) / (s.e_std + 1e-8)})[0]
        return x * s.a_std + s.a_mean
n = Net().eval()
torch.onnx.export(n, (torch.zeros(1, 6), torch.zeros(1, 10)), out, input_names=['state', 'env'], output_names=['actions'], opset_version=17, dynamo=False)
print('書いた', out)
