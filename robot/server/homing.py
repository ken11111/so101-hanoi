"""原点合わせ。手順は LeRobot と同じ(まん中に置く → 端から端まで動かす)。腕は脱力したまま、人が手で動かす"""
import json, os, time
from safety import JOINTS, LIM_URDF
from arm_sts import HOMING, PMIN, PMAX, IDS, to_sm
EXPECT = [b - a for a, b in LIM_URDF]; ROLL = 4; FREE = [0, 1, 2, 3, 5]     # 手首の回転は 1 周できるので、範囲は測らない
class Homing:
    """phase: idle → middle(まん中に置く) → range(端から端まで動かす) → idle"""
    def __init__(s): s.phase, s.msg = 'idle', ''; s.lo = s.hi = s.last = None; s.wrap = [False] * 6; s.back = None
    def status(s):
        f = lambda v, i: None if v is None else v[i]
        return dict(phase=s.phase, message=s.msg, joints=[dict(min=f(s.lo, i), now=f(s.last, i), max=f(s.hi, i), deg=None if s.lo is None else round((s.hi[i] - s.lo[i]) * 360 / 4095, 1), expect=EXPECT[i], wrap=s.wrap[i], skip=i == ROLL) for i in range(6)])
    def start(s, arm):
        if any(arm.on): raise ValueError('先に脱力する')
        s.__init__(); s.phase = 'middle'
    def feed(s, raw):
        if s.phase != 'range' or raw is None: return
        s.wrap = [w or abs(a - b) > 2000 for w, a, b in zip(s.wrap, raw, s.last)]; s.last = list(raw)
        s.lo = [min(a, b) for a, b in zip(s.lo, raw)]; s.hi = [max(a, b) for a, b in zip(s.hi, raw)]
    def _write(s, arm, regs):
        for i, r in zip(IDS, regs): arm.put(i, HOMING, 2, to_sm(r['homing_offset'], 11)); arm.put(i, PMIN, 2, r['range_min']); arm.put(i, PMAX, 2, r['range_max']); arm.bus.write(i, 55, 1, 1)
    def middle(s, arm):
        if s.phase != 'middle': raise ValueError('順番が違う')
        if any(x[0] for x in arm.bus.sync_read(40, 1)): raise ValueError('先に脱力する')
        s.back = arm.regs(); d = os.path.dirname(arm.file); os.makedirs(d, exist_ok=True)
        with open(os.path.join(d, time.strftime('servo_backup_%Y%m%d_%H%M%S.json')), 'w', encoding='utf-8') as f: json.dump(dict(zip(JOINTS, s.back)), f, indent=1)
        arm.cal, arm.cal_state, arm.cal_msg = None, 'none', '原点合わせの途中'
        try:
            s._write(arm, [dict(homing_offset=0, range_min=0, range_max=4095)] * 6); arm.read(0)
            s.off = [min(max(x - 2047, -2047), 2047) for x in arm.raw]; s._write(arm, [dict(homing_offset=o, range_min=0, range_max=4095) for o in s.off]); arm.read(0)
            if max(abs(x - 2047) for x in arm.raw) > 60: raise IOError('原点が合わない(手で動いたか、値が効いていない)')
        except Exception: s.cancel(arm); raise
        s.lo, s.hi, s.last = list(arm.raw), list(arm.raw), list(arm.raw); s.phase = 'range'
    def finish(s, arm):
        if s.phase != 'range': raise ValueError('順番が違う')
        bad = [JOINTS[i] for i in FREE if s.wrap[i]]
        if bad: raise ValueError('1 周の境目をまたいだ。まん中の置き方からやり直す: ' + '、'.join(bad))
        bad = [JOINTS[i] for i in FREE if (s.hi[i] - s.lo[i]) * 360 / 4095 < EXPECT[i] * .7]
        if bad: raise ValueError('動かした範囲が足りない: ' + '、'.join(bad))
        regs = [dict(homing_offset=o, range_min=0 if i == ROLL else s.lo[i], range_max=4095 if i == ROLL else s.hi[i]) for i, o in enumerate(s.off)]; s._write(arm, regs)
        sign, offset = [1] * 5, [0.0] * 5
        try:
            with open(arm.file, encoding='utf-8') as f: sign = json.load(f)['sign']       # 回る向きは腕の組み方で決まるので引き継ぐ。0° のずれは、合わせ直したので 0 に戻す
        except Exception: pass
        save(arm, {j: dict(id=i, drive_mode=0, **r) for i, j, r in zip(IDS, JOINTS, regs)}, sign, offset); s.phase, s.msg = 'idle', '原点合わせが終わった' if arm.cal_state == 'ok' else arm.cal_msg
    def cancel(s, arm):
        if s.back is not None: b, s.back = s.back, None; s.phase, s.msg = 'idle', '元の値に戻せなかった。もう一度原点合わせをする'; s._write(arm, b)
        s.phase, s.msg = 'idle', 'やめた(元の値に戻した)'; arm.load()
def save(arm, motors, sign, offset):
    """上書きせず、前のファイルは日時を付けて残す"""
    os.makedirs(os.path.dirname(arm.file), exist_ok=True); t = arm.file + '.tmp'
    with open(t, 'w', encoding='utf-8') as f: json.dump(dict(made=time.strftime('%Y-%m-%d %H:%M:%S'), motors=motors, sign=sign, offset=offset), f, indent=1)
    if os.path.exists(arm.file):
        o = arm.file[:-5] + time.strftime('_old_%Y%m%d_%H%M%S'); n = 0
        while os.path.exists(f'{o}_{n}.json'): n += 1
        os.replace(arm.file, f'{o}_{n}.json')
    os.replace(t, arm.file); arm.load()
def set_zero(arm, sign, offset):
    if arm.cal_state != 'ok': raise ValueError('先に原点合わせをする')
    if len(sign) != 5 or any(x not in (1, -1) for x in sign) or len(offset) != 5 or any(type(x) not in (int, float) or not abs(x) <= 30 for x in offset): raise ValueError('向きは 1 か −1、0° のずれは ±30° まで')
    with open(arm.file, encoding='utf-8') as f: m = json.load(f)['motors']
    save(arm, m, [int(x) for x in sign], [float(x) for x in offset])
