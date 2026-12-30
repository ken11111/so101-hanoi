"""実機の腕(STS3215 × 6、USB のシリアル)。依存は pyserial だけ。番地と角度の式は LeRobot 0.5.1 と同じ
- つないだだけでは、何も書き込まない(トルクも変えない)。書き込むのは、トルクの入/切、指令、原点合わせのときだけ
- 原点の値(サーボの中)と config/arms/<腕>.json が合わないと、角度を出さず、トルクも入れない"""
import json, os, time
from safety import JOINTS
from units import Calib
IDS = [1, 2, 3, 4, 5, 6]; MODEL = 777; MA = 6.5      # MA: 電流の 1 目盛り[mA](仮。実機で確かめる)
MODE, HOMING, PMIN, PMAX, TORQUE, ACC, GOAL, LOCK, POS = 33, 31, 9, 11, 40, 41, 42, 55, 56
CONF = [(MODE, 1, 0), (21, 1, 16), (23, 1, 0), (22, 1, 32)]          # 位置制御、P、I、D(LeRobot と同じ)
CONF_GRIP = [(16, 2, 500), (28, 2, 250), (36, 1, 25)]               # ハンドの焼き付き防止: 最大トルク、保護電流、過負荷のトルク
def sm(v, bit): return -(v & ((1 << bit) - 1)) if v >> bit & 1 else v & ((1 << bit) - 1)      # 符号と大きさの形 → 数
def to_sm(v, bit):
    if abs(v) >= 1 << bit: raise ValueError(f'{v} は大きすぎる')
    return (1 << bit | -v) if v < 0 else v
def u16(b, i): return b[i] | b[i + 1] << 8
def packet(i, ins, par): b = [i, len(par) + 2, ins, *par]; return bytes([255, 255, *b, ~sum(b) & 255])
WRITE_FAIL_MAX = 3      # 書き込みが、この周期数だけ続けて(各周期の中でやり直したうえで)失敗したら、通信が切れたとして止める
class Bus:
    def __init__(s, port): s.p = port; s.retried = 0
    def _tx(s, *a): s.p.reset_input_buffer(); s.p.write(packet(*a))
    def _rx(s, i, n):
        b = s.p.read(n + 6)
        if len(b) < n + 6: raise IOError(f'ID {i} の返事がない' if not b else f'ID {i} の返事が途中で切れた')
        if b[:2] != b'\xff\xff' or b[2] != i or b[3] != n + 2 or ~sum(b[2:-1]) & 255 != b[-1]: raise IOError(f'ID {i} の返事が壊れている')
        return b[5:-1]
    def read(s, i, addr, n, tries=3):
        for k in range(tries):
            try: s._tx(i, 2, [addr, n]); return s._rx(i, n)
            except IOError:
                if k == tries - 1: raise
    def write(s, i, addr, n, v, tries=3):
        for k in range(tries):
            try: s._tx(i, 3, [addr, *[v >> 8 * x & 255 for x in range(n)]]); s._rx(i, 0); return
            except IOError:
                if k == tries - 1: raise
    def sync_read(s, addr, n): s._tx(254, 0x82, [addr, n, *IDS]); return [s._rx(i, n) for i in IDS]
    def sync_write(s, addr, n, vs, tries=3, budget=0.08):
        """返事が無い書き込み(全サーボへ目標を 1 回)。目標は絶対の位置なので、同じ内容を送り直しても、2 度届いても同じ(安全)。
        失敗(SerialException・OSError・PermissionError など。USB が一瞬切れた、別のソフトが COM を開いた、など)は、同じ周期の中で tries 回まで、budget 秒以内でやり直す。それでもだめなら IOError(制御の周期を長く止めない)"""
        pk = [addr, n, *[y for i, v in zip(IDS, vs) for y in (i, *[v >> 8 * x & 255 for x in range(n)])]]; t0 = time.perf_counter(); last = None
        for k in range(tries):
            try: s._tx(254, 0x83, pk); s.retried += k; return
            except Exception as e:
                last = e
                if k == tries - 1 or time.perf_counter() - t0 > budget: break
                time.sleep(.002)
        raise IOError(f'書き込みに失敗: {last}')
class NoArm:
    name = 'none'; link = {}
    def read(s, now): raise IOError('腕につながっていない')
    def telemetry(s): return {}
    def write(s, deg): pass
    def set_torque(s, on):
        if on: raise IOError('腕につながっていない')
    def close(s): pass
class StsArm:
    def __init__(s, port, label, file, name='real'):
        s.name, s.label, s.file, s.bus = name, label, file, Bus(port); s.cal = None; s.raw = None; s.tel = {}; s.lost = False; s.bad = 0; s.n = 0; s.on = [False] * 6
        s.wbad = 0; s.comm_down = False; s.comm_msg = ''; s.events = []; s._retr = 0      # T33: 書き込みの失敗(続けた周期数・通信が切れたか・日本語の知らせ・記録に残す出来事)
        for i, j in zip(IDS, JOINTS):
            m = u16(s.bus.read(i, 3, 2), 0)
            if m != MODEL: raise IOError(f'ID {i}({j})の型番が違う: {m}(STS3215 は {MODEL})')
        s.on = [s.bus.read(i, TORQUE, 1)[0] == 1 for i in IDS]
        lim = [s.bus.read(i, 13, 3) for i in IDS]; s.lim = dict(temp_max=[float(x[0]) for x in lim], volt_max=[x[1] / 10 for x in lim], volt_min=[x[2] / 10 for x in lim])
        s.load()
    def regs(s): return [dict(homing_offset=sm(u16(s.bus.read(i, HOMING, 2), 0), 11), range_min=u16(s.bus.read(i, PMIN, 2), 0), range_max=u16(s.bus.read(i, PMAX, 2), 0)) for i in IDS]
    def load(s):
        """原点のファイルを読み、サーボの中の値と比べる"""
        s.cal, s.cal_msg = None, ''
        if not os.path.exists(s.file): s.cal_state, s.cal_msg = 'none', '原点合わせがまだ'; return
        try:
            with open(s.file, encoding='utf-8') as f: d = json.load(f)
            c = [d['motors'][j] for j in JOINTS]
            if any(not 0 <= m['range_min'] < m['range_max'] <= 4095 for m in c) or len(d['sign']) != 5 or any(x not in (1, -1) for x in d['sign']) or len(d['offset']) != 5 or any(abs(float(x)) > 30 for x in d['offset']): raise ValueError('値がおかしい')
        except Exception as e: s.cal_state, s.cal_msg = 'none', f'原点のファイルが読めない: {e!r}'; return
        bad = [j for j, m, r in zip(JOINTS, c, s.regs()) if any(m[k] != r[k] for k in r)]
        if bad: s.cal_state, s.cal_msg = 'mismatch', '原点のファイルと、サーボの中の値が違う(別の腕か、合わせ直したか): ' + '、'.join(bad); return
        s.cal, s.u, s.cal_state = c, Calib(d['sign'], d['offset'], (c[5]['range_max'] - c[5]['range_min']) * 360 / 4096), 'ok'
    def to_deg(s, raw):
        v = [(x - (m['range_min'] + m['range_max']) / 2) * 360 / 4095 for x, m in zip(raw[:5], s.cal)]; g = s.cal[5]
        return s.u.to_sim(v + [(raw[5] - g['range_min']) / (g['range_max'] - g['range_min']) * 100])
    def to_raw(s, deg):
        v = s.u.to_robot(deg); g = s.cal[5]; x = [a * 4095 / 360 + (m['range_min'] + m['range_max']) / 2 for a, m in zip(v[:5], s.cal)] + [v[5] / 100 * (g['range_max'] - g['range_min']) + g['range_min']]
        return [min(max(round(a), m['range_min']), m['range_max']) for a, m in zip(x, s.cal)]
    def read(s, now):
        """角度(度)。原点合わせがまだなら None。失敗は IOError"""
        try: r = s.bus.sync_read(POS, 15)
        except Exception as e:
            s.bad += 1
            if s.bad >= 25: s.lost = True       # 0.5 秒以上続いたら、電源が切れた可能性がある。トルクを入れ直すまで指令を出さない
            raise IOError(str(e))
        s.bad = 0; s.n += 1; g = (s.u.sign if s.cal else [1] * 5) + [1]; s.raw = [sm(u16(b, 0), 15) for b in r]
        s.tel = dict(speed=[k * sm(u16(b, 2), 15) * 360 / 4096 for k, b in zip(g, r)], load=[k * sm(u16(b, 4), 10) / 10 for k, b in zip(g, r)], current=[abs(sm(u16(b, 13), 15)) * MA for b in r], voltage=[b[6] / 10 for b in r], temp=[float(b[7]) for b in r], status=[b[9] for b in r])
        if s.n % 50 == 1:                        # 1 秒に 1 回、トルクが抜けていないか見る(過負荷や電源断で、サーボが自分で切ることがある)
            on = [x[0] == 1 for x in s.bus.sync_read(TORQUE, 1)]
            if any(a and not b for a, b in zip(s.on, on)): s.lost = True
            s.on = on
        return s.to_deg(s.raw) if s.cal else None
    def telemetry(s): return s.tel
    def ev(s, msg): s.events.append((time.time(), msg))
    def write(s, deg):
        """目標を書く。1 周期の中のやり直し(Bus.sync_write)で足りない失敗は、WRITE_FAIL_MAX 周期までは見逃す(目標は次の周期でまた送る。腕は前の目標のまま)。それ以上続いたら、通信が切れたとして IOError(サーバーが止める)。
        そのあと lost = True: 人がトルクを入れ直す(または つなぎ直す)まで、指令を出さない(電源が切れた可能性。電源断のあとの扱いと同じ)"""
        if s.lost or not s.cal: return
        raw = s.to_raw(deg)
        try: s.bus.sync_write(GOAL, 2, raw)
        except Exception as e:
            s.wbad += 1; s.ev(f'腕への書き込みに失敗({s.wbad} 周期続けて): {e}')
            if s.wbad < WRITE_FAIL_MAX: return
            s.lost = s.comm_down = True; s.comm_msg = f'腕への送信に失敗(USB が切れた可能性)。ケーブルを確かめて「つなぎ直す」を押す(詳細: {e})'; s.ev('腕への送信に失敗が続いた: 止めて、指令を出さない。つなぎ直しを待つ'); raise IOError(s.comm_msg)
        if s.bus.retried != s._retr: s.ev(f'書き込みを同じ周期の中でやり直した(累計 {s.bus.retried} 回)'); s._retr = s.bus.retried
        if s.wbad: s.ev(f'書き込みが戻った({s.wbad} 周期失敗のあと)'); s.wbad = 0
    def configure(s):
        for i in IDS:
            for a, n, v in CONF + (CONF_GRIP if i == 6 else []):
                if int.from_bytes(s.bus.read(i, a, n), 'little') == v: continue
                if s.on[i - 1]: raise IOError('サーボの設定を変えるため、いったん脱力する')
                s.put(i, a, n, v)
            s.bus.write(i, ACC, 1, 254)
        s.bus.write(6, 48, 2, 500)
    def put(s, i, a, n, v):
        """電源を切っても残る値を書き、読み返して確かめる"""
        s.bus.write(i, LOCK, 1, 0); s.bus.write(i, a, n, v); time.sleep(.005)
        if (g := int.from_bytes(s.bus.read(i, a, n), 'little')) != v: raise IOError(f'ID {i} の番地 {a} に書けない({v} のはずが {g})')
    def set_torque(s, on, deg=None):
        """on のときは、今の角度 deg を先に目標へ書き、読み返して確かめてから入れる。失敗したら全部切る"""
        if not on:
            err = []
            for i in IDS:
                try: s.bus.write(i, TORQUE, 1, 0)
                except Exception as e: err.append(str(e))
            if err: s.lost = True; raise IOError('脱力できない。電源を切ってください: ' + '、'.join(err))
            s.on, s.lost, s.comm_down, s.comm_msg, s.wbad = [False] * 6, False, False, '', 0; return
        if not s.cal: raise IOError(s.cal_msg)
        try:
            s.configure(); goal = s.to_raw(deg); s.bus.sync_write(GOAL, 2, goal)
            g = [u16(x, 0) for x in s.bus.sync_read(GOAL, 2)]; p = [sm(u16(x, 0), 15) for x in s.bus.sync_read(POS, 2)]
            if g != goal: raise IOError('目標の角度を書けない')
            if max(abs(a - b) for a, b in zip(g, p)) > 34: raise IOError('今の角度と目標が 3° 以上離れている(範囲の外か、動いている)')
            for i in IDS: s.bus.write(i, TORQUE, 1, 1); s.bus.write(i, LOCK, 1, 1)
            s.on, s.lost, s.comm_down, s.comm_msg, s.wbad = [True] * 6, False, False, '', 0
        except Exception as e:
            try: s.set_torque(False)
            except Exception as e2: raise IOError(f'{e}。{e2}')
            raise IOError(str(e))
    @property
    def link(s): return dict(port=s.label, cal=s.cal_state, cal_msg=s.cal_msg, torque=any(s.on), lost=s.lost, comm_down=s.comm_down, sign=list(s.u.sign) if s.cal else [1] * 5, offset=list(s.u.offset) if s.cal else [0.0] * 5, **s.lim)
    def close(s):
        try: s.bus.p.close()
        except Exception: pass
def ports():
    from serial.tools import list_ports
    return [dict(port=p.device, name=p.description or '', usb=p.vid is not None) for p in sorted(list_ports.comports(), key=lambda p: (p.vid is None, p.device))]
def open_real(port, file):
    import serial
    if port not in [p['port'] for p in ports()]: raise IOError(f'{port} が見つからない')
    try: p = serial.Serial(port, 1000000, timeout=.015, write_timeout=.05)
    except Exception as e: raise IOError(f'{port} を開けない(ほかのソフトが使っていないか): {e}')
    try: return StsArm(p, port, file)
    except Exception: p.close(); raise
