"""モデルの実行。推論は別プログラム(infer.py)で、標準入出力でつなぐ"""
import json, math, os, queue, subprocess, sys, threading, time
RINGS = {'ring_l': '大', 'ring_m': '中', 'ring_s': '小'}; DT = 0.05; GUI_LOST = 1.0
def solve(n, a, b, c): return [] if n == 0 else solve(n - 1, a, c, b) + [(a, b)] + solve(n - 1, c, b, a)
def moves7(src, dst):
    aux = ({-60, 0, 60} - {src, dst}).pop(); st = {src: ['ring_l', 'ring_m', 'ring_s'], dst: [], aux: []}; out = []
    for p, q in solve(3, src, dst, aux): n = st[p].pop(); out.append(dict(piece=n, src=p, dst=q, src_level=len(st[p]), dst_level=len(st[q]))); st[q].append(n)
    return out
class Infer:
    def __init__(s):
        s.p = subprocess.Popen([sys.executable, '-u', os.path.join(os.path.dirname(os.path.abspath(__file__)), 'infer.py')], stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, encoding='utf-8', env={**os.environ, 'PYTHONIOENCODING': 'utf-8'})
        s.q = queue.Queue(); threading.Thread(target=s._rd, daemon=True).start()
    def _rd(s):
        for l in s.p.stdout: s.q.put(l)
        s.q.put(None)
    def ask(s, timeout, **d):
        s.p.stdin.write(json.dumps(d) + '\n'); s.p.stdin.flush()
        try: l = s.q.get(timeout=timeout)
        except queue.Empty: raise RuntimeError('推論の返事がない')
        if l is None: raise RuntimeError('推論のプログラムが終わった')
        r = json.loads(l)
        if 'error' in r: raise RuntimeError(r['error'])
        return r
    def close(s):
        try: s.p.kill(); s.p.wait(2)
        except Exception: pass
class Runner:
    """phase: idle → loading → ready → running → wait(人が 置けた/失敗 を押す)→ ready か idle"""
    def __init__(s, ctl, kit): s.ctl, s.kit = ctl, kit; s.phase, s.msg, s.mode, s.name = 'idle', '', '', ''; s.moves, s.k, s.t = [], 0, 0.0; s.inf = None; s.action = None; s.t0 = None; s.why = ''; s.gen = 0; s.ms = 0.0; s.speed = 1.0; s.rows = []; s.name_replay = ''; s.held = False; s.paused = 0
    def models(s):
        out = []; d = os.path.join(s.kit, 'models')
        for n in sorted(os.listdir(d)) if os.path.isdir(d) else []:
            try:
                with open(os.path.join(d, n, 'model.json'), encoding='utf-8') as f: j = json.load(f)
                j['dir'] = n; j['ready'] = os.path.exists(os.path.join(d, n, j['file'])); out.append(j)
            except Exception: pass
        return out
    def status(s): return dict(phase=s.phase, message=s.msg, mode=s.mode, model=s.name_replay if s.mode == 'replay' else s.name, t=round(s.t, 2), k=s.k + 1 if s.moves else 0, n=len(s.moves), move=s.moves[s.k] if s.k < len(s.moves) else None, infer_ms=round(s.ms, 1), paused=s.paused, speed=s.speed if s.mode == 'replay' else 1.0)
    def prepare(s, d):
        if s.phase in ('loading', 'running', 'wait'): raise ValueError('今は準備できない')
        name, mode, p, a, b = d.get('model'), d.get('mode'), d.get('piece'), d.get('src'), d.get('dst')
        if name not in [m['dir'] for m in s.models() if m['ready']]: raise ValueError('モデルが無い')
        if mode not in ('dry', 'one', 'seven', 'seven_auto', 'replay') or a not in (-60, 0, 60) or b not in (-60, 0, 60) or a == b or p not in RINGS: raise ValueError('動かし方の指定が違う')
        s.moves = moves7(a, b) if mode in ('seven', 'seven_auto') else [dict(piece=p, src=a, dst=b, src_level=0, dst_level=0)]
        if mode == 'replay':      # シミュレーションの指令を、コマなしで腕に送る(腕のくせを測る。docs/差分分析.md)
            if d.get('speed') not in (.25, .5, 1): raise ValueError('速さは 0.25・0.5・1')
            f = os.path.join(s.kit, 'models', name, 'sim_ref', f'{p}_{a}_{b}_{"2_0" if p == "ring_s" else "x"}.json')
            if not os.path.exists(f): raise ValueError('この手のデモは無い(小の、3 段から始まる 1 手目だけ送れる)')
            with open(f, encoding='utf-8') as g: s.rows = json.load(g)['rep_cmd']
            s.moves = [dict(piece=p, src=a, dst=b, src_level=2, dst_level=0)]; s.name_replay, s.speed, s.mode, s.k, s.phase, s.msg = name, d['speed'], mode, 0, 'ready', ''; return
        s.mode, s.k, s.phase, s.msg = mode, 0, 'loading', 'モデルを読み込み中'
        if s.name == name and s.inf: s.phase, s.msg = 'ready', ''; return
        s.gen += 1; threading.Thread(target=s._load, args=(name, s.gen), daemon=True).start()
    def _load(s, name, gen):
        old, s.inf, s.name = s.inf, None, ''
        if old: old.close()
        inf = None
        try:
            inf = Infer(); inf.ask(60, cmd='load', dir=os.path.join(s.kit, 'models', name))
            with s.ctl.lock: s.inf, s.name, s.phase, s.msg = inf, name, 'ready', ''
        except Exception as e:
            if inf: inf.close()
            with s.ctl.lock: s.phase, s.msg = 'idle', f'読み込めない: {e}'
    def check(s):
        """始めてよいか。だめな理由の一覧"""
        c = s.ctl; out = []; age = time.perf_counter() - c.t_read
        if s.phase != 'ready': out.append('準備ができていない')
        if hasattr(c, 'pose_moving') and c.pose_moving(): out.append('姿勢へ移動中')
        if age > c.safe.cfg.read_stale: out.append('角度が読めていない')
        elif c.present is None: out.append(getattr(c.arm, 'cal_msg', '') or '角度が分からない')
        if s.mode != 'dry':
            if c.safe.state != 'HOLD': out.append('トルクが入って止まっている状態ではない')
            if c.safe.slow and not (s.mode == 'replay' and s.speed < 1): out.append('「ゆっくり」を切る(モデルは速さを変えられない)')
            if s.k == 0 and c.present and max(abs(a - b) for a, b in zip(c.present, c.start_pose)) > c.start_tol: out.append('始めの姿勢にいない')
        return out
    def start(s, gui=False):
        """gui=True(画面から始めた)なら、画面の応答が 1 秒ないと止める。画面が無いと、スペースキーの停止が効かないため"""
        bad = s.check()
        if bad: raise ValueError('、'.join(bad))
        s.need_gui = gui; s.phase, s.msg, s.why, s.t = 'running', '', '', 0.0; threading.Thread(target=s._run, daemon=True).start()
    def cancel(s, why):
        if s.phase == 'running' and not s.why: s.why = why
    def _run(s):
        c = s.ctl; m = s.moves[s.k]; s.t0 = time.time(); s.last = s.name; mono = time.perf_counter(); i = 0; why = ''; owned = False; s.paused = 0
        try:
            if s.mode != 'replay': s.inf.ask(2, cmd='start', **m)
            while True:
                t = mono + i * DT; now = time.perf_counter()
                if now < t: time.sleep(t - now)
                elif now - t > 0.25: raise RuntimeError('推論が間に合わない')
                with c.lock:
                    if s.why: why = s.why; break
                    if s.mode != 'dry' and owned and c.safe.state != 'MOVING': why = f'止まった({c.safe.reason or c.safe.state})'; break
                    if c.present is None or time.perf_counter() - c.t_read > c.safe.cfg.read_stale: why = '角度が読めない'; break
                    if s.need_gui and s.mode != 'dry' and time.perf_counter() - c.t_gui > GUI_LOST: why = '画面の応答がない'; break
                    st = [math.radians(x) for x in c.present]
                    pz = c.place_pause(time.perf_counter()) if s.mode not in ('dry', 'replay') and owned and hasattr(c, 'place_pause') else ''
                    if pz:      # (2026-12-13 段階 2、B-1)置く間に止まる・遅くした腕を待つ間は、推論を呼ばない(方策の時計も止まる)。指令は送り続ける(途切れで止まらないため)
                        c.safe.command(list(c.safe.cmd) if pz in ('hold', 'cam') else s.action, 'model', time.perf_counter()); s.paused += 1; i += 1; continue
                if s.mode == 'replay': x = min(i * s.speed, len(s.rows) - 1); n = min(int(x), len(s.rows) - 2); r = dict(action=[math.radians(u + (v - u) * (x - n)) for u, v in zip(s.rows[n], s.rows[n + 1])], t=i * DT, end=x >= len(s.rows) - 1, timeout=False)
                else: w0 = time.perf_counter(); r = s.inf.ask(0.25, cmd='step', state=st); s.ms = (time.perf_counter() - w0) * 1e3
                with c.lock:
                    if s.why: why = s.why; break
                    s.action = [math.degrees(x) for x in r['action']]; s.t = r['t']; s.held = bool(r.get('held'))
                    if s.mode != 'dry': c.safe.command(s.action, 'model', time.perf_counter()); owned = True
                if r['end']: why = 'end'; break
                if r['timeout']: why = '時間切れ'; break
                i += 1
        except Exception as e: why = f'{e}'
        with c.lock:
            s.action = None; s.held = False
            if why not in ('end', '中止') and s.mode != 'dry': c.safe.stop(why, c.present)
            elif s.mode != 'dry': c.safe.release('model')
            if s.mode != 'replay' and '推論' in why and s.inf: s.inf.close(); s.inf, s.name = None, ''
            s.why = why; s.msg = '手が終わった' if why == 'end' else why
            auto = s.mode == 'seven_auto' and why == 'end' and s.k + 1 < len(s.moves)      # 7 手続けて: 確認せずに次の手へ
            if auto: c.episode(s, 'auto', ''); s.k += 1; s.why, s.msg = '', '次の手へ'
            elif s.mode == 'dry': c.episode(s, 'dry', ''); s.phase = 'ready' if s.inf else 'idle'
            elif s.mode == 'replay': c.episode(s, 'replay', f'speed={s.speed}'); s.phase = 'ready'
            else: s.phase = 'wait'
        if auto: s._next()
    def _next(s):
        """7 手続けて: 1 秒止まって保持してから、次の手。その間に止めた・中止したら、そこで終わる"""
        c = s.ctl; time.sleep(1.0)
        with c.lock:
            bad = s.why or (c.safe.state != 'HOLD' and f'止まった({c.safe.reason or c.safe.state})') or ('' if c.present is not None and time.perf_counter() - c.t_read <= c.safe.cfg.read_stale else '角度が読めない')
            if bad: s.phase, s.msg, s.action = 'idle', f'{s.k} 手目のあとで終わった: {bad}', None; return
            s.t = 0.0
        s._run()
    def result(s, ok, note):
        if s.phase != 'wait': raise ValueError('印を付ける手がない')
        s.ctl.episode(s, 'ok' if ok else 'ng', note); more = ok and s.why == 'end' and s.k + 1 < len(s.moves)
        s.phase, s.msg = ('ready', '次の手') if more else ('idle', '終わり')
        if more: s.k += 1
    def abort(s):
        if s.phase == 'running': s.cancel('中止')
        elif s.phase == 'ready': s.phase, s.msg = 'idle', ''
