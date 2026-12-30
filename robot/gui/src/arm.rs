//! 腕の制御サーバー(127.0.0.1:8901)とのやり取り。画面とは別のスレッドで行う
use serde::Deserialize;
use serde_json::{json, Value};
use std::{collections::VecDeque, sync::{Arc, Mutex}, time::{Duration, Instant}};
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct Joint { pub model: Option<f32>, pub target: Option<f32>, pub cmd: Option<f32>, pub present: Option<f32>, pub min: f32, pub max: f32, pub speed: Option<f32>, pub load: Option<f32>, pub current: Option<f32>, pub voltage: Option<f32>, pub temp: Option<f32>, pub status: Option<f32> }
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct Move { pub piece: String, pub src: i32, pub dst: i32, pub src_level: i32, pub dst_level: i32 }
/// 比較の計算の状態
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct CmpSt { pub phase: String, pub message: String, pub file: String }
#[derive(Deserialize, Clone, Default)]
#[serde(default)]
pub struct Fit { pub total: f32, pub offset: f32, #[serde(rename = "K")] pub k: Option<f32>, pub rms: f32, pub ok: bool }
#[derive(Deserialize, Clone, Default)]
#[serde(default)]
pub struct Out { pub pct: f32, pub max: f32, pub first: Option<f32> }
#[derive(Deserialize, Clone, Default)]
#[serde(default)]
pub struct CJoint { pub real: Vec<f32>, pub cmd: Vec<f32>, pub med: Vec<f32>, pub lo: Vec<f32>, pub hi: Vec<f32>, pub out: Out, pub fit: Option<Fit>, pub simfit: Option<Fit> }
/// 比較の結果(compare.py が書く)
#[derive(Deserialize, Clone, Default)]
#[serde(default)]
pub struct Cmp { pub title: String, #[serde(rename = "ref")] pub rf: String, pub ref_n: u32, pub note: Vec<String>, pub find: Vec<String>, pub t: Vec<f32>, pub events: Vec<f32>, pub joints: Vec<CJoint> }
/// シミュレーションのデモ
#[derive(Deserialize, Clone, Default)]
#[serde(default)]
pub struct SimRef { pub seg: Vec<f32>, pub med: Vec<[f32; 6]> }
impl SimRef {
    /// 始めから t 秒の角度
    pub fn at(&self, t: f32) -> Option<[f32; 6]> {
        if self.seg.len() != 3 || self.med.len() < 6 { return None; } let n = self.med.len() / 3; let mut a = 0.0;
        for (i, d) in self.seg.iter().enumerate() { if t < a + d || i == 2 { let u = ((t - a) / d.max(0.01)).clamp(0.0, 1.0); return Some(self.med[(i * n + (u * (n - 1) as f32) as usize).min(self.med.len() - 1)]); } a += d; } None
    }
}
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct ModelSt { pub phase: String, pub message: String, pub mode: String, pub model: String, pub t: f32, pub k: u32, pub n: u32, #[serde(rename = "move")] pub mv: Option<Move>, pub infer_ms: f32, pub speed: f32, pub blocked: Vec<String> }
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct HJoint { pub min: Option<f32>, pub now: Option<f32>, pub max: Option<f32>, pub deg: Option<f32>, pub expect: f32, pub wrap: bool, pub skip: bool }
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct Homing { pub phase: String, pub message: String, pub joints: Vec<HJoint> }
/// 実機とのつながり(模擬の腕のときは、ほとんど空)
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct Link { pub port: String, pub cal: String, pub cal_msg: String, pub torque: bool, pub lost: bool, pub comm_down: bool, pub sign: Vec<i32>, pub offset: Vec<f32>, pub temp_max: Vec<f32>, pub volt_min: Vec<f32>, pub volt_max: Vec<f32>, pub homing: Homing }
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct Port { pub port: String, pub name: String, pub usb: bool }
/// (T24)姿勢へ移動の状態。phase = idle / moving / arrived / stopped / error
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct PoseSt { pub phase: String, pub name: String, pub stage: String, pub stage_i: u32, pub n: u32, pub progress: f32, pub total_s: f32, pub err_deg: Option<f32>, pub msg: String }
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct PoseDef { pub name: String, pub deg: Vec<f32> }
/// (T24)較正。pan_zero_deg = 今の制御サーバーが使っている土台の零点、pan_zero_saved = local.toml に保存した値(違えば、起動し直すと効く)
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct CalibSt { pub pan_zero_deg: f32, pub pan_zero_target: f32, pub pan_zero_ramping: bool, pub pan_zero_rate: f32, pub pan_zero_saved: f32, pub pending: bool, pub backup: String, pub mm_per_deg: f32, pub max_deg: f32, pub safe_height_mm: f32, pub poses: Vec<PoseDef> }
/// (T25)更新の送り込み。pending = 置いてある包み(入れるのは人が押したときだけ)、applied = 入れた包み
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct DiffItem { pub key: String, pub before: Value, pub after: Value, pub restart: bool }
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct PendingUpd { pub id: String, pub kind: String, pub note: String, pub diff: Vec<DiffItem>, pub from_built: Vec<String>, pub to: String, pub now: String, pub files: Vec<String>, pub delete: Vec<String> }
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct AppliedUpd { pub id: String, pub kind: String, pub can_reapply: bool, pub at: String, pub undone: String, pub diff: Vec<DiffItem>, pub to: String, pub files: u32, pub staged: Vec<String> }
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct UpdateSt { pub open: bool, pub pending: Vec<PendingUpd>, pub applied: Vec<AppliedUpd>, pub restart: Vec<String>, pub msg: String }
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct Status { pub link: Link, pub compare: CmpSt, pub unix: f64, pub backend: String, pub state: String, pub reason: String, pub slow: bool, pub cam_after: String, pub hover_probe: bool, pub grip_offset: bool, pub hover_top: std::collections::HashMap<String, Vec<f64>>, pub owner: Option<String>, pub error: String, pub log_error: String, pub data_dir: String, pub disk_gb: f32, pub start_pose: Vec<f32>, pub model: ModelSt, pub pose: PoseSt, pub calib: CalibSt, pub update: UpdateSt, pub built: String, pub joints: Vec<Joint> }
#[derive(Deserialize, Clone, Default, Debug)]
#[serde(default)]
pub struct ModelInfo { pub dir: String, pub name: String, pub note: String, pub sim_result: String, pub ready: bool }
pub const NAMES: [&str; 6] = ["土台", "肩", "ひじ", "手首の曲げ", "手首の回転", "ハンド"];
/// グラフの 1 点。値は [モデル, 目標, 指令, 実際, 速さ, 負荷, 電流, 電圧, 温度][関節]
#[derive(Clone)]
pub struct Sample { pub t: f64, pub v: [[f32; 6]; 9] }
#[derive(Clone, Copy, PartialEq)]
pub enum Hold { Jog(usize, f32), Home }
#[derive(Default)]
pub struct Shared { pub st: Option<Status>, pub t: Option<Instant>, pub hist: VecDeque<Sample>, pub models: Vec<ModelInfo>, pub hold: Option<(Hold, Instant)>, pub msg: String, pub msg_t: Option<Instant>, pub stop_err: String, pub ports: Vec<Port>, pub ui_t: Option<Instant>,
    /// (2026-12-13)台座を合わせる案内。stand_on の間だけ 1 秒ごとにサーバーの /v1/stand を読む。ask_ref は「基準を取る」の確かめの窓
    pub stand_on: bool, pub stand: Option<Value>, pub stand_err: String, pub stand_t: Option<Instant>, pub ask_ref: bool,
    /// (T91)cam2 の距離の重ね描き。ov_on の間だけ 0.1 秒ごとにサーバーの /v1/cam_ov を読む(既定はオフ。オフのときは読まない)
    pub ov_on: bool, pub ov: Option<Value>, pub ov_err: String,
    /// (T24)細かい合わせの 1 回ぶんの最中(押しても重ねない)
    pub nudging: bool }
#[derive(Clone)]
pub struct Arm { pub s: Arc<Mutex<Shared>>, pub url: String }
fn agent(ms: u64) -> ureq::Agent { ureq::AgentBuilder::new().timeout(Duration::from_millis(ms)).max_idle_connections(0).build() }
fn post(a: &ureq::Agent, url: &str, d: Value) -> Result<(), String> {
    match a.post(url).send_json(d) {
        Ok(_) => Ok(()),
        Err(ureq::Error::Status(_, r)) => Err(r.into_json::<Value>().ok().and_then(|v| v["error"].as_str().map(String::from)).unwrap_or_else(|| "断られました".into())),
        Err(_) => Err("制御サーバーに届きません".into()),
    }
}
impl Arm {
    pub fn new() -> Self {
        let url = std::env::var("SO101_SERVER").unwrap_or_else(|_| "http://127.0.0.1:8901".into());
        let a = Arm { s: Default::default(), url }; a.s.lock().unwrap().stand_on = std::env::var_os("SO101_STAND").is_some(); let (p, h) = (a.clone(), a.clone());      // SO101_STAND: 試しのとき、台座の案内を始めから出す
        a.s.lock().unwrap().ov_on = std::env::var_os("SO101_OV").is_some(); let o = a.clone(); std::thread::spawn(move || o.overlaying());      // SO101_OV: 試しのとき、重ね描きを始めから出す
        let g = a.clone(); std::thread::spawn(move || p.poll()); std::thread::spawn(move || h.holding()); std::thread::spawn(move || g.standing()); a
    }
    fn poll(&self) {
        let ag = agent(400); let mut n = 0u32;
        loop {
            if let Ok(st) = ag.get(&format!("{}/v1/status{}", self.url, if self.s.lock().unwrap().ui_t.map_or(false, |t| t.elapsed() < Duration::from_millis(500)) { "?ui=1" } else { "" })).call().map_err(|_| ()).and_then(|r| r.into_json::<Value>().map_err(|_| ())).map(parse_status) {
                let mut s = self.s.lock().unwrap();
                let mut v = [[f32::NAN; 6]; 9];
                for (i, j) in st.joints.iter().take(6).enumerate() { for (k, x) in [j.model, j.target, j.cmd, j.present, j.speed, j.load, j.current, j.voltage, j.temp].into_iter().enumerate() { v[k][i] = x.unwrap_or(f32::NAN); } }
                s.hist.push_back(Sample { t: st.unix, v }); while s.hist.len() > 1500 { s.hist.pop_front(); }
                s.st = Some(st); s.t = Some(Instant::now()); drop(s);
                if n % 100 == 0 { if let Ok(r) = ag.get(&format!("{}/v1/models", self.url)).call() { if let Ok(v) = r.into_json::<Value>() { if let Ok(m) = serde_json::from_value(v["models"].clone()) { self.s.lock().unwrap().models = m; } } } }
                n += 1;
            }
            std::thread::sleep(Duration::from_millis(50));
        }
    }
    /// 押している間だけ動かす。画面が固まると hold が古くなり、指令が途切れて腕が止まる
    fn holding(&self) {
        let ag = agent(250); let mut active = false;
        loop {
            let (h, pose) = { let s = self.s.lock().unwrap(); (s.hold.filter(|x| x.1.elapsed() < Duration::from_millis(150)).map(|x| x.0), s.st.as_ref().map(|x| x.start_pose.clone()).unwrap_or_default()) };
            let r = match h {
                Some(Hold::Jog(j, d)) => { active = true; post(&ag, &format!("{}/v1/jog", self.url), json!({"joint": j, "deg": d, "source": "gui"})) }
                Some(Hold::Home) if pose.len() == 6 => { active = true; post(&ag, &format!("{}/v1/target", self.url), json!({"deg": pose, "source": "gui"})) }
                _ if active => { active = false; post(&ag, &format!("{}/v1/release", self.url), json!({"source": "gui"})) }
                _ => Ok(()),
            };
            if let Err(e) = r { self.say(e); }
            std::thread::sleep(Duration::from_millis(50));
        }
    }
    /// (T24)1 関節を deg だけ動かす。1 回押すと 1 回。既存の /v1/jog で指令を 1 回足し、腕が着く間(0.15 秒。指令の速さ 20°/秒 でも 0.5° は 0.03 秒)指令を保ってから release する。
    /// jog は release するまで MOVING のままで、0.3 秒で指令が途切れて止まるため、0.15 秒で release する
    pub fn nudge(&self, joint: usize, deg: f32) {
        { let mut s = self.s.lock().unwrap(); if s.nudging { return; } s.nudging = true; }
        let a = self.clone();
        std::thread::spawn(move || {
            let ag = agent(1000); let r = post(&ag, &format!("{}/v1/jog", a.url), json!({"joint": joint, "deg": deg, "source": "gui"}));
            if r.is_ok() { std::thread::sleep(Duration::from_millis(150)); }
            let r2 = post(&ag, &format!("{}/v1/release", a.url), json!({"source": "gui"}));
            if let Err(e) = r.and(r2) { a.say(e); }
            a.s.lock().unwrap().nudging = false;
        });
    }
    /// (T25)置いてある更新を「入れる」/ 入れた更新を「元へ戻す」/「捨てる」。path = apply・undo・discard。結果は画面の上に出す
    pub fn update_do(&self, path: &'static str, id: &str) {
        let (a, i) = (self.clone(), id.to_string());
        std::thread::spawn(move || match post(&agent(10000), &format!("{}/v1/update/{path}", a.url), json!({"id": i})) {
            Ok(_) => a.say(match path { "apply" => "入れました(プログラムの更新なら、制御サーバーと画面を起動し直してください)", "reapply" => "置きました。内容を見て「入れる」を押してください", "undo" => "元へ戻しました(プログラムなら、起動し直してください)", _ => "捨てました" }.into()),
            Err(e) => a.say(format!("できません: {e}")),
        });
    }
    /// (T33)通信が切れた腕を、さっきと同じ種類・ポートでつなぎ直す。つないだあとは脱力の状態で、トルクは人が入れ直す
    pub fn reconnect(&self) {
        let a = self.clone();
        std::thread::spawn(move || match post(&agent(10000), &format!("{}/v1/arm/reconnect", a.url), json!({})) { Ok(_) => a.say("つなぎ直しました。腕の状態を確かめて、トルクを入れ直してください".into()), Err(e) => a.say(format!("つなぎ直せません: {e}")) });
    }
    /// (T24)姿勢へ移動を頼む。進みと「着いた」は、状態(status.pose)で見る
    pub fn pose_go(&self, name: &str) {
        let (a, n) = (self.clone(), name.to_string());
        std::thread::spawn(move || if let Err(e) = post(&agent(1500), &format!("{}/v1/pose", a.url), json!({"name": n, "gui": true})) { a.say(e); });
    }
    /// (T24)土台の零点を local.toml へ保存する(反映は、脱力ならすぐ・保持ならゆっくり(T28))
    pub fn save_pan_zero(&self, deg: f32) {
        let a = self.clone();
        std::thread::spawn(move || match post(&agent(3000), &format!("{}/v1/calib/pan_zero", a.url), json!({"deg": deg})) {
            Ok(_) => a.say(format!("土台の零点 {deg:.3}° を local.toml に保存しました(写しを取りました)。制御サーバーを起動し直すと効きます")),
            Err(e) => a.say(format!("保存できません: {e}")),
        });
    }
    /// 台座のずれを読む(腕には触らない)
    /// (T91)重ね描きの値を読む。オフの間は何もしない(切ったら古い値を捨てる)
    fn overlaying(&self) {
        let ag = agent(500);
        loop {
            let on = self.s.lock().unwrap().ov_on;
            if on {
                let r = match ag.get(&format!("{}/v1/cam_ov", self.url)).call() {
                    Ok(r) => r.into_json::<Value>().map_err(|_| "答えが読めない".to_string()),
                    Err(ureq::Error::Status(404, _)) => Err("制御サーバーが古い(/v1/cam_ov が無い)".into()),
                    Err(_) => Err("制御サーバーに届きません".into()),
                };
                let mut s = self.s.lock().unwrap();
                match r { Ok(v) => { s.ov = Some(v); s.ov_err.clear(); } Err(e) => { s.ov = None; s.ov_err = e; } }
            } else { let mut s = self.s.lock().unwrap(); if s.ov.is_some() { s.ov = None; } }
            std::thread::sleep(Duration::from_millis(if on { 100 } else { 200 }));
        }
    }
    fn standing(&self) {
        let ag = agent(3000);
        loop {
            if self.s.lock().unwrap().stand_on {
                let r = match ag.get(&format!("{}/v1/stand", self.url)).call() {
                    Ok(r) => r.into_json::<Value>().map_err(|_| "答えが読めない".to_string()),
                    Err(ureq::Error::Status(_, r)) => Err(r.into_json::<Value>().ok().and_then(|v| v["error"].as_str().map(String::from)).unwrap_or_else(|| "断られました".into())),
                    Err(_) => Err("制御サーバーに届きません".into()),
                };
                let mut s = self.s.lock().unwrap();
                match r { Ok(v) => { s.stand = Some(v); s.stand_err.clear(); } Err(e) => { s.stand = None; s.stand_err = e; } }
                s.stand_t = Some(Instant::now());
            }
            std::thread::sleep(Duration::from_millis(1000));
        }
    }
    /// 今の cam2 の画像で、台座の基準を取り直す
    pub fn stand_ref(&self) {
        let a = self.clone();
        std::thread::spawn(move || match post(&agent(8000), &format!("{}/v1/stand/ref", a.url), json!({})) { Ok(_) => a.say("台座の基準を取りました".into()), Err(e) => a.say(format!("基準を取れません: {e}")) });
    }
    pub fn say(&self, m: String) { let mut s = self.s.lock().unwrap(); s.msg = m; s.msg_t = Some(Instant::now()); }
    pub fn hold(&self, h: Hold) { self.s.lock().unwrap().hold = Some((h, Instant::now())); }
    pub fn send(&self, path: &'static str, d: Value) {
        let a = self.clone();
        std::thread::spawn(move || if let Err(e) = post(&agent(1500), &format!("{}/v1/{path}", a.url), d) { a.say(e) });
    }
    /// つながっているシリアルの一覧を取り直す
    pub fn find_ports(&self) {
        let a = self.clone();
        std::thread::spawn(move || match agent(5000).get(&format!("{}/v1/ports", a.url)).call().ok().and_then(|r| r.into_json::<Value>().ok()).and_then(|v| serde_json::from_value::<Vec<Port>>(v["ports"].clone()).ok()) {
            Some(p) => { if p.is_empty() { a.say("シリアルの機器が見つかりません".into()); } a.s.lock().unwrap().ports = p }
            None => a.say("シリアルの一覧が取れません".into()),
        });
    }
    /// 停止。ほかの通信を待たずに、別の接続で送る
    pub fn stop(&self) {
        let a = self.clone(); self.s.lock().unwrap().hold = None;
        std::thread::spawn(move || {
            for _ in 0..3 { if post(&agent(300), &format!("{}/v1/stop", a.url), json!({"reason": "停止ボタン"})).is_ok() { a.s.lock().unwrap().stop_err.clear(); return; } }
            a.s.lock().unwrap().stop_err = "停止が届きません。電源を切ってください".into();
        });
    }
    /// ハンドを開く。押している間の動きを先にやめ、届かなければ 3 回まで送る
    pub fn open_hand(&self) {
        let a = self.clone(); self.s.lock().unwrap().hold = None;
        std::thread::spawn(move || {
            let mut r = Ok(());
            for _ in 0..3 { r = post(&agent(300), &format!("{}/v1/hand/open", a.url), json!({})); if r.as_ref().map_or_else(|e| e != "制御サーバーに届きません", |_| true) { break; } }
            if let Err(e) = r { a.say(format!("ハンドを開けません: {e}")); }
        });
    }
    pub fn alive(&self) -> bool { self.s.lock().unwrap().t.map_or(false, |t| t.elapsed() < Duration::from_millis(700)) }
}
/// motor.csv を読む。多いときは間引く(画面用。ファイルは変えない)
pub fn load_csv(p: &std::path::Path) -> Result<Vec<Sample>, String> {
    use std::io::{BufRead, BufReader};
    let f = std::fs::File::open(p).map_err(|e| e.to_string())?; let step = (f.metadata().map(|m| m.len()).unwrap_or(0) / 350 / 20000 + 1) as usize;
    let mut out = vec![]; let mut idx: Vec<usize> = vec![];
    for (i, l) in BufReader::new(f).lines().enumerate() {
        let l = l.map_err(|e| e.to_string())?; let c: Vec<&str> = l.split(',').collect();
        if i == 0 { for k in ["model", "target", "cmd", "present", "speed", "load", "current", "voltage", "temp"] { idx.push(c.iter().position(|x| x.starts_with(&format!("{k}_"))).ok_or("形が違う")?); } continue; }
        if i % step != 0 { continue; }
        let Some(t) = c.first().and_then(|x| x.parse().ok()) else { continue };
        let mut v = [[f32::NAN; 6]; 9];
        for (k, &s) in idx.iter().enumerate() { for j in 0..6 { v[k][j] = c.get(s + j).and_then(|x| x.parse().ok()).unwrap_or(f32::NAN); } }
        out.push(Sample { t, v });
    }
    Ok(out)
}
/// オブジェクトの欄の null を取り除く(String・数の欄は、欄が無いのと同じ既定値になる。配列の中の null は残す)。T26: 制御サーバーが `"to": null` を返したとき、状態の読み取り全体が失敗し、「つながっていません」になった
pub fn strip_nulls(v: &mut Value) {
    match v {
        Value::Object(m) => { m.retain(|_, x| !x.is_null()); for x in m.values_mut() { strip_nulls(x); } }
        Value::Array(a) => for x in a { strip_nulls(x); },
        _ => {}
    }
}
/// 状態(JSON)を読む。null は既定値にし、それでも読めない欄(型が違うなど)は、その欄だけを既定値にして、ほかは使う。1 つの欄が読めないだけで、つながらない扱いにはしない
pub fn parse_status(mut v: Value) -> Status {
    strip_nulls(&mut v);
    if let Ok(s) = serde_json::from_value::<Status>(v.clone()) { return s; }
    let mut keep = serde_json::Map::new();
    if let Value::Object(m) = &v { for (k, x) in m { let mut one = serde_json::Map::new(); one.insert(k.clone(), x.clone()); if serde_json::from_value::<Status>(Value::Object(one)).is_ok() { keep.insert(k.clone(), x.clone()); } } }
    serde_json::from_value(Value::Object(keep)).unwrap_or_default()
}
#[cfg(test)]
mod status_tests {
    use super::*;
    /// 制御用 PC の実際の /v1/status(2026-12-14 21:47、設定の更新を 1 つ入れた後)。update.applied[0].to が null(T26 の原因)
    const LIVE: &str = include_str!("testdata/status_live_null_to.json");
    #[test]
    fn 実際の状態はそのまま読めない_nullで落ちていた() { assert!(serde_json::from_str::<Status>(LIVE).is_err(), "null の文字列は serde の既定では読めない(これが原因だった)"); }
    #[test]
    fn 実際の状態を読む() {
        let s = parse_status(serde_json::from_str(LIVE).unwrap());
        assert_eq!(s.update.applied.len(), 1); assert_eq!(s.update.applied[0].to, ""); assert_eq!(s.update.applied[0].kind, "config"); assert_eq!(s.update.applied[0].diff[0].key, "calib.pan_zero_deg");
        assert_eq!(s.built, "2026-12-14 20:59"); assert_eq!(s.state, "OFF"); assert_eq!(s.calib.poses.len(), 8); assert!((s.calib.pan_zero_deg - 1.0).abs() < 1e-6); assert!(s.update.open); assert!(s.owner.is_none());
    }
    #[test]
    fn どの文字列と数の欄が_nullでも読める() {
        let mut v: Value = serde_json::from_str(LIVE).unwrap();
        fn nullify(v: &mut Value, n: &mut usize) { match v { Value::Object(m) => for (_, x) in m.iter_mut() { if x.is_string() || x.is_number() || x.is_boolean() { *x = Value::Null; *n += 1; } else { nullify(x, n); } }, Value::Array(a) => for x in a { nullify(x, n); }, _ => {} } }
        let mut n = 0; nullify(&mut v, &mut n); assert!(n > 40);
        let s = parse_status(v); assert_eq!(s.state, ""); assert_eq!(s.update.applied.len(), 1); assert_eq!(s.calib.poses.len(), 8); assert_eq!(s.calib.poses[0].name, "");
    }
    #[test]
    fn 欄が1つ型違いでも_ほかは使える() {
        let s = parse_status(serde_json::json!({"state": "HOLD", "built": "v1", "calib": {"pan_zero_deg": "x"}, "update": {"open": true, "applied": [{"id": "a", "files": "many"}]}, "joints": []}));
        assert_eq!(s.state, "HOLD"); assert_eq!(s.built, "v1"); assert_eq!(s.calib.pan_zero_deg, 0.0); assert!(s.update.applied.is_empty());      // 読めない欄(calib・update)だけ既定値
        let s = parse_status(serde_json::json!([1, 2])); assert_eq!(s.state, "");      // 形が違っても落ちない
    }
    #[test]
    fn 配列の中のnullは残る() { let mut v = serde_json::json!({"a": null, "b": [null, 1], "c": {"d": null}}); strip_nulls(&mut v); assert_eq!(v, serde_json::json!({"b": [null, 1], "c": {}})); }
}
