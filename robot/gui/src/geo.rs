//! (T117)cam2 の位置合わせの窓。サーバーの /v1/cam2_geo を読み、「今の画像で測る」→ 結果(3 台座の位置・前との差・棒の傾き b・斜めの基準の角)→ 人が「この値を使う」を押したときだけ保存を頼む。
//! 画像を読んで値を残すだけで、腕は動かさない。動いている間はサーバーが断る(busy に理由)
use crate::arm::Arm;
use eframe::egui::{self, Color32, RichText};
use serde_json::Value;
const RED: Color32 = Color32::from_rgb(198, 40, 40); const GREEN: Color32 = Color32::from_rgb(46, 125, 50); const AMBER: Color32 = Color32::from_rgb(178, 106, 0);
const NAMES: [(&str, &str); 3] = [("-60", "左 −60°"), ("0", "真ん中 0°"), ("60", "右 60°")];
/// 「この値を使う」を押せるか。だめなら理由
pub fn can_save(v: &Value) -> Result<u64, String> {
    if let Some(b) = v["busy"].as_str().filter(|b| !b.is_empty()) { return Err(format!("今は使えません: {b}")); }
    let j = &v["job"];
    match j["phase"].as_str().unwrap_or("") {
        "done" => {}
        "saved" => return Err("この結果は保存しました".into()),
        "running" => return Err("計算中".into()),
        _ => return Err("先に「今の画像で測る」を押す".into()),
    }
    if j["res"]["ok"] != true { return Err(format!("使えません: {}", j["res"]["why"].as_str().unwrap_or("見つからない台座がある"))); }
    j["id"].as_u64().ok_or_else(|| "結果の番号が無い".into())
}
/// 結果の表の行: (台座, 見つかった, 今, 前, 差, 幅)
pub fn rows(res: &Value) -> Vec<[String; 6]> {
    NAMES.iter().map(|(k, n)| { let d = &res["discs"][*k]; let xy = |v: &Value| format!("({}, {})", v[0], v[1]);
        if d.is_null() { return [n.to_string(), "—".into(), "—".into(), "—".into(), "—".into(), "—".into()]; }
        [n.to_string(), if d["found"] == true { format!("見つかった {}/{} 枚", d["n"], res["n"]) } else { format!("見つからない {}/{} 枚", d["n"], res["n"]) }, format!("({}, {})", d["x"], d["y"]), xy(&d["prev"]), format!("{:.0} 画素({:+}, {:+})", d["d_px"].as_f64().unwrap_or(0.0), d["dx"].as_i64().unwrap_or(0), d["dy"].as_i64().unwrap_or(0)), format!("{:.0}", d["w"].as_f64().unwrap_or(0.0))] }).collect()
}
/// 結果の要点の文(棒の傾き・回り・斜めの基準の角)
pub fn notes(res: &Value) -> Vec<String> {
    let f = |k: &str| res[k].as_f64().unwrap_or(f64::NAN); let mut o = vec![];
    if res["rod_b"].is_null() { return o; }
    let meas = res["rod_b_src"] == "meas";
    o.push(format!("右の棒の傾き b: {:+.3}({})", f("rod_b"), if meas { format!("画像で測った {}/{} 枚。円板の位置からの見込みは {:+.3}", res["rod_b_n"], res["n"], f("rod_b_est")) } else { format!("円板の位置からの見込み。{}", res["rod_b_why"].as_str().unwrap_or("")) }));
    o.push(format!("カメラの回り: 棒の画像の傾きの変わり {:+.1}°、台座の並びの回り {:+.1}°{}", f("rod_rot_deg"), f("rot_deg"), if res["same_view"] == true { "(前と同じ画角とみた)" } else { "" }));
    o.push(format!("斜めの基準の角(右): {:+.1}°(前の値 + 棒の傾きの変わり。コマを置いた画像では測っていない)", res["tilt_ax0"]["60"].as_f64().unwrap_or(f64::NAN)));
    o.push(format!("見下ろす角 φ {:.1}°、つかむ窓 {}、計算 {} ms", f("phi_deg"), res["grip_box"], res["ms"]));
    o
}
pub fn window(ctx: &egui::Context, arm: &Arm) {
    let (open, v, err) = { let s = arm.s.lock().unwrap(); (s.geo_open, s.geo.clone(), s.geo_err.clone()) };
    if !open { return; }
    let mut keep = true;
    egui::Window::new("cam2 の位置合わせ").collapsible(false).resizable(true).default_width(640.0).anchor(egui::Align2::CENTER_CENTER, egui::Vec2::ZERO).show(ctx, |ui| {
        ui.label("cam2 が動いたときに、3 つの台座の円板の位置とカメラの回りを、今の画像(数枚の中央値)で測り直します。腕は動かしません。\n「この値を使う」を押したときだけ、この PC の data/cam2_geo.json に残します(前の値は data/cam2_geo_写し/ に写します)。");
        let Some(v) = v else { ui.colored_label(if err.is_empty() { Color32::DARK_GRAY } else { RED }, if err.is_empty() { "読んでいます…".to_string() } else { err.clone() }); if ui.button("閉じる").clicked() { keep = false; } return; };
        let c = &v["cur"];
        ui.label(if c["src"] == "file" { format!("今の値: 保存した値({})", c["made"].as_str().unwrap_or("")) } else { "今の値: 保存した値は無い(前の画角の既定)".into() });
        if let Some(e) = c["err"].as_str().filter(|e| !e.is_empty()) { ui.colored_label(RED, e); }
        let busy = v["busy"].as_str().unwrap_or(""); if !busy.is_empty() { ui.colored_label(AMBER, format!("今は測れません: {busy}")); }
        let j = &v["job"]; let ph = j["phase"].as_str().unwrap_or("");
        ui.horizontal(|ui| {
            if ui.add_enabled(busy.is_empty() && ph != "running", egui::Button::new("今の画像で測る")).on_hover_text("腕や手が台座を隠していないときに押します。cam2 の画像を数秒集めます").clicked() { arm.geo_measure(); }
            if ph == "running" { ui.spinner(); ui.label(j["msg"].as_str().unwrap_or("")); }
        });
        if ph == "error" { ui.colored_label(RED, j["msg"].as_str().unwrap_or("")); }
        let res = &j["res"];
        if (ph == "done" || ph == "saved") && !res.is_null() {
            ui.separator();
            if res["ok"] == true { ui.colored_label(GREEN, "3 つの台座が見つかりました"); } else { ui.colored_label(RED, res["why"].as_str().unwrap_or("")); }
            egui::Grid::new("geo").striped(true).num_columns(6).show(ui, |ui| {
                for h in ["台座", "見つかったか", "今(画素)", "前(画素)", "前との差", "幅"] { ui.strong(h); } ui.end_row();
                for r in rows(res) { for (i, x) in r.iter().enumerate() { if i == 1 { ui.colored_label(if x.starts_with("見つかった") { GREEN } else { RED }, x); } else { ui.label(x); } } ui.end_row(); }
            });
            for n in notes(res) { ui.label(n); }
            if res["big"] == true {
                ui.colored_label(RED, RichText::new(format!("前との差が大きい(目安 {} 画素か {}° を越える)。{}", v["big_px"], v["big_deg"], res["warn"].as_str().unwrap_or(""))).strong());
                ui.colored_label(AMBER, "使ったあと、台座の案内の「基準を取る」も取り直してください(台座の基準は前の画角の画像です)");
            }
        }
        ui.separator();
        ui.horizontal(|ui| {
            let ok = can_save(&v);
            let b = ui.add_enabled(ok.is_ok(), egui::Button::new(RichText::new("この値を使う").strong()));
            let b = match &ok { Err(e) => b.on_disabled_hover_text(e.clone()), Ok(_) => b.on_hover_text("data/cam2_geo.json に残し、カメラの確かめ・台座の案内がこの値を使います") };
            if b.clicked() { if let Ok(id) = ok { arm.geo_save(id); } }
            if ph == "saved" { ui.colored_label(GREEN, "保存しました"); }
            if ui.button("閉じる").clicked() { keep = false; }
        });
    });
    if !keep { let mut s = arm.s.lock().unwrap(); s.geo_open = false; s.geo = None; }
}
#[cfg(test)]
mod tests {
    use super::*; use serde_json::json;
    fn st(phase: &str, ok: bool, busy: &str) -> Value { json!({"busy": busy, "job": {"id": 3, "phase": phase, "res": {"ok": ok, "why": "左の台座が見つからない", "n": 5, "discs": {"-60": {"found": true, "n": 5, "x": 452, "y": 293, "prev": [322, 395], "d_px": 164.6, "dx": 130, "dy": -102, "w": 85.0}}, "rod_b": -0.2556, "rod_b_src": "meas", "rod_b_n": 5, "rod_b_est": -0.23, "rod_rot_deg": 5.97, "rot_deg": 4.6, "tilt_ax0": {"60": 6.0}, "phi_deg": 36.3, "grip_box": [330, 49, 530, 319], "ms": 2500}}}) }
    #[test]
    fn 使えるのは測り終えて全部見つかり_動いていないときだけ() {
        assert_eq!(can_save(&st("done", true, "")), Ok(3));
        assert!(can_save(&st("done", false, "")).unwrap_err().contains("左の台座"));
        assert!(can_save(&st("done", true, "モデルの実行中(running)")).unwrap_err().contains("モデルの実行中"));
        assert!(can_save(&st("running", true, "")).is_err()); assert!(can_save(&st("saved", true, "")).is_err()); assert!(can_save(&st("idle", true, "")).is_err()); assert!(can_save(&json!({})).is_err());
    }
    #[test]
    fn 結果の表と要点() {
        let v = st("done", true, ""); let r = rows(&v["job"]["res"]);
        assert_eq!(r.len(), 3); assert_eq!(r[0][2], "(452, 293)"); assert_eq!(r[0][3], "(322, 395)"); assert!(r[0][4].starts_with("165 画素(+130, -102)")); assert_eq!(r[1][1], "—");
        let n = notes(&v["job"]["res"]); assert!(n[0].contains("-0.256") && n[0].contains("画像で測った 5/5 枚")); assert!(n[2].contains("+6.0°"));
    }
}
