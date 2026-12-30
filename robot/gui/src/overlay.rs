//! (T91)cam2 の映像に、制御サーバーのカメラの測り(置く間の watch)を重ねる。値はサーバーの GET /v1/cam_ov(server.py の cam_ov、cam_check.measure_watch の ov)。
//! 座標はサーバーが読んだ画像(保存した cam2 の 1 枚、向きを変える前。1280×720)の画素。色は tools/cam_explain.py の手本と同じ。
//! オフのときは、ここは呼ばれない(読む糸も読まない)
use crate::config::CamCfg;
use eframe::egui::{self, Color32, Pos2, Rect, Stroke, Vec2};
use serde_json::Value;
/// これより古い結果(画像の時刻の差、秒)は薄く描く。STALE_HIDE より古いと線は描かない
pub const STALE_FADE: f64 = 1.0;
pub const STALE_HIDE: f64 = 3.0;
/// 元の画像の画素 → 画面の点。w × h の画像を、画面の四角 d(縦横の比は保ったまま映した所)へ。反転は映すときと同じ
#[derive(Clone, Copy, Debug)]
pub struct Map { pub w: f32, pub h: f32, pub flip_h: bool, pub flip_v: bool, pub d: Rect }
impl Map {
    pub fn at(&self, x: f32, y: f32) -> Pos2 {
        let (x, y) = (if self.flip_h { self.w - x } else { x }, if self.flip_v { self.h - y } else { y });
        self.d.min + Vec2::new(x / self.w * self.d.width(), y / self.h * self.d.height())
    }
    /// 画素 1 つが画面で何点か(横)
    pub fn k(&self) -> f32 { self.d.width() / self.w }
}
/// 画像を四角 r に、縦横の比を保って真ん中に映す所(cam_view と同じ)
pub fn fit(r: Rect, img: Vec2) -> Rect { let k = (r.width() / img.x).min(r.height() / img.y); Rect::from_center_size(r.center(), img * k) }
/// 結果の画像の古さ(秒)。今の画面の画像の時刻 − 測った画像の時刻(どちらも cam2 の画像の unix 秒。保存の名前と同じ時計)
pub fn staleness(frame_unix: Option<f64>, t_img: Option<f64>) -> Option<f64> { Some(frame_unix? - t_img?) }
/// 薄くする割合。新しい = 1、STALE_FADE 超 = 0.35、STALE_HIDE 超・分からない = 0(線は描かない)
pub fn fade(age: Option<f64>) -> f32 { match age { Some(a) if a <= STALE_FADE => 1.0, Some(a) if a <= STALE_HIDE => 0.35, _ => 0.0 } }
const CYAN: Color32 = Color32::from_rgb(0, 200, 255); const GREEN: Color32 = Color32::from_rgb(0, 255, 0); const MAGENTA: Color32 = Color32::from_rgb(255, 0, 255);
const RED: Color32 = Color32::from_rgb(255, 40, 40); const YELLOW: Color32 = Color32::from_rgb(255, 255, 0); const AMBER: Color32 = Color32::from_rgb(255, 190, 60);
const ORANGE: Color32 = Color32::from_rgb(255, 140, 0); const LIME: Color32 = Color32::from_rgb(150, 255, 150);
fn f(v: &Value) -> Option<f32> { v.as_f64().map(|x| x as f32) }
fn pt(v: &Value, i: usize) -> Option<(f32, f32)> { Some((f(&v[i])?, f(&v[i + 1])?)) }
fn label(p: &egui::Painter, at: Pos2, s: String, c: Color32, font: &egui::FontId) {
    let g = p.layout_no_wrap(s, font.clone(), c); let b = Rect::from_min_size(at, g.size() + Vec2::splat(4.0)); p.rect_filled(b, 2.0, Color32::from_black_alpha((170.0 * c.a() as f32 / 255.0) as u8)); p.galley(b.min + Vec2::splat(2.0), g, c);
}
/// (T93)右上の文字。少なく、直接に: ①コマと棒のずれ ②いつもの位置と差 ③補正の線と判断 ④古いときだけ古さ。色: 黄 = 測った値、白 = 線、橙 = ずらす、緑 = ずらさない、琥珀 = 注意
pub fn text_lines(v: Option<&Value>, err: &str, age: Option<f64>) -> Vec<(String, Color32)> {
    let mut l = main_lines(v, err, age); if let Some(v) = v { l.extend(trial_lines(v)); } l
}
/// (T100)試し B・試し A の 1 行ずつ。オフ(サーバーが grip・probe を出さない)のときは出さない。閾値と判断に使う距離を直接
pub fn trial_lines(v: &Value) -> Vec<(String, Color32)> {
    let mut l: Vec<(String, Color32)> = vec![]; let g = &v["grip"];
    if g.is_object() {
        let ln = g["line_mm"].as_f64().unwrap_or(-2.5);
        match (g["phase"].as_str().unwrap_or(""), g["d_mm"].as_f64()) {
            ("done", Some(d)) if d <= ln => l.push((format!("つかんだずれ {d:+.1} mm(線 {ln:+.1})→ 内へ {:.1} mm 寄せる", g["applied_mm"].as_f64().unwrap_or(g["plan_mm"].as_f64().unwrap_or(0.0))), ORANGE)),
            ("done", Some(d)) => l.push((format!("つかんだずれ {d:+.1} mm(線 {ln:+.1})→ 線以上 → 寄せない"), LIME)),
            ("done", None) => l.push((format!("つかんだずれ: 測れない({})", g["why"].as_str().unwrap_or("")), AMBER)),
            _ => l.push(("つかんだずれ: 持ち上げ(150 mm)で測る".into(), Color32::WHITE)),
        }
    }
    // (T103)放した後の確かめで、斜めに乗ったコマ(ng のとき)。after = サーバーの最後の判定(30 秒間)。ax = 塊の主軸の角、line_deg = 斜めを見る手の線
    let af = &v["after"];
    if af["result"] == "ng" { if let (Some(ax), Some(ln)) = (af["ax"].as_f64(), af["line_deg"].as_f64()) { if ax.abs() > ln { l.push((format!("{} 手目  斜め {ax:+.0}°(線 ±{ln:.0}°)", af["k"].as_u64().unwrap_or(0)), RED)); } } }
    let p = &v["probe"];
    if p.is_object() {
        let (i, n, dr) = (p["i"].as_u64().unwrap_or(0) + 1, p["n"].as_u64().unwrap_or(0), p["dr_mm"].as_f64().unwrap_or(0.0));
        l.push((match p["phase"].as_str().unwrap_or("") { "hold" => format!("試し A: 奥行き {dr:+.0} mm で止め中({i}/{n})"), "move" => format!("試し A: 奥行き {dr:+.0} mm へ動かし中({i}/{n})"), "back" => "試し A: 元の位置へ戻し中".into(), _ => "試し A: 済み(値は events.csv)".into() }, ORANGE));
    }
    l
}
fn main_lines(v: Option<&Value>, err: &str, age: Option<f64>) -> Vec<(String, Color32)> {
    let mut l: Vec<(String, Color32)> = vec![]; let n1 = |x: f64| format!("{x:+.1}");
    let v = match v { None => { l.push((if err.is_empty() { "重ね描き: 読んでいます…".into() } else { format!("重ね描き: {err}") }, AMBER)); return l; } Some(v) => v };
    let res = &v["res"]; if res.is_null() { l.push((format!("重ね描き: {}", v["why"].as_str().unwrap_or("測っていない")), Color32::from_gray(220))); return l; }
    let k = v["k"].as_u64().unwrap_or(0); let line = v["line_mm"].as_f64(); let base = v["base_mm"].as_f64(); let lat = res["lat"].as_f64();
    if res["ok"] == true {
        if let Some(e) = lat { l.push((format!("{k} 手目  コマと棒のずれ {} mm", n1(e)), YELLOW)); }
        if let (Some(e), Some(b)) = (lat, base) { l.push((format!("いつもの位置 {} mm → 差 {} mm", n1(b), n1(e - b)), YELLOW)); }
        if let Some(t) = res["top"].as_f64() { l.push((format!("口のずれ {t:+.1} mm"), Color32::WHITE)); }
        if let Some(gl) = v["top_goal_mm"].as_f64() {      // (T109)上の口のずれで奥行きを手前へ寄せる手: 目標と判断
            let h = &v["hover"];
            match (h["top"].as_f64(), h["tdr"].as_f64()) {
                (Some(t), Some(d)) => { l.push((format!("口の目標 {gl:+.1} mm: 口 {t:+.1} → 手前へ {:.1} mm 寄せた", -d), ORANGE));
                    if let Some(a) = h["top_after"].as_f64() { l.push((format!("寄せた後の口のずれ {a:+.1} mm"), ORANGE)); } }
                (Some(t), None) if h["phase"] == "done" => l.push((format!("口の目標 {gl:+.1} mm: 口 {t:+.1} は目標の内 → 寄せない"), LIME)),
                _ => l.push((format!("口の目標 {gl:+.1} mm(これより大きいと外寄り。下ろす前に判断)"), Color32::WHITE)),
            }
        }      // (T108)上の口の中心 − 棒の線(傾き固定)。記録だけ(cam_top_k の手、サーバーが出したときだけ)
    } else { l.push((format!("{k} 手目  測れない({})", res["why"].as_str().unwrap_or("")), AMBER)); }
    let h = &v["hover"]; let ph = h["phase"].as_str().unwrap_or("");
    if h["phase"] == "off" || base.is_none() { l.push(("この台座・この手は、画像で補正しない".into(), Color32::from_gray(220))); }
    else if let Some(ln) = line {
        let lt = format!("補正の線 ±{ln:.1} mm");
        let skip = h["skip"] == "grip";      // (T101)試し B で奥行きを寄せた手は、横の補正をしない
        match (ph, h["delta"].as_f64(), h["dt"].as_f64()) {
            (_, Some(d), _) if skip => l.push((format!("{lt}: 差 {}。試し B で奥行きを寄せるので、横はずらさない", n1(d)), Color32::WHITE)),
            (_, Some(d), Some(dt)) => {
                l.push((format!("{lt}: 差 {} は線以上 → 横に {} mm ずらした", n1(d), n1(dt)), ORANGE));
                if let Some(a) = h["after"].as_f64() { l.push((format!("ずらした後の差 {} mm", n1(a)), ORANGE)); } }
            ("done", Some(d), None) => l.push((format!("{lt}: 差 {} は線未満 → ずらさない", n1(d)), LIME)),
            ("done", None, _) => l.push((format!("{lt}: 画像が足りず、判断しなかった"), AMBER)),
            _ => l.push((format!("{lt}(下ろす前に判断)"), Color32::WHITE)),
        }
    }
    if let (Some(db), Some(dl)) = (v["dep_base_mm"].as_f64(), v["dep_line_mm"].as_f64()) { if h["phase"] != "off" && h["skip"] != "grip" {      // (T94)奥行き: 小さいほど外寄り
        if let Some(dp) = res["dep"].as_f64().filter(|_| res["ok"] == true) { l.push((format!("奥行き {} mm(いつも {})", n1(dp), n1(db)), YELLOW)); }
        let lt = format!("奥行きの線 {dl:.1} mm");
        match (ph, h["dep"].as_f64(), h["dr"].as_f64()) {
            (_, Some(d), Some(dr)) => {
                l.push((format!("{lt}: 奥行き {} は線未満(外寄り)→ 内へ {:.1} mm ずらした", n1(d), -dr), ORANGE));
                if let Some(a) = h["dep_after"].as_f64() { l.push((format!("ずらした後の奥行き {} mm", n1(a)), ORANGE)); } }
            ("done", Some(d), None) => l.push((format!("{lt}: 奥行き {} は線以上 → 寄せない", n1(d)), LIME)),
            ("done", None, _) => l.push((format!("{lt}: 画像が足りず、判断しなかった"), AMBER)),
            _ => l.push((format!("{lt}(これより小さいと外寄り。下ろす前に判断)"), Color32::WHITE)),
        }
    } }
    if let Some(a) = age { if a > STALE_FADE { l.push((format!("古い画像({a:.1} 秒前){}", if a > STALE_HIDE { "。線は出さない" } else { "" }), AMBER)); } } else if res["ok"] == true { l.push(("画像の時刻が分からない(線は出さない)".into(), AMBER)); }
    l
}
/// r = 映像の欄、d = 画像を映した所(無ければ映像なし)、v = /v1/cam_ov の答え、err = 読めないときの理由、frame_unix = 今の画面の画像の時刻
pub fn draw(p: &egui::Painter, r: Rect, d: Option<Rect>, cfg: &CamCfg, v: Option<&Value>, err: &str, frame_unix: Option<f64>) {
    let font = egui::FontId::proportional(18.0);
    let age = v.and_then(|v| staleness(frame_unix, v["res"]["t_img"].as_f64())); let a = fade(age); let mut lines = text_lines(v, err, age);
    if let Some(v) = v { let res = &v["res"]; let ov = &res["ov"];
        if !res.is_null() { match d {
            None => lines.push(("cam2 の映像がありません".into(), AMBER)),
            Some(_) if cfg.rotate != 0 => lines.push(("cam2 を回して映しているので、線は出さない".into(), AMBER)),
            Some(d) if a > 0.0 && ov.is_object() => shapes(p, &Map { w: ov["size"][0].as_f64().unwrap_or(1280.0) as f32, h: ov["size"][1].as_f64().unwrap_or(720.0) as f32, flip_h: cfg.flip_h, flip_v: cfg.flip_v, d }, ov, res["lat"].as_f64(), a),
            _ => {}
        } }
    }
    let mut y = r.min.y + 6.0;      // 右上に並べる(左上は台座の案内。下は台座が映る)
    for (s, c) in lines { let g = p.layout_no_wrap(s, font.clone(), c); let b = Rect::from_min_size(egui::pos2(r.max.x - 6.0 - g.size().x - 4.0, y), g.size() + Vec2::splat(4.0)); p.rect_filled(b, 2.0, Color32::from_black_alpha(170)); p.galley(b.min + Vec2::splat(2.0), g, c); y += b.height() + 2.0; }
}
/// 手本(cam_explain の draw)と同じ線と丸。a = 濃さ(0〜1)
fn shapes(p: &egui::Painter, m: &Map, ov: &Value, lat: Option<f64>, a: f32) {
    let c = |x: Color32| x.gamma_multiply(a); let k = m.k().clamp(0.3, 2.0);
    let small = egui::FontId::proportional(14.0);
    if let (Some(cx), Some(w), Some(fy)) = (f(&ov["disc"]["cx"]), f(&ov["disc"]["w"]), f(&ov["disc"]["fy"])) { p.line_segment([m.at(cx - w / 2.0, fy), m.at(cx + w / 2.0, fy)], Stroke::new(2.0_f32, c(CYAN))); }      // 円板の幅(倍率の元)
    if let (Some((x0, y0)), Some((x1, y1))) = (pt(&ov["rod"], 0), pt(&ov["rod"], 2)) {
        let ye = y1 - 120.0; let xe = x0 + (x1 - x0) / (y1 - y0) * (ye - y0);      // 棒の線(先から 120 画素の延長まで)
        p.line_segment([m.at(x0, y0), m.at(xe, ye)], Stroke::new(2.0_f32, c(GREEN))); p.circle_stroke(m.at(x1, y1), 5.0 * k, Stroke::new(2.0_f32, c(GREEN)));
        label(p, m.at(x1, y1) + Vec2::new(-90.0 * k - 40.0, 8.0), "棒".into(), c(GREEN), &small);
    }
    for r in ov["sil"].as_array().into_iter().flatten() { if let (Some(y), Some(l), Some(rr)) = (f(&r[0]), f(&r[1]), f(&r[2])) { for x in [l, rr] { p.circle_filled(m.at(x, y), 1.5, c(MAGENTA)); } } }      // コマの外形(左右の端)
    if let (Some((x0, y0)), Some((x1, y1))) = (pt(&ov["axis"], 0), pt(&ov["axis"], 2)) { p.line_segment([m.at(x0, y0), m.at(x1, y1)], Stroke::new(2.0_f32, c(MAGENTA))); }      // コマの中心線
    if let (Some((xb, yb)), Some((xr, yr))) = (pt(&ov["bc"], 0), pt(&ov["rod_bc"], 0)) {
        p.line_segment([m.at(xr, yr), m.at(xb, yb)], Stroke::new(3.0_f32, c(YELLOW)));      // 横のずれ e(画素)
        p.circle_stroke(m.at(xb, yb), 6.0 * k, Stroke::new(3.0_f32, c(RED)));      // コマの底の中心
        label(p, m.at(xb, yb) + Vec2::new(8.0 * k + 4.0, -8.0), lat.map_or("ずれ".into(), |e| format!("ずれ {e:+.1} mm")), c(YELLOW), &small);
    }
}
#[cfg(test)]
mod tests {
    use super::*;
    fn near(a: Pos2, b: Pos2) { assert!((a - b).length() < 1e-3, "{a:?} != {b:?}"); }
    #[test]
    fn 写し_縮小と真ん中() {
        // 1280×720 を、横 800 × 縦 600 の欄に映す: 幅で決まり 800×450、上下に 75 ずつ空く。欄の左上 (10, 20)
        let d = fit(Rect::from_min_size(egui::pos2(10.0, 20.0), Vec2::new(800.0, 600.0)), Vec2::new(1280.0, 720.0));
        near(d.min, egui::pos2(10.0, 95.0)); near(d.max, egui::pos2(810.0, 545.0));
        let m = Map { w: 1280.0, h: 720.0, flip_h: false, flip_v: false, d };
        near(m.at(0.0, 0.0), d.min); near(m.at(1280.0, 720.0), d.max); near(m.at(640.0, 360.0), d.center());
        near(m.at(820.0, 585.0), egui::pos2(10.0 + 820.0 * 0.625, 95.0 + 585.0 * 0.625));      // 右の台座の円板の見込み(cam_check.GUESS[60])
        assert!((m.k() - 0.625).abs() < 1e-6);
    }
    #[test]
    fn 写し_縦で決まる欄() {
        // 縦長の欄 400×900: 幅で決まり 400×225。拡大(2 倍)も同じ式
        let d = fit(Rect::from_min_size(egui::pos2(0.0, 0.0), Vec2::new(400.0, 900.0)), Vec2::new(1280.0, 720.0)); assert!((d.height() - 225.0).abs() < 1e-3);
        let d2 = fit(Rect::from_min_size(egui::pos2(0.0, 0.0), Vec2::new(3000.0, 1440.0)), Vec2::new(1280.0, 720.0)); assert!((d2.width() - 2560.0).abs() < 1e-3);
        let m = Map { w: 1280.0, h: 720.0, flip_h: false, flip_v: false, d: d2 }; near(m.at(100.0, 50.0), egui::pos2(220.0 + 200.0, 100.0));
    }
    #[test]
    fn 写し_反転() {
        let d = Rect::from_min_size(egui::pos2(0.0, 0.0), Vec2::new(640.0, 360.0));
        let m = Map { w: 1280.0, h: 720.0, flip_h: true, flip_v: false, d }; near(m.at(0.0, 0.0), egui::pos2(640.0, 0.0)); near(m.at(1280.0, 720.0), egui::pos2(0.0, 360.0)); near(m.at(320.0, 100.0), egui::pos2(480.0, 50.0));
        let m = Map { flip_h: false, flip_v: true, ..m }; near(m.at(320.0, 100.0), egui::pos2(160.0, 310.0));
    }
    fn txt(v: &Value, age: Option<f64>) -> Vec<String> { text_lines(Some(v), "", age).into_iter().map(|x| x.0).collect() }
    fn base(hover: Value) -> Value { serde_json::json!({"k": 4, "base_mm": 12.3, "line_mm": 6.0, "hover": hover, "res": {"ok": true, "lat": 19.0, "t_img": 1.0, "ov": {}}}) }
    #[test]
    fn 文字_判断の前() {
        let l = txt(&base(Value::Null), Some(0.2));
        assert_eq!(l, vec!["4 手目  コマと棒のずれ +19.0 mm", "いつもの位置 +12.3 mm → 差 +6.7 mm", "補正の線 ±6.0 mm(下ろす前に判断)"]);
    }
    #[test]
    fn 文字_ずらした() {
        let l = txt(&base(serde_json::json!({"phase": "done", "e": 19.0, "delta": 6.7, "dt": 3.85, "after": 3.1})), Some(0.2));
        assert_eq!(l[2], "補正の線 ±6.0 mm: 差 +6.7 は線以上 → 横に +3.9 mm ずらした"); assert_eq!(l[3], "ずらした後の差 +3.1 mm"); assert_eq!(l.len(), 4);
    }
    #[test]
    fn 文字_ずらさない_使わない_古い() {
        let l = txt(&base(serde_json::json!({"phase": "done", "e": 17.0, "delta": 4.7, "dt": null, "after": null})), Some(1.5));
        assert_eq!(l[2], "補正の線 ±6.0 mm: 差 +4.7 は線未満 → ずらさない"); assert_eq!(l[3], "古い画像(1.5 秒前)");
        let l = txt(&base(serde_json::json!({"phase": "off"})), Some(0.2)); assert_eq!(l[2], "この台座・この手は、画像で補正しない");
        let l = txt(&serde_json::json!({"k": null, "why": "置く間ではない(測っていない)", "res": null}), None); assert_eq!(l, vec!["重ね描き: 置く間ではない(測っていない)"]);
    }
    #[test]
    fn 文字_試しBの手は横と奥行きの補正を出さない() {
        let mut v = base(serde_json::json!({"phase": "done", "e": 19.9, "delta": 7.6, "dt": null, "after": null, "dep": 6.0, "dr": -4.9, "dep_after": null, "skip": "grip"}));
        v["dep_base_mm"] = serde_json::json!(12.0); v["dep_line_mm"] = serde_json::json!(9.0);
        let l = txt(&v, Some(0.2));
        assert_eq!(l[2], "補正の線 ±6.0 mm: 差 +7.6。試し B で奥行きを寄せるので、横はずらさない"); assert!(!l.iter().any(|s| s.starts_with("奥行き")), "{l:?}");
    }
    #[test]
    fn 文字_奥行き() {
        let mut v = base(serde_json::json!({"phase": "done", "e": 17.0, "delta": 4.7, "dt": null, "after": null, "dep": 6.0, "dr": -6.25, "dep_after": 10.5}));
        v["dep_base_mm"] = serde_json::json!(12.0); v["dep_line_mm"] = serde_json::json!(9.0); v["res"]["dep"] = serde_json::json!(7.0);
        let l = txt(&v, Some(0.2));
        assert_eq!(&l[3..], &["奥行き +7.0 mm(いつも +12.0)", "奥行きの線 9.0 mm: 奥行き +6.0 は線未満(外寄り)→ 内へ 6.2 mm ずらした", "ずらした後の奥行き +10.5 mm"]);
        v["hover"] = serde_json::json!({"phase": "m1"}); let l = txt(&v, Some(0.2)); assert_eq!(l[4], "奥行きの線 9.0 mm(これより小さいと外寄り。下ろす前に判断)");
    }
    #[test]
    fn 文字_試しB_試しA() {
        let mut v = base(serde_json::json!({"phase": "done", "e": 17.0, "delta": 4.7, "dt": null, "after": null}));
        assert_eq!(txt(&v, Some(0.2)).len(), 3);      // オフ(grip・probe が無い)なら出さない
        v["grip"] = serde_json::json!({"phase": "done", "d_mm": -4.9, "line_mm": -2.5, "plan_mm": 4.9, "applied_mm": 4.9, "why": ""});
        assert_eq!(txt(&v, Some(0.2)).last().unwrap(), "つかんだずれ -4.9 mm(線 -2.5)→ 内へ 4.9 mm 寄せる");
        v["grip"] = serde_json::json!({"phase": "done", "d_mm": -1.0, "line_mm": -2.5, "plan_mm": 0.0, "applied_mm": null});
        assert_eq!(txt(&v, Some(0.2)).last().unwrap(), "つかんだずれ -1.0 mm(線 -2.5)→ 線以上 → 寄せない");
        v["grip"] = serde_json::json!({"phase": "done", "d_mm": null, "line_mm": -2.5, "why": "コマの色の塊が無い"});
        assert_eq!(txt(&v, Some(0.2)).last().unwrap(), "つかんだずれ: 測れない(コマの色の塊が無い)");
        v["probe"] = serde_json::json!({"phase": "hold", "i": 1, "n": 4, "dr_mm": -3.0});
        assert_eq!(txt(&v, Some(0.2)).last().unwrap(), "試し A: 奥行き -3 mm で止め中(2/4)");
        let w = serde_json::json!({"k": 4, "why": "置く間ではない(測っていない)", "res": null, "grip": {"phase": "done", "d_mm": -6.2, "line_mm": -2.5, "plan_mm": 6.2}});      // 置く間の前(運ぶ間)でも出す
        assert_eq!(txt(&w, None), vec!["重ね描き: 置く間ではない(測っていない)", "つかんだずれ -6.2 mm(線 -2.5)→ 内へ 6.2 mm 寄せる"]);
    }
    #[test]
    fn 文字_斜めに乗った() {
        let mut v = serde_json::json!({"k": 1, "why": "置く間ではない(測っていない)", "res": null, "after": {"k": 7, "result": "ng", "why": "斜め +70°", "ax": 70.4, "line_deg": 25.0}});
        assert_eq!(txt(&v, None).last().unwrap(), "7 手目  斜め +70°(線 ±25°)");
        v["after"]["ax"] = serde_json::json!(-31.6); assert_eq!(txt(&v, None).last().unwrap(), "7 手目  斜め -32°(線 ±25°)");
        v["after"]["result"] = serde_json::json!("ok"); v["after"]["ax"] = serde_json::json!(-3.0); assert_eq!(txt(&v, None).len(), 1);      // ok・ax が線以内・対象外(line_deg が null)は出さない
        v["after"] = serde_json::json!({"k": 3, "result": "ng", "why": "高さ -12 mm", "ax": 50.0, "line_deg": null}); assert_eq!(txt(&v, None).len(), 1);
        v["after"] = serde_json::Value::Null; assert_eq!(txt(&v, None).len(), 1);
    }
    #[test]
    fn 文字_口の目標で寄せた() {      // (T109)
        let mut v = base(serde_json::json!({"phase": "done", "top": 14.2, "tdr": -4.93, "top_after": 10.9})); v["k"] = serde_json::json!(7); v["top_goal_mm"] = serde_json::json!(10.5);
        let l = txt(&v, Some(0.2)); assert!(l.iter().any(|s| s == "口の目標 +10.5 mm: 口 +14.2 → 手前へ 4.9 mm 寄せた"), "{l:?}"); assert!(l.iter().any(|s| s == "寄せた後の口のずれ +10.9 mm"), "{l:?}");
        let mut v = base(serde_json::json!({"phase": "done", "top": 10.7, "tdr": null})); v["k"] = serde_json::json!(7); v["top_goal_mm"] = serde_json::json!(10.5);
        assert!(txt(&v, Some(0.2)).iter().any(|s| s == "口の目標 +10.5 mm: 口 +10.7 は目標の内 → 寄せない"));
    }
    #[test]
    fn 文字_口のずれ() {      // (T108)res.top があるときだけ、いつもの位置の次に白で 1 行
        let mut v = base(Value::Null); v["k"] = serde_json::json!(7); v["base_mm"] = serde_json::json!(22.6); v["res"]["top"] = serde_json::json!(15.26);
        let l = text_lines(Some(&v), "", Some(0.2)); assert_eq!(l[2], ("口のずれ +15.3 mm".to_string(), Color32::WHITE)); assert_eq!(l.len(), 4);
        v["res"]["top"] = Value::Null; assert!(!txt(&v, Some(0.2)).iter().any(|s| s.starts_with("口のずれ")));
    }
    #[test]
    fn 古さと薄さ() {
        assert_eq!(staleness(Some(100.5), Some(100.2)).map(|x| (x * 1e6).round() / 1e6), Some(0.3)); assert_eq!(staleness(None, Some(1.0)), None); assert_eq!(staleness(Some(1.0), None), None);
        assert_eq!(fade(Some(0.3)), 1.0); assert_eq!(fade(Some(1.0)), 1.0); assert_eq!(fade(Some(1.5)), 0.35); assert_eq!(fade(Some(3.5)), 0.0); assert_eq!(fade(None), 0.0);
    }
}
