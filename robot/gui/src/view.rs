//! 腕の 3D 表示。形と関節の値は assets/arm.json(tools/export_dyn.py が URDF から作る)。面を奥から順に塗る
use eframe::egui::{self, Color32, Pos2, Vec2};
use serde::Deserialize;
use std::collections::HashMap;
#[derive(Deserialize)]
struct J { name: String, parent: String, child: String, xyz: [f32; 3], rot: [f32; 9], axis: Option<[f32; 3]> }
#[derive(Deserialize)]
struct Part { link: String, motor: bool, tri: Vec<f32> }
#[derive(Deserialize)]
struct Data { joints: Vec<J>, parts: Vec<Part> }
type V = [f32; 3];
#[derive(Clone, Copy)]
pub struct T { r: [f32; 9], p: V }
fn mul(a: &[f32; 9], b: &[f32; 9]) -> [f32; 9] { let mut o = [0.0; 9]; for i in 0..3 { for j in 0..3 { o[i * 3 + j] = (0..3).map(|k| a[i * 3 + k] * b[k * 3 + j]).sum(); } } o }
fn rot(a: &[f32; 9], v: V) -> V { [0, 1, 2].map(|i| a[i * 3] * v[0] + a[i * 3 + 1] * v[1] + a[i * 3 + 2] * v[2]) }
fn add(a: V, b: V) -> V { [a[0] + b[0], a[1] + b[1], a[2] + b[2]] }
fn sub(a: V, b: V) -> V { [a[0] - b[0], a[1] - b[1], a[2] - b[2]] }
fn cross(a: V, b: V) -> V { [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]] }
fn axis_rot(a: V, t: f32) -> [f32; 9] { let n = (a[0] * a[0] + a[1] * a[1] + a[2] * a[2]).sqrt(); let [x, y, z] = a.map(|v| v / n); let (s, c) = t.sin_cos(); let k = 1.0 - c; [c + x * x * k, x * y * k - z * s, x * z * k + y * s, y * x * k + z * s, c + y * y * k, y * z * k - x * s, z * x * k - y * s, z * y * k + x * s, c + z * z * k] }
impl T { fn ap(&self, v: V) -> V { add(rot(&self.r, v), self.p) } }
pub struct View { d: Data, pub yaw: f32, pub pitch: f32, pub zoom: f32 }
const NAMES: [&str; 6] = ["shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll", "gripper"];
impl View {
    pub fn new() -> Self { View { d: serde_json::from_str(include_str!("../assets/arm.json")).expect("arm.json"), yaw: 0.25, pitch: 0.5, zoom: 1.3 } }
    pub fn links(&self, deg: &[f32; 6]) -> HashMap<&str, T> {
        let mut m: HashMap<&str, T> = HashMap::new(); m.insert("base_link", T { r: [1., 0., 0., 0., 1., 0., 0., 0., 1.], p: [0.0; 3] });
        for j in &self.d.joints {
            let p = *m.get(j.parent.as_str()).unwrap_or(&T { r: [1., 0., 0., 0., 1., 0., 0., 0., 1.], p: [0.0; 3] }); let mut r = mul(&p.r, &j.rot);
            if let (Some(a), Some(i)) = (j.axis, NAMES.iter().position(|n| *n == j.name)) { r = mul(&r, &axis_rot(a, deg[i].to_radians())); }
            m.insert(&j.child, T { r, p: p.ap(j.xyz) });
        }
        m
    }
    /// arms = (角度, 色, 濃さ)。戻り値は、腕ごとの手(gripper_link)の位置[m]
    pub fn show(&mut self, ui: &mut egui::Ui, size: Vec2, arms: &[([f32; 6], Color32, u8)]) -> Vec<V> {
        let (rect, resp) = ui.allocate_exact_size(size, egui::Sense::click_and_drag()); let p = ui.painter_at(rect);
        if resp.dragged() { let d = resp.drag_delta(); self.yaw -= d.x * 0.01; self.pitch = (self.pitch + d.y * 0.01).clamp(-0.2, 1.5); }
        if resp.hovered() { let w = ui.input(|i| i.raw_scroll_delta.y); if w != 0.0 { self.zoom = (self.zoom * (1.0 + w * 0.001)).clamp(0.4, 4.0); } }
        p.rect_filled(rect, 4.0, Color32::from_rgb(238, 241, 244));
        let (sy, cy) = self.yaw.sin_cos(); let (sp, cp) = self.pitch.sin_cos(); let f = rect.height().min(rect.width()) * 1.5 * self.zoom;
        // 目は (cos yaw, sin yaw) の側から、腕の前(0.15, 0, 0.12)を見る。戻り値は 画面の点 と 奥行き
        let proj = |v: V| -> (Pos2, f32) { let [x, y, z] = [v[0] - 0.15, v[1], v[2] - 0.12]; let right = -sy * x + cy * y; let fwd = cy * x + sy * y; let up = z * cp - fwd * sp; let dist = 0.9 - (fwd * cp + z * sp); (Pos2::new(rect.center().x + right * f / dist.max(0.1), rect.center().y - up * f / dist.max(0.1)), dist) };
        for k in -4..=6 { let a = k as f32 * 0.1; for (u, v) in [([a, -0.4, 0.0], [a, 0.4, 0.0]), ([-0.4, a - 0.1, 0.0], [0.6, a - 0.1, 0.0])] { if (u[1] as f32).abs() <= 0.41 { p.line_segment([proj(u).0, proj(v).0], egui::Stroke::new(1.0, Color32::from_gray(214))); } } }
        let mut tri: Vec<(f32, [Pos2; 3], Color32)> = vec![]; let mut tips = vec![];
        for (deg, col, alpha) in arms {
            let l = self.links(deg); tips.push(l.get("gripper_link").map_or([0.0; 3], |t| t.p));
            for part in &self.d.parts {
                let Some(t) = l.get(part.link.as_str()) else { continue };
                for c in part.tri.chunks_exact(9) {
                    let v = [t.ap([c[0], c[1], c[2]]), t.ap([c[3], c[4], c[5]]), t.ap([c[6], c[7], c[8]])]; let n = cross(sub(v[1], v[0]), sub(v[2], v[0])); let len = (n[0] * n[0] + n[1] * n[1] + n[2] * n[2]).sqrt(); if len < 1e-9 { continue }
                    let sh = 0.55 + 0.45 * ((n[0] * 0.4 + n[1] * 0.3 + n[2] * 0.85) / len).abs(); let b = if part.motor { 0.45 } else { 1.0 }; let g = |x: u8| (x as f32 * sh * b) as u8;
                    let q = v.map(proj); tri.push((q[0].1 + q[1].1 + q[2].1, q.map(|x| x.0), Color32::from_rgba_unmultiplied(g(col.r()), g(col.g()), g(col.b()), *alpha)));
                }
            }
        }
        tri.sort_by(|a, b| b.0.total_cmp(&a.0));
        for a in [-60.0f32, 0.0, 60.0] { let (s, c) = a.to_radians().sin_cos(); let (x, y) = (0.0388353 + 0.28 * c, 0.28 * s); p.line_segment([proj([x, y, 0.0]).0, proj([x, y, ROD_H]).0], egui::Stroke::new(3.0, Color32::from_rgb(150, 110, 60))); p.text(proj([x, y, ROD_H]).0, egui::Align2::CENTER_BOTTOM, format!("{a:.0}°"), egui::FontId::proportional(13.0), Color32::DARK_GRAY); }
        let mut m = egui::Mesh::default(); for (_, q, c) in &tri { let n = m.vertices.len() as u32; for x in q { m.colored_vertex(*x, *c); } m.add_triangle(n, n + 1, n + 2); }
        p.add(egui::Shape::mesh(m)); tips
    }
}
const ROD_H: f32 = 0.14;      // 台座 15 mm + 棒 125 mm
#[cfg(test)]
mod tests {
    /// Python(server/compare.py の links)と同じ位置になるか。値は tools/check_view.py が作る
    #[test]
    fn same_as_python() {
        let v = super::View::new(); let c: Vec<(Vec<f32>, [f32; 3], [f32; 3])> = serde_json::from_str(include_str!("../assets/check.json")).unwrap(); let mut worst = 0f32;
        for (q, g, j) in &c { let l = v.links(&[q[0], q[1], q[2], q[3], q[4], q[5]]); for (n, e) in [("gripper_link", g), ("moving_jaw_so101_v1_link", j)] { let p = l[n].ap([0.02, -0.03, 0.05]); for k in 0..3 { worst = worst.max((p[k] - e[k]).abs()); } } }
        println!("最大の差 {:.4} mm({} 姿勢)", worst * 1e3, c.len()); assert!(worst < 1e-4);
    }
}
