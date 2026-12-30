//! 設定。common.toml(全 PC 共通)を読み、local.toml(この PC だけ)で上書きする
use std::path::PathBuf;
#[derive(Clone, Debug, PartialEq)]
pub struct CamCfg { pub id: String, pub name: String, pub kind: String, pub address: String, pub flip_h: bool, pub flip_v: bool, pub rotate: i64 }
pub const KINDS: [(&str, &str); 5] = [("mock", "模擬の映像"), ("webcam", "Web カメラ"), ("spresense_wifi", "Spresense(Wi-Fi)"), ("spresense_usb", "Spresense(USB)"), ("off", "使わない")];
/// so101_kit のフォルダ。exe は so101_kit/app/ にある
pub fn kit_dir() -> PathBuf {
    if let Some(d) = std::env::var_os("SO101_KIT") { return d.into(); }
    std::env::current_exe().ok().and_then(|p| p.parent()?.parent().map(|d| d.to_path_buf())).unwrap_or_else(|| ".".into())
}
fn read(name: &str) -> Result<toml::Table, String> {
    let p = kit_dir().join("config").join(name);
    match std::fs::read_to_string(&p) { Ok(s) => s.parse::<toml::Table>().map_err(|e| format!("{name} が読めません: {e}")), Err(_) if name == "local.toml" => Ok(Default::default()), Err(e) => Err(format!("{} が開けません: {e}", p.display())) }
}
pub fn cameras() -> (Vec<CamCfg>, String) {
    let mut err = String::new();
    let mut get = |n: &str| read(n).unwrap_or_else(|e| { err = e; Default::default() });
    let (c, l) = (get("common.toml"), get("local.toml"));
    let s = |t: &toml::Table, k: &str, d: &str| t.get(k).and_then(|v| v.as_str()).unwrap_or(d).to_string();
    let b = |t: &toml::Table, k: &str| t.get(k).and_then(|v| v.as_bool()).unwrap_or(false);
    let v = c.get("cameras").and_then(|v| v.as_array()).map(|a| a.iter().filter_map(|x| x.as_table()).map(|t| {
        let id = s(t, "id", "cam"); let o = l.get("cameras").and_then(|x| x.get(&id)).and_then(|x| x.as_table()).cloned().unwrap_or_default();
        CamCfg { name: s(t, "name", &id), kind: s(&o, "kind", &s(t, "kind", "off")), address: s(&o, "address", ""), flip_h: b(t, "flip_h"), flip_v: b(t, "flip_v"), rotate: t.get("rotate").and_then(|v| v.as_integer()).unwrap_or(0), id }
    }).collect()).unwrap_or_default();
    (v, err)
}
/// この PC のカメラの設定を local.toml に書く(ほかの項目は残す)
pub fn save_local(cams: &[CamCfg]) -> Result<(), String> {
    let mut l = read("local.toml")?; let mut m = toml::Table::new();
    for c in cams { let mut t = toml::Table::new(); t.insert("kind".into(), c.kind.clone().into()); t.insert("address".into(), c.address.clone().into()); m.insert(c.id.clone(), t.into()); }
    l.insert("cameras".into(), m.into());
    std::fs::write(kit_dir().join("config").join("local.toml"), format!("# この PC だけの設定。別の PC へは写さない\n{l}")).map_err(|e| format!("設定を書けません: {e}"))
}
