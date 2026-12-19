//! Settings stored next to the executable's project (config.json). Missing or broken
//! files fall back to defaults; unknown or mistyped fields fall back per field.

use std::net::Ipv4Addr;
use std::path::{Path, PathBuf};

use serde::{Deserialize, Serialize};

#[derive(Debug, Clone, PartialEq, Serialize, Deserialize)]
pub struct Config {
    pub lidar_ip: Ipv4Addr,
    pub host_ip: Ipv4Addr,
    pub window_s: f32,
    /// reflectivity | distance | height | single
    pub color_mode: String,
    pub point_size: f32,
    pub hide_tagged: bool,
    pub grid_z: f32,
    pub record_dir: String,
    pub last_open_dir: String,
    /// lvx2 | mcap
    pub record_format: String,
    /// F3: turn points by the IMU orientation (live sources only).
    pub deskew: bool,
    /// F1: move points by the lidar's install attitude (when deskew is off).
    pub apply_install: bool,
    /// F2: Livox scan pattern table for the simulator (livox_laser_simulation mid360.csv).
    pub sim_pattern_csv: String,
    /// F3 test motion: the simulated lidar turns about Z at this rate (deg/s).
    pub sim_rotate_dps: f32,
    /// SLAM test motion: the simulated lidar moves along "circle,R,V" | "line,A,V" | "" (still).
    pub sim_move: String,
    /// F6: /livox/lidar in MCAP as pointcloud2 | custom (livox_ros_driver2 CustomMsg).
    pub mcap_points: String,
    /// F5: ground points off | dim | hide.
    pub ground_mode: String,
}

impl Default for Config {
    fn default() -> Self {
        Self {
            lidar_ip: Ipv4Addr::new(192, 168, 1, 3),
            host_ip: Ipv4Addr::new(192, 168, 1, 5),
            window_s: 1.0,
            color_mode: "reflectivity".into(),
            point_size: 2.0,
            hide_tagged: false,
            grid_z: 0.0,
            record_dir: String::new(),
            last_open_dir: String::new(),
            record_format: "lvx2".into(),
            deskew: false,
            apply_install: false,
            sim_pattern_csv: String::new(),
            sim_rotate_dps: 0.0,
            sim_move: String::new(),
            mcap_points: "pointcloud2".into(),
            ground_mode: "off".into(),
        }
    }
}

pub fn default_path() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("config.json")
}

impl Config {
    #[cfg(not(target_arch = "wasm32"))]
    pub fn points_format(&self) -> crate::rosbag::PointsFormat {
        if self.mcap_points == "custom" { crate::rosbag::PointsFormat::LivoxCustom } else { crate::rosbag::PointsFormat::PointCloud2 }
    }

    pub fn load(path: &Path) -> Self {
        let Ok(text) = std::fs::read_to_string(path) else { return Self::default() };
        let Ok(serde_json::Value::Object(map)) = serde_json::from_str::<serde_json::Value>(&text) else {
            return Self::default();
        };
        // Start from defaults and take each field that parses on its own.
        let mut base = serde_json::to_value(Self::default()).unwrap();
        let obj = base.as_object_mut().unwrap();
        for (k, v) in map {
            if let Some(slot) = obj.get_mut(&k) {
                let old = slot.clone();
                *slot = v;
                if serde_json::from_value::<Config>(serde_json::Value::Object(obj.clone())).is_err() {
                    *obj.get_mut(&k).unwrap() = old;
                }
            }
        }
        serde_json::from_value(base).unwrap_or_default()
    }

    pub fn save(&self, path: &Path) -> std::io::Result<()> {
        let tmp = path.with_extension("json.tmp");
        std::fs::write(&tmp, serde_json::to_string_pretty(self).unwrap())?;
        std::fs::rename(tmp, path)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn defaults_and_per_field_fallback() {
        let dir = std::env::temp_dir().join(format!("lv-cfg-{}", std::process::id()));
        std::fs::create_dir_all(&dir).unwrap();
        let p = dir.join("config.json");
        let _ = std::fs::remove_file(&p);
        assert_eq!(Config::load(&p), Config::default());
        std::fs::write(&p, "{not json").unwrap();
        assert_eq!(Config::load(&p), Config::default());
        std::fs::write(&p, r#"{"window_s": 3, "lidar_ip": "10.0.0.2", "unknown": 1, "point_size": "x"}"#).unwrap();
        let c = Config::load(&p);
        assert_eq!((c.window_s, c.lidar_ip, c.point_size), (3.0, Ipv4Addr::new(10, 0, 0, 2), 2.0));
        let mut c2 = c.clone();
        c2.host_ip = Ipv4Addr::new(10, 0, 0, 5);
        c2.save(&p).unwrap();
        assert_eq!(Config::load(&p), c2);
    }
}
