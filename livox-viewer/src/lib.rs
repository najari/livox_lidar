//! Livox Mid-360 viewer: protocol, device control, sources, recording. The GUI lives in `gui`.
//! The web build (`web/`) reuses protocol, cloud, lvx2 (reading), sim::Scene and the renderer;
//! sockets, threads and file dialogs stay native.

pub mod cloud;
pub mod config;
pub mod deskew;
pub mod device;
pub mod export;
pub mod ground;
pub mod gui;
pub mod lvx2;
pub mod protocol;
#[cfg(not(target_arch = "wasm32"))]
pub mod rosbag;
pub mod sim;
#[cfg(not(target_arch = "wasm32"))]
pub mod source;
pub mod wire;
