//! egui front end.

#[cfg(not(target_arch = "wasm32"))]
pub mod app;
pub mod camera;
pub mod render;
