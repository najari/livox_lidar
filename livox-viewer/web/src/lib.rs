//! Browser build of the Livox Mid-360 viewer.
//!
//! The same point ring, GPU renderer (WebGL2 here), LVX2 reader and simulated scene as the
//! desktop viewer. A browser cannot open UDP sockets, so live data comes from the
//! `livox-web` bridge (src/bin/livox-web.rs), which receives the lidar's UDP packets and
//! forwards them unchanged over a WebSocket; decoding happens here, in wasm.
//!
//! Sources: in-browser simulated lidar, LVX2 file (open, drop, or from the bridge's file
//! list), and live lidar through the bridge.

#[cfg(target_arch = "wasm32")]
mod app;
#[cfg(target_arch = "wasm32")]
mod net;

#[cfg(target_arch = "wasm32")]
mod entry {
    use wasm_bindgen::prelude::*;

    #[wasm_bindgen(start)]
    pub fn start() {
        eframe::WebLogger::init(log::LevelFilter::Info).ok();
        let web_options = eframe::WebOptions { depth_buffer: 24, ..Default::default() };
        wasm_bindgen_futures::spawn_local(async {
            let document = web_sys::window().unwrap().document().unwrap();
            let canvas = document.get_element_by_id("viewer").expect("canvas #viewer").dyn_into::<web_sys::HtmlCanvasElement>().unwrap();
            let result = eframe::WebRunner::new()
                .start(canvas, web_options, Box::new(|cc| Ok(Box::new(crate::app::WebApp::new(cc)))))
                .await;
            let msg = document.get_element_by_id("loading");
            match result {
                Ok(()) => {
                    if let Some(m) = msg {
                        m.remove();
                    }
                }
                Err(e) => {
                    if let Some(m) = msg {
                        m.set_inner_html(&format!("뷰어를 시작하지 못했습니다 (WebGL2 필요): {e:?}"));
                    }
                }
            }
        });
    }
}
