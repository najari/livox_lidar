//! Browser I/O for the app: WebSocket to the bridge, fetch, and the file picker.
//! Results land in `Rc<RefCell<..>>` slots that the app polls once per frame.

use std::cell::RefCell;
use std::collections::VecDeque;
use std::rc::Rc;

use eframe::egui;
use wasm_bindgen::prelude::*;
use wasm_bindgen::JsCast;
use web_sys::{BinaryType, CloseEvent, Event, HtmlInputElement, MessageEvent, WebSocket};

pub type Slot<T> = Rc<RefCell<Option<T>>>;

pub fn slot<T>() -> Slot<T> {
    Rc::new(RefCell::new(None))
}

pub enum WsEvent {
    Open,
    Binary(Vec<u8>),
    Text(String),
    Closed(String),
}

pub struct Ws {
    ws: WebSocket,
    pub inbox: Rc<RefCell<VecDeque<WsEvent>>>,
    _on_open: Closure<dyn FnMut(Event)>,
    _on_msg: Closure<dyn FnMut(MessageEvent)>,
    _on_close: Closure<dyn FnMut(CloseEvent)>,
}

impl Ws {
    pub fn connect(url: &str, ctx: &egui::Context) -> Result<Self, String> {
        let ws = WebSocket::new(url).map_err(|e| format!("{url}: {e:?}"))?;
        ws.set_binary_type(BinaryType::Arraybuffer);
        let inbox: Rc<RefCell<VecDeque<WsEvent>>> = Default::default();
        let (q, c) = (inbox.clone(), ctx.clone());
        let on_open = Closure::<dyn FnMut(Event)>::new(move |_| {
            q.borrow_mut().push_back(WsEvent::Open);
            c.request_repaint();
        });
        let (q, c) = (inbox.clone(), ctx.clone());
        let on_msg = Closure::<dyn FnMut(MessageEvent)>::new(move |e: MessageEvent| {
            let data = e.data();
            if let Ok(buf) = data.dyn_into::<js_sys::ArrayBuffer>() {
                q.borrow_mut().push_back(WsEvent::Binary(js_sys::Uint8Array::new(&buf).to_vec()));
            } else if let Some(s) = e.data().as_string() {
                q.borrow_mut().push_back(WsEvent::Text(s));
            }
            c.request_repaint();
        });
        let (q, c) = (inbox.clone(), ctx.clone());
        let on_close = Closure::<dyn FnMut(CloseEvent)>::new(move |e: CloseEvent| {
            let why = if e.reason().is_empty() { format!("코드 {}", e.code()) } else { e.reason() };
            q.borrow_mut().push_back(WsEvent::Closed(why));
            c.request_repaint();
        });
        ws.set_onopen(Some(on_open.as_ref().unchecked_ref()));
        ws.set_onmessage(Some(on_msg.as_ref().unchecked_ref()));
        ws.set_onclose(Some(on_close.as_ref().unchecked_ref()));
        Ok(Self { ws, inbox, _on_open: on_open, _on_msg: on_msg, _on_close: on_close })
    }

    pub fn drain(&self) -> Vec<WsEvent> {
        self.inbox.borrow_mut().drain(..).collect()
    }
}

impl Drop for Ws {
    fn drop(&mut self) {
        self.ws.set_onopen(None);
        self.ws.set_onmessage(None);
        self.ws.set_onclose(None);
        let _ = self.ws.close();
    }
}

async fn fetch_raw(url: &str) -> Result<web_sys::Response, String> {
    let window = web_sys::window().ok_or("no window")?;
    let resp = wasm_bindgen_futures::JsFuture::from(window.fetch_with_str(url)).await.map_err(|e| format!("{url}: {e:?}"))?;
    let resp: web_sys::Response = resp.dyn_into().map_err(|_| "응답 형식 오류".to_string())?;
    if !resp.ok() {
        return Err(format!("{url}: HTTP {}", resp.status()));
    }
    Ok(resp)
}

async fn array_buffer(p: js_sys::Promise) -> Result<Vec<u8>, String> {
    let buf = wasm_bindgen_futures::JsFuture::from(p).await.map_err(|e| format!("{e:?}"))?;
    Ok(js_sys::Uint8Array::new(&buf).to_vec())
}

/// GET a file; (name, bytes) land in `out`, the same slot the file picker fills.
pub fn fetch_file(url: String, name: String, ctx: egui::Context, out: Slot<Result<(String, Vec<u8>), String>>) {
    wasm_bindgen_futures::spawn_local(async move {
        let r = async {
            let resp = fetch_raw(&url).await?;
            array_buffer(resp.array_buffer().map_err(|e| format!("{e:?}"))?).await
        }
        .await;
        *out.borrow_mut() = Some(r.map(|b| (name, b)));
        ctx.request_repaint();
    });
}

/// GET a URL as text into `out`.
pub fn fetch_text(url: String, ctx: egui::Context, out: Slot<Result<String, String>>) {
    wasm_bindgen_futures::spawn_local(async move {
        let r = async {
            let resp = fetch_raw(&url).await?;
            let t = wasm_bindgen_futures::JsFuture::from(resp.text().map_err(|e| format!("{e:?}"))?).await.map_err(|e| format!("{e:?}"))?;
            t.as_string().ok_or_else(|| "텍스트가 아닙니다".to_string())
        }
        .await;
        *out.borrow_mut() = Some(r);
        ctx.request_repaint();
    });
}

/// Show the browser's file picker; the chosen file's (name, bytes) land in `out`.
/// Must run shortly after a click (browsers require a user gesture).
pub fn pick_file(accept: &str, ctx: egui::Context, out: Slot<Result<(String, Vec<u8>), String>>) {
    let Some(doc) = web_sys::window().and_then(|w| w.document()) else { return };
    let Ok(input) = doc.create_element("input").map(|e| e.unchecked_into::<HtmlInputElement>()) else { return };
    input.set_type("file");
    input.set_accept(accept);
    let inp = input.clone();
    let on_change = Closure::once_into_js(move |_e: Event| {
        let Some(file) = inp.files().and_then(|f| f.get(0)) else { return };
        let name = file.name();
        wasm_bindgen_futures::spawn_local(async move {
            let r = array_buffer(file.array_buffer()).await.map(|b| (name, b));
            *out.borrow_mut() = Some(r);
            ctx.request_repaint();
        });
    });
    input.set_onchange(Some(on_change.unchecked_ref()));
    input.click();
}

/// The page's own host ("127.0.0.1:8080"), if it was served over http(s).
pub fn page_host() -> Option<String> {
    let loc = web_sys::window()?.location();
    let proto = loc.protocol().ok()?;
    (proto == "http:" || proto == "https:").then(|| loc.host().ok()).flatten().filter(|h| !h.is_empty())
}

/// Value of `?key=` in the page URL.
pub fn query_param(key: &str) -> Option<String> {
    let search = web_sys::window()?.location().search().ok()?;
    let params = web_sys::UrlSearchParams::new_with_str(&search).ok()?;
    params.get(key)
}
