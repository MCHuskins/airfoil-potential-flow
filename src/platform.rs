//! Opening and saving files, on the desktop and in a browser.

/// Text files picked by the user arrive here as (name, contents).
pub type Picked = std::sync::mpsc::Receiver<Result<(String, String), String>>;

#[cfg(not(target_arch = "wasm32"))]
mod imp {
    use super::Picked;

    /// Asks where to save, then writes the file. Returns a message for the user.
    pub fn save(name: &str, data: &[u8]) -> Option<String> {
        let p = rfd::FileDialog::new().set_file_name(name).save_file()?;
        Some(match std::fs::write(&p, data) {
            Ok(()) => format!("Saved {}", p.display()),
            Err(e) => format!("Could not save: {e}"),
        })
    }

    pub fn pick_text(_ctx: &eframe::egui::Context) -> Option<Picked> {
        let p = rfd::FileDialog::new()
            .add_filter("Airfoil points", &["txt", "dat", "csv"])
            .add_filter("All files", &["*"])
            .pick_file()?;
        let (tx, rx) = std::sync::mpsc::channel();
        let name = p.file_name().map_or("airfoil".into(), |s| s.to_string_lossy().to_string());
        let _ = tx.send(std::fs::read_to_string(&p).map(|t| (name, t)).map_err(|e| e.to_string()));
        Some(rx)
    }
}

#[cfg(target_arch = "wasm32")]
mod imp {
    use super::Picked;
    use wasm_bindgen::{JsCast, JsValue, prelude::Closure};

    fn element<T: JsCast>(tag: &str) -> Result<T, JsValue> {
        let doc = web_sys::window().and_then(|w| w.document()).ok_or("no page")?;
        Ok(doc.create_element(tag)?.dyn_into::<T>().map_err(|_| "wrong element")?)
    }

    fn download(name: &str, data: &[u8]) -> Result<(), JsValue> {
        let parts = js_sys::Array::of1(&js_sys::Uint8Array::from(data));
        let url = web_sys::Url::create_object_url_with_blob(&web_sys::Blob::new_with_u8_array_sequence(&parts)?)?;
        let a: web_sys::HtmlAnchorElement = element("a")?;
        a.set_href(&url);
        a.set_download(name);
        a.click();
        // Freed later, so the browser has time to start the download.
        let free = Closure::once_into_js(move || drop(web_sys::Url::revoke_object_url(&url)));
        web_sys::window().ok_or("no page")?
            .set_timeout_with_callback_and_timeout_and_arguments_0(free.unchecked_ref(), 10_000)?;
        Ok(())
    }

    /// Downloads the file. Returns a message for the user.
    pub fn save(name: &str, data: &[u8]) -> Option<String> {
        Some(match download(name, data) {
            Ok(()) => format!("Downloaded {name}"),
            Err(e) => format!("Could not download {name}: {e:?}"),
        })
    }

    pub fn pick_text(ctx: &eframe::egui::Context) -> Option<Picked> {
        let (tx, rx) = std::sync::mpsc::channel();
        let input: web_sys::HtmlInputElement = element("input").ok()?;
        input.set_type("file");
        input.set_accept(".txt,.dat,.csv");
        let (from, ctx) = (input.clone(), ctx.clone());
        let on_change = Closure::once_into_js(move || {
            let Some(file) = from.files().and_then(|f| f.get(0)) else { return };
            wasm_bindgen_futures::spawn_local(async move {
                let text = wasm_bindgen_futures::JsFuture::from(file.text()).await;
                let _ = tx.send(text.map(|t| (file.name(), t.as_string().unwrap_or_default())).map_err(|e| format!("{e:?}")));
                ctx.request_repaint();
            });
        });
        input.set_onchange(Some(on_change.unchecked_ref()));
        input.click();
        Some(rx)
    }
}

pub use imp::*;
