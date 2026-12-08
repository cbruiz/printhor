//! Bindings to `js/glue.js` (browser APIs not covered by stable web-sys) and small helpers.

use wasm_bindgen::prelude::*;

#[wasm_bindgen(module = "/js/glue.js")]
extern "C" {
    #[wasm_bindgen(catch)]
    async fn fetch_text(url: &str) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(catch, js_name = fetch_bytes)]
    async fn fetch_bytes_js(url: &str) -> Result<JsValue, JsValue>;
    pub fn supports_folder_access() -> bool;
    #[wasm_bindgen(catch)]
    async fn write_to_folder(file_name: &str, bytes: &js_sys::Uint8Array) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(js_name = download)]
    fn download_js(file_name: &str, bytes: &js_sys::Uint8Array, mime: &str);
    #[wasm_bindgen(catch)]
    async fn read_input_file(input: &web_sys::HtmlInputElement) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(catch)]
    async fn read_input_files(input: &web_sys::HtmlInputElement) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(catch)]
    async fn copy_text(text: &str) -> Result<JsValue, JsValue>;
    fn register_service_worker(on_update: &Closure<dyn Fn()>) -> bool;
    pub fn apply_update();
    fn watch_install(on_available: &Closure<dyn Fn(bool)>);
    #[wasm_bindgen(catch)]
    async fn prompt_install() -> Result<JsValue, JsValue>;
    pub fn is_standalone() -> bool;
    #[wasm_bindgen(catch)]
    async fn persist_storage() -> Result<JsValue, JsValue>;
    fn watch_online(on_change: &Closure<dyn Fn(bool)>) -> bool;
    pub fn current_hash() -> String;
    fn watch_hash(on_change: &Closure<dyn Fn(String)>);
    pub fn set_hash(hash: &str);
    #[wasm_bindgen(js_name = scroll_to)]
    fn scroll_to_js(ids: &str, focus: bool, smooth: bool);
    fn watch_sections(on_change: &Closure<dyn Fn(String)>) -> js_sys::Function;
    pub fn capture_pointer(element: &web_sys::Element, pointer_id: i32);
    pub fn local_flag(key: &str, fallback: bool) -> bool;
    pub fn set_local_flag(key: &str, value: bool);
    pub fn is_narrow() -> bool;
    /// The page runs on a phone (see `glue.js`): the phone layout
    pub fn is_phone() -> bool;
    fn watch_swipe(on_swipe: &Closure<dyn Fn(i32)>);
    /// A number kept in the browser (NaN when there is none)
    pub fn local_number(key: &str) -> f64;
    /// Keeps a number in the browser (NaN forgets it)
    pub fn set_local_number(key: &str, value: f64);
    /// The pixels of a CSS length variable of the page
    pub fn root_px(name: &str) -> f64;
    pub fn set_language(code: &str);
    pub fn browser_languages() -> String;
    /// The operating system of the browser: `windows`, `macos` or `linux`
    pub fn host_os() -> String;
    pub fn has_text_selection() -> bool;
    /// Keeps the element the user touched in place while the page updates (see `glue.js`)
    pub fn keep_interactions_in_place();
    fn watch_wheel(element: &web_sys::Element, on_wheel: &Closure<dyn Fn(f64, bool)>);
    fn watch_size(element: &web_sys::Element, on_size: &Closure<dyn Fn(f64, f64)>);
    #[wasm_bindgen(catch, js_name = helper_request)]
    async fn helper_request_js(url: &str, method: &str, token: &str, body: Option<String>) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(catch, js_name = helper_upload)]
    async fn helper_upload_js(url: &str, token: &str, bytes: &[u8]) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(catch, js_name = helper_bytes)]
    async fn helper_bytes_js(url: &str, token: &str) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(js_name = helper_stream)]
    fn helper_stream_js(
        url: &str,
        token: &str,
        on_events: &Closure<dyn Fn(js_sys::Array)>,
        on_end: &Closure<dyn Fn(JsValue)>,
    ) -> js_sys::Function;
    /// Keeps a scrolling box at its end while lines are added (unless the user scrolled up in it)
    pub fn follow_tail(element: &web_sys::Element);
    /// `location.origin`
    pub fn page_origin() -> String;
    /// The page is served from this computer (the dev server)
    pub fn page_is_local() -> bool;
    /// Chrome's Local Network Access permission of this page ("" without one)
    pub async fn local_network_permission() -> JsValue;
    pub fn serial_supported() -> bool;
    pub fn usb_supported() -> bool;
    #[wasm_bindgen(catch, js_name = serial_pick)]
    async fn serial_pick_js(vendor_id: u32, product_id: u32) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(js_name = serial_remembered)]
    async fn serial_remembered_js() -> JsValue;
    #[wasm_bindgen(js_name = serial_reuse)]
    async fn serial_reuse_js() -> JsValue;
    #[wasm_bindgen(catch, js_name = serial_open)]
    async fn serial_open_js(
        baud: u32,
        on_line: &Closure<dyn Fn(String)>,
        on_close: &Closure<dyn Fn(JsValue)>,
    ) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(catch, js_name = serial_command)]
    async fn serial_command_js(text: &str, timeout_ms: u32) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(js_name = serial_close)]
    async fn serial_close_js();
    #[wasm_bindgen(catch, js_name = serial_urgent)]
    async fn serial_urgent_js(text: &str) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(catch, js_name = serial_sync)]
    async fn serial_sync_js(quiet_ms: u32, timeout_ms: u32) -> Result<JsValue, JsValue>;
    #[wasm_bindgen(catch, js_name = usb_reboot_bootsel)]
    async fn usb_reboot_bootsel_js(vendor_id: u32, product_id: u32) -> Result<JsValue, JsValue>;
}

fn message(error: JsValue) -> String {
    error
        .dyn_ref::<js_sys::Error>()
        .map(|e| String::from(e.message()))
        .or_else(|| error.as_string())
        .unwrap_or_else(|| format!("{error:?}"))
}

pub async fn fetch(url: &str) -> Result<String, String> {
    fetch_text(url).await.map(|v| v.as_string().unwrap_or_default()).map_err(message)
}

/// The bytes of a file (of this site, or of another one that allows it)
pub async fn fetch_bytes(url: &str) -> Result<Vec<u8>, String> {
    let value = fetch_bytes_js(url).await.map_err(message)?;
    Ok(js_sys::Uint8Array::new(&value).to_vec())
}

/// What writing into a folder found
pub struct FolderWrite {
    pub folder: String,
    /// A file of the same name was there (overwritten)
    pub replaced: bool,
    /// Other firmware images at the root (`.bin`, `.CUR`, `.uf2`...)
    pub others: Vec<String>,
}

/// Writes a file into a folder the user picks. `Ok(None)` if the user cancelled
pub async fn write_file_to_folder(file_name: &str, bytes: &[u8]) -> Result<Option<FolderWrite>, String> {
    // A copy in the JS heap: the wasm memory may grow (and detach a view) while the picker is open
    let array = js_sys::Uint8Array::from(bytes);
    match write_to_folder(file_name, &array).await {
        Ok(result) => {
            let get = |key: &str| js_sys::Reflect::get(&result, &key.into()).ok();
            Ok(Some(FolderWrite {
                folder: get("folder").and_then(|v| v.as_string()).unwrap_or_default(),
                replaced: get("replaced").and_then(|v| v.as_bool()).unwrap_or(false),
                others: get("others")
                    .map(|v| js_sys::Array::from(&v).iter().filter_map(|n| n.as_string()).collect())
                    .unwrap_or_default(),
            }))
        }
        Err(error) => {
            let is_abort = js_sys::Reflect::get(&error, &"name".into())
                .ok()
                .and_then(|n| n.as_string())
                .is_some_and(|n| n == "AbortError");
            if is_abort { Ok(None) } else { Err(message(error)) }
        }
    }
}

pub fn download(file_name: &str, bytes: &[u8], mime: &str) {
    download_js(file_name, &js_sys::Uint8Array::from(bytes), mime);
}

pub fn download_text(file_name: &str, text: &str) {
    download(file_name, text.as_bytes(), "text/plain;charset=utf-8");
}

/// The first file of a file input: (name, bytes)
pub async fn read_file(input: &web_sys::HtmlInputElement) -> Result<Option<(String, Vec<u8>)>, String> {
    let value = read_input_file(input).await.map_err(message)?;
    if value.is_null() || value.is_undefined() {
        return Ok(None);
    }
    let name = js_sys::Reflect::get(&value, &"name".into()).ok().and_then(|n| n.as_string()).unwrap_or_default();
    let bytes = js_sys::Reflect::get(&value, &"bytes".into()).map_err(message)?;
    Ok(Some((name, js_sys::Uint8Array::new(&bytes).to_vec())))
}

/// Every file of a file input: (name, bytes)
pub async fn read_files(input: &web_sys::HtmlInputElement) -> Result<Vec<(String, Vec<u8>)>, String> {
    let value = read_input_files(input).await.map_err(message)?;
    let files = js_sys::Array::from(&value);
    let mut out = Vec::new();
    for file in files.iter() {
        let name = js_sys::Reflect::get(&file, &"name".into()).ok().and_then(|n| n.as_string()).unwrap_or_default();
        let bytes = js_sys::Reflect::get(&file, &"bytes".into()).map_err(message)?;
        out.push((name, js_sys::Uint8Array::new(&bytes).to_vec()));
    }
    Ok(out)
}

pub async fn copy(text: &str) -> Result<(), String> {
    copy_text(text).await.map(|_| ()).map_err(message)
}

pub fn on_service_worker_update(callback: impl Fn() + 'static) -> bool {
    let closure = Closure::<dyn Fn()>::new(callback);
    let registered = register_service_worker(&closure);
    closure.forget();
    registered
}

pub fn on_install_available(callback: impl Fn(bool) + 'static) {
    let closure = Closure::<dyn Fn(bool)>::new(callback);
    watch_install(&closure);
    closure.forget();
}

pub async fn install() -> bool {
    prompt_install().await.ok().and_then(|v| v.as_bool()).unwrap_or(false)
}

pub async fn persist() -> bool {
    persist_storage().await.ok().and_then(|v| v.as_bool()).unwrap_or(false)
}

/// Calls back on connectivity changes; returns the current state
pub fn on_online_change(callback: impl Fn(bool) + 'static) -> bool {
    let closure = Closure::<dyn Fn(bool)>::new(callback);
    let online = watch_online(&closure);
    closure.forget();
    online
}

/// Calls back with the new hash on every `hashchange`
pub fn on_hash_change(callback: impl Fn(String) + 'static) {
    let closure = Closure::<dyn Fn(String)>::new(callback);
    watch_hash(&closure);
    closure.forget();
}

/// Scrolls the main scroller to the first existing element among `ids` (the top if empty)
pub fn scroll_to(ids: &[String], focus: bool, smooth: bool) {
    scroll_to_js(&ids.join(" "), focus, smooth);
}

/// Calls back with the id of the section at the top of the scroller; returns a function that
/// re-evaluates it (after a page change)
pub fn on_section_change(callback: impl Fn(String) + 'static) -> js_sys::Function {
    let closure = Closure::<dyn Fn(String)>::new(callback);
    let refresh = watch_sections(&closure);
    closure.forget();
    refresh
}

/// Phones: calls back with +1 (the next tab) or -1 (the previous one) when the app is swiped
/// sideways; the panes follow the finger meanwhile (see `watch_swipe` in `glue.js`)
pub fn on_swipe(callback: impl Fn(i32) + 'static) {
    let closure = Closure::<dyn Fn(i32)>::new(callback);
    watch_swipe(&closure);
    closure.forget();
}

/// Calls back with the size (CSS pixels) of `element`, now and whenever it changes
pub fn on_resize(element: &web_sys::Element, callback: impl Fn(f64, f64) + 'static) {
    let closure = Closure::<dyn Fn(f64, f64)>::new(callback);
    watch_size(element, &closure);
    closure.forget();
}

/// Calls back with the vertical wheel delta (pixels) and whether it is a trackpad pinch (Ctrl), on
/// the schematic drawing inside `element`; the page does not scroll meanwhile
pub fn on_wheel(element: &web_sys::Element, callback: impl Fn(f64, bool) + 'static) {
    let closure = Closure::<dyn Fn(f64, bool)>::new(callback);
    watch_wheel(element, &closure);
    closure.forget();
}

/// An answer of the local helper
pub struct HelperReply {
    pub status: u16,
    pub body: String,
}

/// A request to the local helper; `Err` when it cannot be reached
pub async fn helper_request(url: &str, method: &str, token: &str, body: Option<String>) -> Result<HelperReply, String> {
    let value = helper_request_js(url, method, token, body).await.map_err(message)?;
    let status = js_sys::Reflect::get(&value, &"status".into()).ok().and_then(|v| v.as_f64()).unwrap_or(0.0) as u16;
    let body = js_sys::Reflect::get(&value, &"body".into()).ok().and_then(|v| v.as_string()).unwrap_or_default();
    Ok(HelperReply { status, body })
}

/// Sends bytes to the local helper (`POST`, `application/octet-stream`)
pub async fn helper_upload(url: &str, token: &str, bytes: &[u8]) -> Result<HelperReply, String> {
    let value = helper_upload_js(url, token, bytes).await.map_err(message)?;
    let status = js_sys::Reflect::get(&value, &"status".into()).ok().and_then(|v| v.as_f64()).unwrap_or(0.0) as u16;
    let body = js_sys::Reflect::get(&value, &"body".into()).ok().and_then(|v| v.as_string()).unwrap_or_default();
    Ok(HelperReply { status, body })
}

pub async fn helper_bytes(url: &str, token: &str) -> Result<Vec<u8>, String> {
    let value = helper_bytes_js(url, token).await.map_err(message)?;
    Ok(js_sys::Uint8Array::new(&value).to_vec())
}

/// Follows a server-sent event stream of the helper: `on_events` gets the (event, data) pairs of
/// each chunk, `on_end` the end (`None`) or an error. Returns a function that stops it
pub fn helper_stream(
    url: &str,
    token: &str,
    on_events: impl Fn(Vec<(String, String)>) + 'static,
    on_end: impl Fn(Option<String>) + 'static,
) -> js_sys::Function {
    let events = Closure::<dyn Fn(js_sys::Array)>::new(move |array: js_sys::Array| {
        let pairs = array
            .iter()
            .filter_map(|pair| {
                let pair = pair.dyn_into::<js_sys::Array>().ok()?;
                Some((pair.get(0).as_string()?, pair.get(1).as_string()?))
            })
            .collect();
        on_events(pairs);
    });
    let end = Closure::<dyn Fn(JsValue)>::new(move |error: JsValue| on_end(error.as_string()));
    let stop = helper_stream_js(url, token, &events, &end);
    // They live as long as the stream (a few per session)
    events.forget();
    end.forget();
    stop
}

/// Why a browser picker returned nothing: the user closed it (no error to show)
fn cancelled(error: &JsValue) -> bool {
    js_sys::Reflect::get(error, &"name".into())
        .ok()
        .and_then(|n| n.as_string())
        .is_some_and(|n| n == "NotFoundError" || n == "AbortError")
}

/// Asks the user for a serial port (only the given USB device when `usb` is set). `Ok(None)` when
/// the user closed the picker; else the port's description
pub async fn serial_pick(usb: Option<(u16, u16)>) -> Result<Option<String>, String> {
    let (vendor, product) = usb.map(|(v, p)| (v as u32, p as u32)).unwrap_or((0, 0));
    match serial_pick_js(vendor, product).await {
        Ok(description) => Ok(description.as_string()),
        Err(error) if cancelled(&error) => Ok(None),
        Err(error) => Err(message(error)),
    }
}

/// The port of the last connection, when the browser still lets this page use it and it is
/// plugged in: its description
pub async fn serial_remembered() -> Option<String> {
    serial_remembered_js().await.as_string()
}

/// Chooses the port of the last connection without asking (see [serial_remembered]): its
/// description, `None` when the user has to pick one
pub async fn serial_reuse() -> Option<String> {
    serial_reuse_js().await.as_string()
}

/// Opens the chosen port: `on_line` gets every line received, `on_close` the end (`None`, or why)
pub async fn serial_open(baud: u32, on_line: impl Fn(String) + 'static, on_close: impl Fn(Option<String>) + 'static) -> Result<(), String> {
    let line = Closure::<dyn Fn(String)>::new(on_line);
    let close = Closure::<dyn Fn(JsValue)>::new(move |error: JsValue| on_close(error.as_string()));
    let result = serial_open_js(baud, &line, &close).await.map(|_| ()).map_err(message);
    // They live as long as the connection (one per connect)
    line.forget();
    close.forget();
    result
}

/// Sends a command and waits for its `ok`: the lines of the reply
pub async fn serial_command(text: &str, timeout_ms: u32) -> Result<Vec<String>, String> {
    let lines = serial_command_js(text, timeout_ms).await.map_err(message)?;
    Ok(js_sys::Array::from(&lines).iter().filter_map(|l| l.as_string()).collect())
}

/// Waits `ms` milliseconds (the polls of Verify and adjust)
pub async fn sleep(ms: i32) {
    let promise = js_sys::Promise::new(&mut |resolve, _| {
        if let Some(window) = web_sys::window() {
            let _ = window.set_timeout_with_callback_and_timeout_and_arguments_0(&resolve, ms);
        }
    });
    let _ = wasm_bindgen_futures::JsFuture::from(promise).await;
}

/// Writes a line at once, past the queue of commands (they fail with "stopped")
pub async fn serial_urgent(text: &str) -> Result<(), String> {
    serial_urgent_js(text).await.map(|_| ()).map_err(message)
}

/// Realigns the replies after [serial_urgent]: waits until the board is quiet for `quiet_ms` (its
/// late replies are not taken as replies of later commands), `timeout_ms` at most
pub async fn serial_sync(quiet_ms: u32, timeout_ms: u32) -> Result<(), String> {
    serial_sync_js(quiet_ms, timeout_ms).await.map(|_| ()).map_err(message)
}

pub async fn serial_close() {
    serial_close_js().await;
}

/// Reboots a running printhor (RP2040) in BOOTSEL mode over WebUSB. `Ok(false)`: the user closed
/// the picker
pub async fn usb_reboot_bootsel(vendor_id: u16, product_id: u16) -> Result<bool, String> {
    match usb_reboot_bootsel_js(vendor_id as u32, product_id as u32).await {
        Ok(_) => Ok(true),
        Err(error) if cancelled(&error) => Ok(false),
        Err(error) => Err(message(error)),
    }
}
