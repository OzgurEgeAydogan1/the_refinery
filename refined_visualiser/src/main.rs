use refined_visualiser::run;


#[cfg(target_arch="wasm32")]
use wasm_bindgen::prelude::*;

#[cfg_attr(target_arch="wasm32", wasm_bindgen(start))]
async fn wrap_run() {
    run().await;
}

fn main() {
    // Can't wrap run directly since we can't use pollster inside wasm
    pollster::block_on(wrap_run());
}