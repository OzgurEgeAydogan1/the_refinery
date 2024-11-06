pub mod node_traits;
pub mod world_node;

    // cfg_if::cfg_if! {
    //     if #[cfg(target_arch = "wasm32")] {
    //         std::panic::set_hook(Box::new(console_error_panic_hook::hook));
    //         console_log::init_with_level(log::Level::Warn).expect("Couldn't initialize logger");
    //     } else {
    //         env_logger::init();
    //     }
    // }
    // // \todo Make CSS / web stuff changeable
    // #[cfg(target_arch = "wasm32")]
    // {
    //     // Winit prevents sizing with CSS, so we have to set
    //     // the size manually when on web.
    //     use winit::dpi::PhysicalSize;
    //     let _ = window.request_inner_size(PhysicalSize::new(450, 400));
        
    //     use winit::platform::web::WindowExtWebSys;
    //     web_sys::window()
    //         .and_then(|win| win.document())
    //         .and_then(|doc| {
    //             let dst = doc.get_element_by_id("wasm-example")?;
    //             let canvas = web_sys::Element::from(window.canvas()?);
    //             dst.append_child(&canvas).ok()?;
    //             Some(())
    //         })
    //         .expect("Couldn't append canvas to document body.");
    // }