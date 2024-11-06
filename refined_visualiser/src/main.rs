use lazy_static::lazy_static;
use refined_visualiser::world_node::{RenderWorld, World};
use refined_visualiser::spinning_mesh::SpinningMesh;
use three_d::*;
use std::path::Path;

#[cfg(target_arch="wasm32")]
use wasm_bindgen::prelude::*;

#[cfg_attr(target_arch="wasm32", wasm_bindgen(start))]
async fn wrap_run() {
    run_three().await;
}

fn package_relative_path(relative_path: &str) -> String {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let full_path = root.join(relative_path);
    full_path.to_string_lossy().into_owned()
}

async fn run_three() {
    cfg_if::cfg_if! {
        if #[cfg(target_arch = "wasm32")] {
            std::panic::set_hook(Box::new(console_error_panic_hook::hook));
            console_log::init_with_level(log::Level::Warn).expect("Couldn't initialize logger");
        } else {
            env_logger::init();
        }
    }
     // // \todo Make CSS / web stuff changeable
    #[cfg(target_arch = "wasm32")]
    {
        // Winit prevents sizing with CSS, so we have to set
        // the size manually when on web.
        use winit::dpi::PhysicalSize;
        let _ = window.request_inner_size(PhysicalSize::new(450, 400));
        
        use winit::platform::web::WindowExtWebSys;
        web_sys::window()
            .and_then(|win| win.document())
            .and_then(|doc| {
                let dst = doc.get_element_by_id("wasm-example")?;
                let canvas = web_sys::Element::from(window.canvas()?);
                dst.append_child(&canvas).ok()?;
                Some(())
            })
            .expect("Couldn't append canvas to document body.");
    }

    let mut world: RenderWorld = RenderWorld::new();
    let file_path = package_relative_path("meshes/test_mesh.obj");
    world.add_node(SpinningMesh::new(&file_path, world.context()).await).has_physics().has_rendering();
    let mut customised_model = SpinningMesh::new(&file_path, world.context()).await;
    customised_model.set_translation(Vector3::new(1., 0.5, 0.));
    customised_model.set_rotation_mat(Mat4::from_angle_y(degrees(-90.)) * Mat4::from_angle_x(degrees(-90.)));
    world.add_node(customised_model).has_physics().has_rendering();

    world.run_loop();
}

fn main() {
    // Can't wrap run directly since we can't use pollster inside wasm
    pollster::block_on(run_three())
}