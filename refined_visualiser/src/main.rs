use refined_visualiser::run;

use three_d::*;
use std::time::Instant;
use std::path::Path;

#[cfg(target_arch="wasm32")]
use wasm_bindgen::prelude::*;

#[cfg_attr(target_arch="wasm32", wasm_bindgen(start))]
async fn wrap_run() {
    run().await;
}

fn package_relative_path(relative_path: &str) -> String {
    let root = Path::new(env!("CARGO_MANIFEST_DIR"));
    let full_path = root.join(relative_path);
    full_path.to_string_lossy().into_owned()
}

async fn run_three() {
    let window = Window::new(WindowSettings {
        title: "Rotating 3D Model".to_string(),
        ..Default::default()
    }).unwrap();
    let context = window.gl();

    let file_path = package_relative_path("meshes/test_mesh.obj");
    let mut loaded = if let Ok(loaded) =
        three_d_asset::io::load_async(&[file_path]).await
    {
        loaded
    }
    else {
        panic!("Couldn't load meshes/test_mesh.obj");
    };
    let mut cpu_model: CpuModel = loaded.deserialize(".obj").unwrap();
    cpu_model
        .geometries
        .iter_mut()
        .for_each(|g| g.compute_normals());
    let mut model = Model::<PhysicalMaterial>::new(&context, &cpu_model).unwrap();
    let mut camera = Camera::new_perspective(
        window.viewport(),
        vec3(0.0, 2.0, 5.0),
        vec3(0.0, 0.0, 0.0),
        vec3(0.0, 1.0, 0.0),
        degrees(45.),
        0.1,
        100.0
    );
    
    let directional_light = DirectionalLight::new(
        &context,
        4.0,
        Srgba::WHITE,
        &vec3(0.0, -1.0, 0.0)
    );

    let mut control = FlyControl::new(0.01);

    let start = Instant::now();
    let scale = Mat4::from_scale(0.001);
    window.render_loop(move |mut frame_input| {
        let elapsed = start.elapsed().as_secs_f32();
        let mut redraw = frame_input.first_frame;
        redraw |= camera.set_viewport(frame_input.viewport);
        redraw |= control.handle_events(&mut camera, &mut frame_input.events);

        let rotation = Mat4::from_angle_y(radians(elapsed * 0.5));
        model.iter_mut().for_each(|m| {
            m.set_transformation(scale * rotation);
            m.material.render_states.cull = Cull::Back;
        });
        redraw = true;

        if redraw {
            frame_input
                .screen()
                .clear(ClearState::color_and_depth(0.1, 0.2, 0.3, 1.0, 1.0))
                .render(&camera, model.into_iter(), &[&directional_light]);
        }

        FrameOutput {
            swap_buffers: redraw,
            ..Default::default()
        }
    });
}

fn main() {
    // Can't wrap run directly since we can't use pollster inside wasm
    pollster::block_on(run_three())
}