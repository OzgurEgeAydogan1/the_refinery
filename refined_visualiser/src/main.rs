use refined_visualiser::node_traits::{HasPhysics, HasRender3d, Node};

use three_d::*;
use std::time::Instant;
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

struct SimpleMeshExample {
    cpu_model: CpuModel,
    model: Model<PhysicalMaterial>,

    translation: Mat4,
    rotation: Mat4,
    scale: Mat4,
    is_dirty: bool,
}

impl SimpleMeshExample {
    async fn new(obj_path: &str, context: &Context) -> Self {
        let mut loaded = if let Ok(loaded) =
            three_d_asset::io::load_async(&[obj_path]).await
        {
            loaded
        }
        else {
            panic!("Couldn't load '{obj_path}'");
        };
        let mut cpu_model: CpuModel = loaded.deserialize(".obj").unwrap();
        cpu_model
            .geometries
            .iter_mut()
            .for_each(|g| g.compute_normals());
        let model = Model::<PhysicalMaterial>::new(&context, &cpu_model).unwrap();
        let translation: Mat4 = Mat4::identity();
        let rotation: Mat4 = Mat4::identity();
        let scale: Mat4 = Mat4::from_scale(0.001);
        Self {
            cpu_model,
            model,
            translation,
            rotation,
            scale,
            is_dirty: true,
        }
    }

    pub fn set_translation(&mut self, v: Vector3<f32>) {
        self.translation = Mat4::from_translation(v);
        self.is_dirty = true;
    }

    /// Rendering z axis is positive towards the camera
    /// y axis is positive up
    /// x axis is positive left
    pub fn set_rotation_mat(&mut self, mat: Mat4) {
        self.rotation = mat;
        self.is_dirty = true;
    }

    pub fn set_scale(&mut self, scale: f32) {
        self.scale = Mat4::from_scale(scale);
        self.is_dirty = true;
    }
}

impl Node for SimpleMeshExample {}
impl HasRender3d for SimpleMeshExample {
    fn prepare_new_frame(&mut self) -> bool {
        if self.is_dirty {
            self.model.iter_mut().for_each(|m| {
                m.set_transformation(self.translation * self.rotation * self.scale);
                m.material.render_states.cull = Cull::Back;
            });
        }
        self.is_dirty
    }

    fn render(
            &mut self,
            target: &RenderTarget,
            camera: &Camera,
            lights: &[&dyn Light]
        )
    {
        self.is_dirty = false;
        target.render(camera, self.model.into_iter(), lights);
    }
}
impl HasPhysics for SimpleMeshExample {
    fn update_physics(&mut self, dt: f32) -> bool {
        let r = Mat4::from_angle_y(radians(dt * 0.5)) * self.rotation;
        self.set_rotation_mat(r);
        self.is_dirty = true;
        true
    }
}

async fn run_three() {
    let window = Window::new(WindowSettings {
        title: "Rotating 3D Model".to_string(),
        ..Default::default()
    }).unwrap();
    let context = window.gl();

    let file_path = package_relative_path("meshes/test_mesh.obj");
    let mut model = SimpleMeshExample::new(&file_path, &context).await;
    let mut model2 = SimpleMeshExample::new(&file_path, &context).await;
    model2.set_translation(Vector3::new(1., 0., 0.5));
    model.set_rotation_mat(Mat4::from_angle_x(degrees(-90.)));
    model2.set_rotation_mat(Mat4::from_angle_y(degrees(-90.)) * Mat4::from_angle_x(degrees(-90.)));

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
        2.0,
        Srgba::WHITE,
        &vec3(-0.2, -1.0, -0.2).normalize()
    );

    let mut control = FlyControl::new(0.01);

    let mut last = Instant::now();
    window.render_loop(move |mut frame_input| {
        let now = Instant::now();
        let dt = (now - last).as_secs_f32();
        last = now;
        model.update_physics(dt);
        model2.update_physics(2.*dt);

        let mut redraw = frame_input.first_frame;
        redraw |= camera.set_viewport(frame_input.viewport);
        redraw |= control.handle_events(&mut camera, &mut frame_input.events);
        redraw |= model.prepare_new_frame();
        redraw |= model2.prepare_new_frame();

        if redraw {
            frame_input
                .screen()
                .clear(ClearState::color_and_depth(0.1, 0.2, 0.3, 1.0, 1.0));
            let lights: &[&dyn Light] = &[&directional_light];
            model.render(&frame_input.screen(), &camera, lights);
            model2.render(&frame_input.screen(), &camera, lights);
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