use std::vec;

use crate::traits::node_traits::*;

use three_d::*;

pub struct SpinningMesh {
    _cpu_model: CpuModel,
    model: Model<PhysicalMaterial>,

    translation: Mat4,
    rotation: Mat4,
    scale: Mat4,
    is_dirty: bool,
}

impl SpinningMesh {
    pub async fn new(obj_path: &str, context: &Context) -> Self {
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
            _cpu_model: cpu_model,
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

impl Node for SpinningMesh {
    fn get_children(&self) -> Vec<Box<dyn Node>> {
        vec![]
    }
}

impl HasRender for SpinningMesh {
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
impl HasPhysics for SpinningMesh {
    fn update_physics(&mut self, dt: f32) -> bool {
        let r = Mat4::from_angle_y(radians(dt * 0.5)) * self.rotation;
        self.set_rotation_mat(r);
        self.is_dirty = true;
        true
    }
}