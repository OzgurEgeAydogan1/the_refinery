use three_d::*;

use crate::traits::node_traits::*;

pub struct MeshNode {
    cpu_model: Option<CpuModel>,
    model: Option<Model<PhysicalMaterial>>,
    translation: Mat4,
    rotation: Mat4,
    scale: Mat4,
    is_dirty: bool,
}

impl Default for MeshNode {
    fn default() -> Self {
        Self {
            cpu_model: None,
            model: None,
            translation: Mat4::identity(),
            rotation: Mat4::identity(),
            scale: Mat4::identity(),
            is_dirty: false,
        }
    }
}

impl MeshNode {
    pub async fn from_model(obj_path: &str, context: &Context, scale: f32) -> Self {
        let mut node: MeshNode = MeshNode::default();
        node.load_mesh(obj_path, context).await;
        node.set_scale(scale);
        node
    }

    pub async fn load_mesh(&mut self, obj_path: &str, context: &Context) {
        match three_d_asset::io::load_async(&[obj_path]).await {
            Ok(mut loaded) => {
                let mut cpu_model: CpuModel = loaded.deserialize(".obj").unwrap();
                cpu_model
                    .geometries
                    .iter_mut()
                    .for_each(|g| g.compute_normals());
                let model = Model::<PhysicalMaterial>::new(&context, &cpu_model).unwrap();
                self.cpu_model = Some(cpu_model);
                self.model = Some(model);
                self.is_dirty = true;
            }
            Err(err) => {
                print!("Couldn't load {obj_path}: {err}");
                return;
            }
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

impl Node for MeshNode {
    fn get_children(&self) -> Vec<Box<dyn Node>> {
        vec![]
    }
}

impl HasRender for MeshNode {
    fn prepare_new_frame(&mut self) -> bool {
        if self.is_dirty {
            if let Some(model) = &mut self.model {
                model.iter_mut().for_each(|m| {
                    m.set_transformation(self.translation * self.rotation * self.scale);
                    m.material.render_states.cull = Cull::Back;
                });
            }
        }
        self.is_dirty
    }

    fn render(
            &mut self,
            target: &three_d::RenderTarget,
            camera: &three_d::Camera,
            lights: &[&dyn three_d::Light]
        )
    {
        self.is_dirty = false;
        if let Some(model) = &self.model {
            target.render(camera, model.into_iter(), lights);
        }
    }
}