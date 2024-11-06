use three_d::{RenderTarget, Camera, Light};

pub trait Node {}

pub trait HasEvents {
    fn event() -> bool;
}

pub trait HasRender3d {
    /// We are preparing to render a new frame
    /// This function should update internal state
    /// If the node requires re-drawing this should return true, otherwise false
    fn prepare_new_frame(&mut self) -> bool;

    /// Called when we are ready to actually render the node
    fn render(
        &mut self,
        target: &RenderTarget,
        camera: &Camera,
        lights: &[&dyn Light]
    );
}

pub trait HasPhysics {
    /// Updates the physics simulation for this node
    /// Returns true if the model's internal physical state changed
    fn update_physics(&mut self, dt: f32) -> bool;
}

pub trait RenderNode: Node + HasRender3d {}
impl <T: Node + HasRender3d> RenderNode for T {}
pub trait PhysicsNode: Node + HasPhysics {}
impl <T: Node + HasPhysics> PhysicsNode for T {}