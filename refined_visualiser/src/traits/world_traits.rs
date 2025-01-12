use three_d::*;

use super::node_traits::*;

use std::cell::RefCell;
use std::rc::Rc;

pub trait World {
    fn update_physics(&mut self, dt: f32);

    fn add_node<N: Node + 'static>(&mut self, node: N) -> WorldBuilder<N, Self>
    where
        Self: Sized;

    fn add_physics_node<T: PhysicsNode + 'static>(&mut self, node: Rc<RefCell<T>>);

    fn run_loop(self);
}

pub trait WorldWithRendering {
    fn handle_events(&mut self, events: &mut [Event]) -> bool;

    fn add_render_node<T: RenderNode + 'static>(&mut self, node: Rc<RefCell<T>>);

    fn render(&mut self, frame_input: FrameInput) -> FrameOutput;
}

pub struct WorldBuilder<'constructor, N: Node + 'static, W: World> {
    pub(crate) world: &'constructor mut W,
    pub(crate) node: Rc<RefCell<N>>,
}

impl<'constructor, N: PhysicsNode + 'static, W: World> WorldBuilder<'constructor, N, W> {
    pub fn has_physics(&mut self) -> &mut Self {
        self.world.add_physics_node(self.node.clone());
        self
    }
}

impl<'constructor, N: RenderNode + 'static, W: World + WorldWithRendering>
    WorldBuilder<'constructor, N, W>
{
    pub fn has_rendering(&mut self) -> &mut Self {
        self.world.add_render_node(self.node.clone());
        self
    }
}
