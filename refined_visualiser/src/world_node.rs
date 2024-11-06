use crate::node_traits::*;

use std::rc::Rc;
use std::cell::RefCell;

pub trait World {
    fn handle_events(&mut self) -> bool;

    fn update_physics(&mut self, dt: f32);

    fn add_node<N: Node + 'static>(&mut self, node: N) -> WorldBuilder<N, Self>
        where Self: Sized;

    fn add_physics_node<T: PhysicsNode + 'static>(&mut self, node: Rc<RefCell<T>>);
}

pub trait WorldWithRendering {
    fn add_render_node<T: RenderNode + 'static>(&mut self, node: Rc<RefCell<T>>);

    fn render(&mut self);
}

pub struct RenderWorld {
    all_nodes: Vec<Rc<RefCell<dyn Node>>>,
    render_capables: Vec<Rc<RefCell<dyn RenderNode>>>,
    physics_capables: Vec<Rc<RefCell<dyn PhysicsNode>>>,
}

pub struct WorldBuilder<'a, N: Node + 'static, W: World> {
    world: &'a mut W,
    node: Rc<RefCell<N>>
}

impl<'a, N: PhysicsNode + 'static, W: World> WorldBuilder<'a, N, W> {
    pub fn has_physics(&mut self) -> &Self {
        self.world.add_physics_node(self.node.clone());
        self
    }
}

impl<'a, N: RenderNode + 'static, W: World + WorldWithRendering> WorldBuilder<'a, N, W> {
    pub fn has_rendering(&mut self) -> &Self {
        self.world.add_render_node(self.node.clone());
        self
    }
}

impl RenderWorld {
    pub fn new() -> Self {
        Self {
            all_nodes: Vec::new(),
            render_capables: Vec::new(),
            physics_capables: Vec::new(),
        }
    }
}

impl World for RenderWorld {
    fn handle_events(&mut self) -> bool {
        todo!()
    }

    fn update_physics(&mut self, _dt: f32) {
        todo!()
    }

    fn add_node<N: Node + 'static>(&mut self, node: N) -> WorldBuilder<N, Self> {
        let rc_node = Rc::new(RefCell::new(node));
        self.all_nodes.push(rc_node.clone());
        WorldBuilder {
            world: self,
            node: rc_node,
        }
    }

    fn add_physics_node<T: PhysicsNode + 'static>(&mut self, node: Rc<RefCell<T>>) {
        self.physics_capables.push(node);
    }
}

impl WorldWithRendering for RenderWorld {
    fn add_render_node<T: RenderNode + 'static>(&mut self, node: Rc<RefCell<T>>) {
        self.render_capables.push(node);
    }

    fn render(&mut self) {
        todo!()
    }
}