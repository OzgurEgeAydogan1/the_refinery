use crate::traits::world_traits::*;

use crate::traits::node_traits::*;

use std::cell::RefCell;
use std::rc::Rc;

pub struct PhysicsWorld {
    all_nodes: Vec<Rc<RefCell<dyn Node>>>,
    physics_capables: Vec<Rc<RefCell<dyn PhysicsNode>>>,
    timestep: f32,
}

impl PhysicsWorld {
    pub fn new() -> Self {
        Self {
            all_nodes: Vec::new(),
            physics_capables: Vec::new(),
            timestep: 66.,
        }
    }

    pub fn get_timestep(&self) -> f32 {
        self.timestep
    }

    pub fn set_timestep(&mut self, dt: f32) {
        self.timestep = dt;
    }

    pub fn step(&mut self) {
        self.update_physics(self.timestep);
    }
}

impl World for PhysicsWorld {
    fn update_physics(&mut self, dt: f32) {
        self.physics_capables.iter_mut().for_each(|node| {
            node.borrow_mut().update_physics(dt);
        });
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

    fn run_loop(mut self) {
        loop {
            self.step();
        }
    }
}
