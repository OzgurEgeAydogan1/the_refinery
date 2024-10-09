use rapier3d::prelude::*;
extern crate nalgebra as na;
use sophus::lie as lie;
/*
use crate::inertia::make_generalised_inertia_from_urdf;

struct BodyNodeEngineProperties {
    rbd_handles: Vec<RigidBodyHandle>,
    rbds: Vec<RigidBody>,
    num_rbds: usize,
    collider_handles: Vec<ColliderHandle>,
    colliders: Vec<Collider>,
    num_colliders: usize,
}

impl BodyNodeEngineProperties {
    fn new_empty() -> Self {
        let props = BodyNodeEngineProperties {
            rbd_handles: vec![],
            rbds: vec![],
            num_rbds: 0,
            colliders: vec![],
            collider_handles: vec![],
            num_colliders: 0,
        };
        props
    }

    pub fn new_from_urdf(link : &urdf_rs::Link) -> Self {
        let mut props = BodyNodeEngineProperties::new_empty();
        props
    }

    pub fn get_body_handle(&self, idx : usize) -> Option<RigidBodyHandle> {
        if idx > self.num_rbds {
            return None;
        }
        Some(self.rbd_handles[idx])
    }

    pub fn get_num_bodies(&self) -> usize {
        self.num_rbds
    }
}

pub struct BodyNode {
    engine_props: BodyNodeEngineProperties,
    inertia : na::Matrix6<f32>,
    pose : lie::Isometry3<f32, 1>,
}

impl BodyNode {
    pub fn new_from_urdf(link : &urdf_rs::Link) -> Self {
        let node = BodyNode {
            engine_props : BodyNodeEngineProperties::new_from_urdf(&link),
            inertia : make_generalised_inertia_from_urdf(&link.inertial),
        };
        node
    }

    fn get_engine_props(&self) -> &BodyNodeEngineProperties {
        &self.engine_props
    }

    pub fn get_inertia(&self) -> na::Matrix6<f32> {
        self.inertia
    }

    pub fn get_inertia_33(&self) -> na::Matrix3<f32> {
        self.inertia.fixed_view::<3, 3>(0, 0).into()
    }
}
*/