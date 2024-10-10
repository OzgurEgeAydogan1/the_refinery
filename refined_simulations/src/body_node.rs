use rapier3d::prelude::*;
extern crate nalgebra as na;
use refined_core::{conversions::FromUrdf, impl_from_urdf, RIsometry, REAL};

use crate::inertia::{GeneralisedInertia, Inertia};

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

impl_from_urdf!(urdf_rs::Link, BodyNodeEngineProperties, |_urdf| {
    let props = BodyNodeEngineProperties::new_empty();
    props
});

pub struct BodyNode {
    engine_props: BodyNodeEngineProperties,
    inertia : GeneralisedInertia,
    pose : RIsometry,
    com : RIsometry
}

impl BodyNode {
    pub fn get_inertia_ref(&self) -> &GeneralisedInertia {
        &self.inertia
    }

    pub fn get_inertia(&self) -> GeneralisedInertia {
        self.inertia
    }

    pub fn get_inertia_33(&self) -> Inertia {
        self.inertia.get_inertia_33()
    }

    pub fn get_mass(&self) -> REAL {
        self.inertia.get_mass()
    }
}

impl_from_urdf!(urdf_rs::Link, BodyNode, |link : &urdf_rs::Link| {
    BodyNode {
        engine_props : BodyNodeEngineProperties::from(link),
        inertia : (&link.inertial).into(),
        pose : RIsometry::identity(),
        com : RIsometry::from_urdf(&link.inertial.origin),
    }
});