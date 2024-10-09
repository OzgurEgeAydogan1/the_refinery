/*
use crate::body_node::BodyNode;

pub struct Skeleton {
    raw_urdf: Option<urdf_rs::Robot>,
    body_nodes: Vec<BodyNode>,
    num_bodies: usize,
}

impl Skeleton {
    pub fn new_from_string(string : &str) -> Self {
        let urdf = urdf_rs::read_file(string).unwrap();
        Self::new_from_urdf(&urdf)
    }

    pub fn new_from_urdf(robot : &urdf_rs::Robot) -> Self {
        let mut skel : Skeleton = Default::default();
        skel.raw_urdf = Some(robot.clone());
        skel
    }

    pub fn get_body(&self, idx : usize) -> Option<&BodyNode> {
        if idx > self.num_bodies {
            return None;
        }
        Some(&self.body_nodes[idx])
    }

    pub fn get_body_mut(&mut self, idx : usize) -> Option<&mut BodyNode> {
        if idx > self.num_bodies { 
            return None;
        }
        Some(&mut self.body_nodes[idx])
    }

    pub fn get_bodies(&self) -> &Vec<BodyNode> {
        &self.body_nodes
    }
}

impl Default for Skeleton {
    fn default() -> Skeleton {
        Skeleton {
            raw_urdf: None,
            body_nodes: vec![],
            num_bodies: 0,
        }
    }
}
*/