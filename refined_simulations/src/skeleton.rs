use std::fmt::{write, Display};

use refined_core::{conversions::FromUrdf, formatting::indent_lines, impl_from_urdf};

use crate::body_node::BodyNode;

pub struct Skeleton {
    raw_urdf: Option<urdf_rs::Robot>,
    body_nodes: Vec<BodyNode>,
    num_bodies: usize,
    name: String,
}

impl Skeleton {
    pub fn new_from_string(string : &str) -> Self {
        let urdf = urdf_rs::read_file(string).unwrap();
        Self::from_urdf(&urdf)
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

    pub fn set_name(&mut self, name: String) {
        self.name = name;
    }

    pub fn add_body_node(&mut self, node : BodyNode) {
        self.body_nodes.push(node);
        self.num_bodies += 1;
    }
}

impl Default for Skeleton {
    fn default() -> Skeleton {
        Skeleton {
            raw_urdf: None,
            body_nodes: vec![],
            num_bodies: 0,
            name: String::new(),
        }
    }
}

impl Display for Skeleton {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let intro_str = format!("{} (Skeleton)\n", self.name);
        let mut body_nodes_str = format!("  Body Nodes ({}):\n", self.num_bodies);
        for node in &self.body_nodes {
            body_nodes_str.push_str(&indent_lines(&node.to_string(), 4));
        }
        write!(f, "{}{}", intro_str, body_nodes_str)
    }
}

impl_from_urdf!(urdf_rs::Robot, Skeleton, |robot : &urdf_rs::Robot| {
    let mut skel : Skeleton = Default::default();
    skel.raw_urdf = Some(robot.clone());
    let num_bodies = robot.links.len();
    skel.body_nodes.reserve(num_bodies);
    for body_node in &robot.links {
        skel.add_body_node((body_node).into());
    }
    skel.name = robot.name.clone();
    skel
});