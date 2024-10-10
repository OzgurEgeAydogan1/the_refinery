use refined_simulations::{body_node::BodyNode, skeleton::Skeleton};

fn main() {
    let mut skel = Skeleton::default();
    skel.set_name("Test Skel".to_string());
    skel.add_body_node(BodyNode::new("BodyNode 1".to_string()));
    skel.add_body_node(BodyNode::new("BodyNode 2".to_string()));
    skel.add_body_node(BodyNode::new("BodyNode 3".to_string()));
    println!("{}", skel);
}
