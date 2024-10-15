use std::{convert::identity, env};
use std::path::PathBuf;
use anyhow::Error;
use nalgebra as na;
use rapier3d::prelude::*;
use rapier3d_urdf::{UrdfLoaderOptions, UrdfRobot, UrdfMultibodyOptions};
use rapier_testbed3d::{TestbedApp, Testbed};

fn make_robot_urdf() -> Result<UrdfRobot, Error> {
    let crate_dir = env::var("CARGO_MANIFEST_DIR").expect("CARGO_MANIFEST_DIR not set");
    let this_crate = PathBuf::from(crate_dir);
    let root_path = this_crate.parent().unwrap(); 
    let urdf_path = root_path.join("robot_description/urdf/whegged_bot.urdf");
    let mesh_path = root_path.join("robot_description/mesh");
    let options = UrdfLoaderOptions {
        create_colliders_from_collision_shapes: true,
        create_colliders_from_visual_shapes: false,
        apply_imported_mass_props: true,
        enable_joint_collisions: false,
        make_roots_fixed: false,
        trimesh_flags: TriMeshFlags::all(),
        shift: na::Isometry::identity(),
        collider_blueprint: ColliderBuilder::default().density(0.),
        rigid_body_blueprint: RigidBodyBuilder::dynamic()
    };
    let (model, _urdf) = match UrdfRobot::from_file(urdf_path.as_path(), options, Some(mesh_path.as_path())) {
        Ok(data) => data,
        Err(err) => {
            println!("Failed to load URDF from {} (mesh dir: {}). Please verify the paths.", urdf_path.display(), mesh_path.display());
            return Err(err)
        }
    };
    Ok(model)
}

fn init_world(testbed: &mut Testbed) {
    let model = match make_robot_urdf() {
        Ok(value) => value,
        Err(err) => panic!("Failed to load urdf model (Error: {})", err)
    };

    let mut rigid_body_set = RigidBodySet::new();
    let mut collider_set = ColliderSet::new();
    let impulse_joint_set = ImpulseJointSet::new();
    let mut multibody_joint_set = MultibodyJointSet::new();
    let gravity = vector![0., 0., -9.81];
    let multibody_options = UrdfMultibodyOptions::empty();
    let _robot_handles = model.insert_using_multibody_joints(
        &mut rigid_body_set, &mut collider_set, &mut multibody_joint_set, multibody_options);

    let ground_plane = RigidBodyBuilder::fixed()
        .position(na::Isometry3::identity())
        .ccd_enabled(true)
        .build();
    let ground_plane_collider = ColliderBuilder::cuboid(200., 200., 0.01)
        .build();
    let ground_plane_handle = rigid_body_set.insert(ground_plane);
    let _ = collider_set.insert_with_parent(
        ground_plane_collider,
        ground_plane_handle,
        &mut rigid_body_set);

    testbed.set_world_with_params(
        rigid_body_set,
        collider_set,
        impulse_joint_set,
        multibody_joint_set,
        gravity,
        ());
    testbed.look_at(point![5., 5., 5.], point![1., 0., 0.]);
}

fn main() {
    let builders: Vec<(_, fn(&mut Testbed))> = vec![("URDF Test", init_world)];
    let app = TestbedApp::from_builders(0, builders);
    app.run();
    /*
        for link in &robot_handles.links {
            let body = &rigid_body_set[link.body];
            println!("Body: {:?} pose: {}", link.body, body.translation());
        }
    */
}
