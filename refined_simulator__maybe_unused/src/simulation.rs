/*
use rapier3d::prelude::*;

use crate::skeleton::Skeleton;

struct WorldInternal {
    rigid_body_set: RigidBodySet,
    collider_set: ColliderSet,
    gravity: Vector<f32>,
    integration_parameters: IntegrationParameters,
    physics_pipeline: PhysicsPipeline,
    island_manager: IslandManager,
    broad_phase: BroadPhase,
    narrow_phase: NarrowPhase,
    impulse_joint_set: ImpulseJointSet,
    multibody_joint_set: MultibodyJointSet,
    ccd_solver: CCDSolver,
    query_pipeline: QueryPipeline,
    physics_hooks: (),
    event_handler: (),
}

impl WorldInternal {
    pub fn step(&mut self) {
        self.physics_pipeline.step(
            &self.gravity,
            &self.integration_parameters,
            &mut self.island_manager,
            &mut self.broad_phase,
            &mut self.narrow_phase,
            &mut self.rigid_body_set,
            &mut self.collider_set,
            &mut self.impulse_joint_set,
            &mut self.multibody_joint_set,
            &mut self.ccd_solver,
            Some(&mut self.query_pipeline),
            &self.physics_hooks,
            &self.event_handler);
    }
}

struct World {
    simulation: WorldInternal
}

impl World {
    pub fn new() -> Self {
        let this = Self{
            simulation: WorldInternal {
                rigid_body_set: RigidBodySet::new(),
                collider_set: ColliderSet::new(),
                gravity: vector![0.0, 0.0, -9.8],
                integration_parameters: IntegrationParameters::default(),
                physics_pipeline: PhysicsPipeline::new(),
                island_manager: IslandManager::new(),
                broad_phase: BroadPhase::new(),
                narrow_phase: NarrowPhase::new(),
                impulse_joint_set: ImpulseJointSet::new(),
                multibody_joint_set: MultibodyJointSet::new(),
                ccd_solver: CCDSolver::new(),
                query_pipeline: QueryPipeline::new(),
                physics_hooks: (),
                event_handler: (),
            },
        };
        this
    }

    pub fn step(&mut self) {
        self.simulation.step()
    }

    pub fn add_skeleton(skel : &Skeleton) {
        // TODO
    }
}
*/