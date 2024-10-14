use nalgebra as na;
use refined_core::{conversions::FromUrdf, impl_from_urdf, RIsometry, RVector3, REAL};
use sophus::prelude::IsTranslationProductGroup;
use urdf_rs::JointType;

use rapier3d::prelude::*;

use crate::conversions::*;

pub struct JointDoFLimits {
    max: REAL,
    min: REAL,
}

pub struct JointDoF {
    axis: na::Unit<RVector3>,
    pos_limits: JointDoFLimits,
    vel_limits: JointDoFLimits,
    eff_limits: JointDoFLimits,
}

fn make_joint_dofs(jnt : &urdf_rs::Joint) -> Vec<JointDoF> {
    let n_dofs = match jnt.joint_type {
        JointType::Fixed => 0,
        JointType::Revolute => 1,
        JointType::Continuous => 1,
        JointType::Prismatic => 1,
        JointType::Planar => 3,
        JointType::Spherical => 3,
        JointType::Floating => 6,
    };
    let mut dofs = Vec::<JointDoF>::with_capacity(n_dofs);
    for n in 0..n_dofs {
        dofs[n] = JointDoF {
            axis : na::Unit::new_normalize(RVector3::from_urdf(&jnt.axis.xyz)),
            pos_limits : JointDoFLimits { max: 0., min: 0. },
            vel_limits : JointDoFLimits { max: 0., min: 0. },
            eff_limits : JointDoFLimits { max: 0., min: 0. },
        }
    }
    dofs
}

pub struct JointNode {
    parent_origin: RIsometry,
    child_origin: RIsometry,
    parent_name: String,
    child_name: String,
    n_dofs: usize,
    dofs: Vec<JointDoF>,
    joint_type: JointType,
}

impl_from_urdf!(urdf_rs::Joint, JointNode, |jnt : &urdf_rs::Joint| {
    let dofs = make_joint_dofs(jnt);
    JointNode {
        parent_origin: RIsometry::from_urdf(&jnt.origin),
        child_origin: RIsometry::identity(),
        parent_name: jnt.child.link.clone(),
        child_name: jnt.child.link.clone(),
        n_dofs: dofs.len(),
        dofs,
        joint_type: jnt.joint_type.clone(),
    }
});

impl JointNode {
    pub(crate) fn create_rapier_joint(&self) -> GenericJoint {
        match &self.joint_type {
            JointType::Fixed => self.create_fixed_joint().into(),
            JointType::Revolute => self.create_revolute_joint().into(),
            JointType::Prismatic => self.create_prismatic_joint().into(),
            other => panic!("Unimplemented joint type: {:?}", other)
        }
    }

    fn create_fixed_joint(&self) -> FixedJoint {
        assert!(self.n_dofs == 0);
        assert!(self.joint_type == JointType::Fixed);
        let jnt = FixedJointBuilder::new()
            .local_frame1(self.parent_origin.to_rapier())
            .local_frame2(self.child_origin.to_rapier());
        jnt.build()
    }

    fn create_revolute_joint(&self) -> RevoluteJoint {
        assert!(self.n_dofs == 1);
        assert!(self.joint_type == JointType::Revolute);
        let jnt = RevoluteJointBuilder::new(self.dofs[0].axis.cast())
            .local_anchor1(self.parent_origin.translation().to_rapier().into())
            .local_anchor2(self.parent_origin.translation().to_rapier().into())
            .contacts_enabled(false)
            .motor_model(MotorModel::ForceBased)
            .motor_max_force(self.dofs[0].eff_limits.max as rapier3d::prelude::Real)
            .limits([self.dofs[0].pos_limits.min as rapier3d::prelude::Real,
                     self.dofs[0].pos_limits.max as rapier3d::prelude::Real]);
        jnt.build()
    }

    fn create_prismatic_joint(&self) -> PrismaticJoint {
        assert!(self.n_dofs == 1);
        assert!(self.joint_type == JointType::Prismatic);
        let jnt = PrismaticJointBuilder::new(self.dofs[0].axis.cast())
            .local_anchor1(self.parent_origin.translation().to_rapier().into())
            .local_anchor2(self.parent_origin.translation().to_rapier().into())
            .contacts_enabled(false)
            .motor_model(MotorModel::ForceBased)
            .motor_max_force(self.dofs[0].eff_limits.max as rapier3d::prelude::Real)
            .limits([self.dofs[0].pos_limits.min as rapier3d::prelude::Real,
                     self.dofs[0].pos_limits.max as rapier3d::prelude::Real]);
        jnt.build()
    }
}