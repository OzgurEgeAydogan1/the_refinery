use crate::conversions::FromUrdf;

use crate::types::*;

impl FromUrdf<urdf_rs::Vec3> for RRotation {
    fn from_urdf(urdf : &urdf_rs::Vec3) -> Self {
        RRotation::rot_z(urdf[2]).group_mul(
            &RRotation::rot_y(urdf[1]).group_mul(
                &RRotation::rot_x(urdf[0])))
    }
}

impl FromUrdf<urdf_rs::Pose> for RIsometry { 
    fn from_urdf(urdf : &urdf_rs::Pose) -> Self {
        let translation : RVector3 = RVector3::from_urdf(&urdf.xyz);
        let rotation : RRotation = RRotation::from_urdf(&urdf.rpy);
        RIsometry::from_translation_and_rotation(&translation, &rotation)
    }
}

#[cfg(test)]
mod tests {
    use sophus::prelude::IsTranslationProductGroup;

    use super::*;

    #[test]
    fn pose_to_isometry() {
        let urdf_pose : urdf_rs::Pose = urdf_rs::Pose {
            xyz: (urdf_rs::Vec3([0., 0.1, 1.0])),
            rpy: (urdf_rs::Vec3([0.2, -0.3, -0.4]))
        };
        let iso : RIsometry = RIsometry::from_urdf(&urdf_pose);
        assert_eq!(iso.translation().x, urdf_pose.xyz[0]);
        assert_eq!(iso.translation().y, urdf_pose.xyz[1]);
        assert_eq!(iso.translation().z, urdf_pose.xyz[2]);

        let rot_x = RRotation::rot_x(urdf_pose.rpy[0]);
        let rot_y = RRotation::rot_y(urdf_pose.rpy[1]);
        let rot_z = RRotation::rot_z(urdf_pose.rpy[2]);
        // URDF should be roll then pitch then yaw
        let expected_rotation = rot_z.group_mul(&rot_y.group_mul(&rot_x));
        assert_eq!(iso.rotation().matrix(), expected_rotation.matrix());
    }
}