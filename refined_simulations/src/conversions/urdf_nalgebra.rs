use nalgebra as na;

use simba::scalar::{SupersetOf, SubsetOf};

pub fn vector_urdf_to_na<T: na::Scalar>(v : urdf_rs::Vec3) -> na::Vector3<T> 
    where f64: SupersetOf<T>
{
    let vecf64 = na::Vector3::<f64>::new(v[0], v[1], v[2]);
    na::convert_unchecked(vecf64)
}

pub fn vector_na_to_urdf<T: na::Scalar>(v : na::Vector3<T>) -> urdf_rs::Vec3
    where T: SubsetOf<f64>
{
    let v64 : na::Vector3::<f64> = na::convert(v);
    urdf_rs::Vec3([v64.x, v64.y, v64.z])
}

pub fn point_urdf_to_na<T: na::Scalar>(v : urdf_rs::Vec3) -> na::Point3<T>
    where f64: SupersetOf<T>
{
    let ptf64 = na::Point3::<f64>::new(v[0], v[1], v[2]);
    na::convert_unchecked(ptf64)
}

pub fn point_na_to_urdf<T: na::Scalar>(p : na::Point3<T>) -> urdf_rs::Vec3
    where T: SubsetOf<f64>
{
    let p64 : na::Point3::<f64> = na::convert(p);
    urdf_rs::Vec3([p64.x, p64.y, p64.z])
}

pub fn pose_urdf_to_na<T: na::SimdRealField>(pose : &urdf_rs::Pose) -> na::IsometryMatrix3<T>
    where T::Element: na::SimdRealField, f64: SupersetOf<T>, T: Copy
{
    let ea : na::Vector3<T> = vector_urdf_to_na(pose.rpy);
    na::IsometryMatrix3::from_parts(
        na::Translation { vector: vector_urdf_to_na(pose.xyz) },
        na::Rotation::from_euler_angles(ea.x, ea.y, ea.z))
}

pub fn pose_na_to_urdf<T: na::SimdRealField>(iso : na::IsometryMatrix3<T>) -> urdf_rs::Pose
    where T::Element: na::SimdRealField, T: na::RealField, T: SubsetOf<f64>
{
    let ea = iso.rotation.euler_angles();
    urdf_rs::Pose {
        xyz: vector_na_to_urdf(iso.translation.vector),
        rpy: vector_na_to_urdf(na::Vector3::new(ea.0, ea.1, ea.2)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use all_asserts::*;

    #[test]
    fn test_vector_conversion_f64() {
        let urdf_v = urdf_rs::Vec3([10.0, -5.0, 73.0]);
        let na_vec : na::Vector3::<f64> = vector_urdf_to_na(urdf_v);
        assert_eq!(na_vec.x, urdf_v[0]);
        assert_eq!(na_vec.y, urdf_v[1]);
        assert_eq!(na_vec.z, urdf_v[2]);

        let urdf_v2 : urdf_rs::Vec3 = vector_na_to_urdf(na_vec);
        assert_eq!(urdf_v2, urdf_v);
    } 

    #[test]
    fn test_vector_conversion_f32() {
        let urdf_v = urdf_rs::Vec3([-1000.0, 0.23415789, 123945.3]);
        let na_vec : na::Vector3::<f32> = vector_urdf_to_na(urdf_v);
        assert_eq!(na_vec.x, urdf_v[0] as f32);
        assert_eq!(na_vec.y, urdf_v[1] as f32);
        assert_eq!(na_vec.z, urdf_v[2] as f32);

        let urdf_v2 : urdf_rs::Vec3 = vector_na_to_urdf(na_vec);
        // Won't be identical due loss of precision in conversion
        assert_near!(urdf_v2[0], urdf_v[0], 0.1);
        assert_near!(urdf_v2[1], urdf_v[1], 0.1);
        assert_near!(urdf_v2[2], urdf_v[2], 0.1);
    }

    #[test]
    fn test_vector_conversion_f32_limit() {
        let urdf_v = urdf_rs::Vec3([f32::MAX as f64, 0.0, 0.0]);
        let na_vec : na::Vector3::<f32> = vector_urdf_to_na(urdf_v);
        assert_eq!(na_vec.x as f64, urdf_v[0]);
        assert_eq!(na_vec.y as f64, urdf_v[1]);
        assert_eq!(na_vec.z as f64, urdf_v[2]);

        let urdf_v2 : urdf_rs::Vec3 = vector_na_to_urdf(na_vec);
        assert_eq!(urdf_v2, urdf_v);
    }

    /*
    // Actually we don't overflow into infinity!
    #[test]
    fn test_vector_conversion_f32_overflow() {
        let urdf_v = urdf_rs::Vec3([0.2134, f32::MAX as f64 + 1.0, -f64::MAX]);
        let na_vec : na::Vector3::<f32> = vector_urdf_to_na(urdf_v);
        assert_eq!(na_vec.x, urdf_v[0] as f32);
        assert_eq!(na_vec.y, f32::INFINITY);
        assert_eq!(na_vec.z, -f32::INFINITY);
    }
    */

    #[test]
    fn test_point_conversion_f64() {
        let urdf_v = urdf_rs::Vec3([10.0, -5.0, 73.0]);
        let na_pt : na::Point3::<f64> = point_urdf_to_na(urdf_v);
        assert_eq!(na_pt.x, urdf_v[0]);
        assert_eq!(na_pt.y, urdf_v[1]);
        assert_eq!(na_pt.z, urdf_v[2]);

        let urdf_v2 : urdf_rs::Vec3 = point_na_to_urdf(na_pt);
        assert_eq!(urdf_v2, urdf_v);
    } 

    #[test]
    fn test_point_conversion_f32() {
        let urdf_v = urdf_rs::Vec3([-1000.0, 0.23415789, 123945.3]);
        let na_pt : na::Point3::<f32> = point_urdf_to_na(urdf_v);
        assert_eq!(na_pt.x, urdf_v[0] as f32);
        assert_eq!(na_pt.y, urdf_v[1] as f32);
        assert_eq!(na_pt.z, urdf_v[2] as f32);

        let urdf_v2 : urdf_rs::Vec3 = point_na_to_urdf(na_pt);
        // Won't be identical due loss of precision in conversion
        assert_near!(urdf_v2[0], urdf_v[0], 0.1);
        assert_near!(urdf_v2[1], urdf_v[1], 0.1);
        assert_near!(urdf_v2[2], urdf_v[2], 0.1);
    }

    #[test]
    fn test_point_conversion_f32_limit() {
        let urdf_v = urdf_rs::Vec3([f32::MAX as f64, 0.0, 0.0]);
        let na_pt : na::Point3::<f32> = point_urdf_to_na(urdf_v);
        assert_eq!(na_pt.x as f64, urdf_v[0]);
        assert_eq!(na_pt.y as f64, urdf_v[1]);
        assert_eq!(na_pt.z as f64, urdf_v[2]);

        let urdf_v2 : urdf_rs::Vec3 = point_na_to_urdf(na_pt);
        assert_eq!(urdf_v2, urdf_v);
    }

    #[test]
    fn test_pose_conversion_f64() {
        let urdf_pose = urdf_rs::Pose {
            xyz: urdf_rs::Vec3([0.45, 1895.0541, 4.01234]),
            rpy: urdf_rs::Vec3([0.123, 0.816, -1.13]),
        };
        let na_iso : na::IsometryMatrix3::<f64> = pose_urdf_to_na(&urdf_pose);
        assert_eq!(na_iso.translation.vector.x, urdf_pose.xyz[0]);
        assert_eq!(na_iso.translation.vector.y, urdf_pose.xyz[1]);
        assert_eq!(na_iso.translation.vector.z, urdf_pose.xyz[2]);

        let urdf_pose2 = pose_na_to_urdf(na_iso);
        assert_eq!(urdf_pose2.xyz, urdf_pose.xyz);
        assert_eq!(urdf_pose2.rpy, urdf_pose.rpy);
    }

    #[test]
    fn test_pose_conversion_f32() {
        let urdf_pose = urdf_rs::Pose {
            xyz: urdf_rs::Vec3([0.45, 1895.0541, 4.01234]),
            rpy: urdf_rs::Vec3([0.123, 0.816, -1.13]),
        };
        let na_iso : na::IsometryMatrix3::<f32> = pose_urdf_to_na(&urdf_pose);
        assert_eq!(na_iso.translation.vector.x, urdf_pose.xyz[0] as f32);
        assert_eq!(na_iso.translation.vector.y, urdf_pose.xyz[1] as f32);
        assert_eq!(na_iso.translation.vector.z, urdf_pose.xyz[2] as f32);

        let urdf_pose2 = pose_na_to_urdf(na_iso);
        assert_near!(urdf_pose2.xyz[0], urdf_pose.xyz[0], 0.1);
        assert_near!(urdf_pose2.xyz[1], urdf_pose.xyz[1], 0.1);
        assert_near!(urdf_pose2.xyz[2], urdf_pose.xyz[2], 0.1);
        assert_near!(urdf_pose2.rpy[0], urdf_pose.rpy[0], 0.1);
        assert_near!(urdf_pose2.rpy[1], urdf_pose.rpy[1], 0.1);
        assert_near!(urdf_pose2.rpy[2], urdf_pose.rpy[2], 0.1);
    }
}