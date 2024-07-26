use nalgebra as na;

use simba::scalar::SupersetOf;

pub fn urdf_vec_to_na_vec<T: na::Scalar>(v : urdf_rs::Vec3) -> na::Vector3<T> 
    where f64: SupersetOf<T>
{
    let vecf64 = na::Vector3::<f64>::new(v[0], v[1], v[2]);
    na::convert_unchecked(vecf64)
}

pub fn urdf_vec_to_na_point<T: na::Scalar>(v : urdf_rs::Vec3) -> na::Point3<T>
    where f64: SupersetOf<T>
{
    let ptf64 = na::Point3::<f64>::new(v[0], v[1], v[2]);
    na::convert_unchecked(ptf64)
}

pub fn urdf_pose_to_na<T: na::SimdRealField>(pose : &urdf_rs::Pose) -> na::IsometryMatrix3<T>
    where T::Element: na::SimdRealField, f64: SupersetOf<T>
{
    na::IsometryMatrix3::new(
        urdf_vec_to_na_vec(pose.xyz), urdf_vec_to_na_vec(pose.rpy))
}