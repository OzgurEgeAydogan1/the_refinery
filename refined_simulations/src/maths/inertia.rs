use urdf_rs::Inertial;
use nalgebra as na;

use crate::conversions;

use simba::scalar::SupersetOf;

pub fn transform_generalised_inertia<T>(
    inertia : na::Matrix6<T>, _tf : na::IsometryMatrix3<T>) -> na::Matrix6<T>
    where T: na::Scalar
{
    inertia.clone()
}

pub fn make_generalised_inertia_from_urdf<T: na::SimdRealField>(inertial : &Inertial) -> na::Matrix6<T>
    where T::Element: na::SimdRealField, f64: SupersetOf<T>, T: Copy
{
    let mut i_66 = na::Matrix6::<T>::zeros();
    let inertia = &inertial.inertia;
    let i_33_64 = na::Matrix3::<f64>::new(
        inertia.ixx, inertia.ixy, inertia.ixz,
        inertia.ixy, inertia.iyy, inertia.iyz,
        inertia.ixz, inertia.iyz, inertia.izz);
    let i_33 : na::Matrix3::<T> = na::convert(i_33_64);
    i_66.fixed_view_mut::<3, 3>(0, 0).copy_from(&i_33);
    let mass_64 : na::Matrix3<f64> = na::Matrix3::from_diagonal_element(inertial.mass.value);
    let mass : na::Matrix3<T> = na::convert(mass_64);
    i_66.fixed_view_mut::<3, 3>(3, 3).copy_from(&mass);
    let iso = conversions::pose_urdf_to_na::<T>(&inertial.origin);
    transform_generalised_inertia(i_66, iso)
}