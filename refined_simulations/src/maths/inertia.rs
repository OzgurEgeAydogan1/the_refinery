use nalgebra::RealField;
use nalgebra as na;
use rapier3d::na::IsometryMatrix3;

use crate::conversions;
use crate::maths;
use crate::maths::lie::*;

use simba::scalar::SupersetOf;

pub struct Inertia<T> {
    data: na::Matrix6<T>,
    inertia_at_com: na::Matrix3<T>,
    mass: T,
    com_offset_from_origin: na::IsometryMatrix3<T>,
}

impl<T: na::SimdRealField> Inertia<T> where T::Element: na::SimdRealField, T: Copy
{
    pub fn from_matrix_mass_pose(i33: na::Matrix3<T>, mass: T, iso: na::IsometryMatrix3<T>) -> Self
    {
        let skew_t = maths::skew(iso.translation.vector);
        let m_skew_t = skew_t * mass;
        let i33_origin = iso.rotation * i33 * iso.rotation.transpose() - skew_t.pow(2) * mass;
        let m = na::Matrix3::identity() * mass;
        let mut data = na::Matrix6::<T>::identity();
        data.fixed_view_mut::<3, 3>(0, 0).copy_from(&i33_origin);
        data.fixed_view_mut::<3, 3>(0, 3).copy_from(&m_skew_t);
        data.fixed_view_mut::<3, 3>(3, 0).copy_from(&m_skew_t.transpose());
        data.fixed_view_mut::<3, 3>(3, 3).copy_from(&m);
        Inertia::<T> {
            data,
            inertia_at_com: i33,
            mass,
            com_offset_from_origin: iso,
        }
    }

    pub fn from_matrix_mass(i33: na::Matrix3<T>, mass: T) -> Self
    {
        Inertia::<T>::from_matrix_mass_pose(i33, mass, na::IsometryMatrix3::identity())
    }
}

pub fn make_generalised_inertia_from_urdf<T: na::SimdRealField>(inertial : &urdf_rs::Inertial) -> Inertia<T>
    where T::Element: na::SimdRealField, f64: SupersetOf<T>, T: Copy, T: RealField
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
    let iso_se3 = SE3::from_iso(iso);
    let adj = SE3Adjoint::from(iso_se3);
    let mut inertia = Inertia::<T> {
        data: i_66,
        inertia_at_com: i_33,
        mass: na::convert(inertial.mass.value),
        com_offset_from_origin: iso
    };
    inertia.apply_inplace(adj);
    inertia
}

impl<T: na::SimdRealField> SE3Space<na::Matrix6<T>, T> for Inertia<T>
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    fn get_val(&self) -> na::Matrix6<T> {
        self.data
    }

    fn set_val(&mut self, val: na::Matrix6<T>) {
        self.data = val;
    }
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn transform_generalised_inertia() {
        let adj = na::Matrix6::<f64>::identity();
        let mut inertia = na::Matrix6::<f64>::identity();
    }
}