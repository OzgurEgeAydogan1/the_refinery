#![allow(non_camel_case_types)]
#![allow(non_snake_case)]
use nalgebra as na;

pub struct so3<T> {
    pub(crate) val: na::Vector3<T>,
}

pub struct SO3<T> {
    pub(crate) val: na::Matrix3<T>,
}

pub struct se3<T> {
    pub(crate) val: na::Vector6<T>,
}

pub struct SE3<T> {
    pub(crate) val: na::Matrix4<T>,
}


pub fn skew<T>(v: na::Vector3<T>) -> na::Matrix3<T>
    where T: na::SimdRealField, T: Copy
{
    na::Matrix3::<T>::new(T::zero(),      -v.z,       v.y,
                                v.z, T::zero(),      -v.x,
                               -v.y,       v.x, T::zero())
}

#[allow(non_snake_case)]
pub fn get_AdT_matrix<T: na::SimdRealField>(iso: na::IsometryMatrix3<T>) -> na::Matrix6<T>
    where T::Element: na::SimdRealField, T: Copy
{
    let mut adj = na::Matrix6::<T>::zeros();
    adj.fixed_view_mut::<3, 3>(0, 0).copy_from(&iso.rotation.matrix());
    let bot_left = skew(iso.translation.vector) * iso.rotation.matrix();
    adj.fixed_view_mut::<3, 3>(3, 0).copy_from(&bot_left);
    adj.fixed_view_mut::<3, 3>(3, 3).copy_from(&iso.rotation.matrix());
    adj
}

#[allow(non_snake_case)]
pub fn get_dAdT_matrix<T: na::SimdRealField>(iso: na::IsometryMatrix3<T>) -> na::Matrix6<T>
    where T::Element: na::SimdRealField, T: Copy
{
    let mut dadj = na::Matrix6::<T>::zeros();
    let RT = iso.rotation.matrix().transpose();
    let top_right = -RT * skew(iso.translation.vector);
    dadj.fixed_view_mut::<3, 3>(0, 0).copy_from(&RT);
    dadj.fixed_view_mut::<3, 3>(0, 3).copy_from(&top_right);
    dadj.fixed_view_mut::<3, 3>(3, 3).copy_from(&RT);
    dadj
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    #[allow(non_snake_case)]
    fn AdT_is_dAdT_transpose() {
        let xyz = na::Vector3::new(1.3, 0.7, -0.4);
        let axis_ang = std::f32::consts::FRAC_PI_3 * na::Vector3::z();
        let iso = na::IsometryMatrix3::new(xyz, axis_ang);
        let AdT = get_AdT_matrix(iso);
        let dAdT = get_dAdT_matrix(iso);
        assert_eq!(AdT.transpose(), dAdT);
    }

    #[test]
    #[allow(non_snake_case)]
    fn Ad_identity_is_identity() {
        let iso = na::IsometryMatrix3::<f64>::identity();
        let AdT = get_AdT_matrix(iso);
        let dAdT = get_dAdT_matrix(iso);
        assert_eq!(AdT, na::Matrix6::identity());
        assert_eq!(dAdT, na::Matrix6::identity());
    }

    #[test]
    fn skew_is_skew_symmetric() {
        let xyz = na::Vector3::new(0.1, 0.4, -0.5);
        let skew_xyz = skew(xyz.clone());
        assert_eq!(-skew_xyz.clone(), skew_xyz.transpose());
        assert_eq!(skew_xyz[(0, 1)], -xyz.z);
        assert_eq!(skew_xyz[(0, 2)],  xyz.y);
        assert_eq!(skew_xyz[(1, 2)], -xyz.x);
        assert_eq!(skew_xyz.diagonal(), na::Vector3::zeros());
    }

    #[test]
    fn skew_vec_is_cross_product() {
        let v1 = na::Vector3::new(1.8, -18.14, 2.9914);
        let v2 = na::Vector3::new(18.12, -12.4251, -0.1);
        let skew_1 = skew(v1.clone());
        let v1_cross_v2 = v1.cross(&v2);
        let skew_v2 = skew_1 * v2;
        assert_eq!(v1_cross_v2, skew_v2);
    }
}