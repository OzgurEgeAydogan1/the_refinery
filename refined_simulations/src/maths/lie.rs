#![allow(non_camel_case_types)]
#![allow(non_snake_case)]

use nalgebra as na;
use approx::abs_diff_eq;

use crate::maths;

#[derive(Debug, Clone, Copy)]
pub struct so3<T> {
    pub(crate) val: na::Vector3<T>,
}

impl<T: na::SimdRealField> so3<T>
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    pub fn zeros(&self) -> so3<T> {
        so3 { val: na::Vector3::zeros() }
    }

    pub fn from_vector(vec: na::Vector3<T>) -> so3<T> {
        so3 { val: vec }
    }

    pub fn to_vector(&self) -> &na::Vector3<T> {
        &self.val
    }

    pub fn hat(&self) -> na::Matrix3<T> {
        maths::skew(self.val)
    }

    pub fn exp(&self) -> SO3<T> {
        SO3::from_matrix(self.hat().exp())
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SO3<T> {
    pub(crate) val: na::Rotation3<T>,
}

impl<T: na::SimdRealField> SO3<T> 
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    pub fn identity() -> SO3<T> {
        SO3 { val: na::Rotation3::identity() }
    }

    pub fn from_matrix(mat: na::Matrix3<T>) -> SO3<T> { 
        SO3 { val: na::Rotation3::from_matrix(&mat) }
    }

    pub fn from_rotation(rot: na::Rotation3<T>) -> SO3<T> {
        SO3 { val: rot }
    }

    pub fn to_matrix(&self) -> &na::Matrix3<T> {
        self.val.matrix()
    }

    pub fn to_rotation(&self) -> &na::Rotation3<T> {
        &self.val
    }

    pub fn normalise(&mut self) {
        self.val.renormalize();
    }

    pub fn log(&self) -> so3<T> {
        let rot = self.val.matrix();
        let zero: T = T::zero();
        let one: T = T::one();
        let two = one + one;
        let eps: T = T::zero() + na::convert(1e-9);
        let cos = (rot.trace() - one) / two;
        if cos >= one {
            so3 { val: na::Vector3::zeros() }
        } else if cos <= -one {
            let res;
            if abs_diff_eq!(one + rot[(2, 2)], zero, epsilon=eps) {
                res = na::Vector3::from_column_slice(&[rot[(0, 2)], rot[(1, 2)], one + rot[(2, 2)]])
                    / (two * (one + rot[(2, 2)])).sqrt();
            } else if abs_diff_eq!(one + rot[(1, 1)], zero, epsilon=eps) {
                res = na::Vector3::from_column_slice(&[rot[(0, 1)], one + rot[(1, 1)], rot[(2, 1)]])
                    / (two * (one + rot[(1, 1)])).sqrt();
            } else {
                res = na::Vector3::from_column_slice(&[rot[(0, 0)], rot[(1, 0)], one + rot[(2, 0)]])
                    / (two * (one + rot[(0, 0)])).sqrt();
            }
            so3 { val: res * na::convert::<f64, T>(std::f64::consts::PI) }
        } else {
            let theta = cos.acos();
            let a = (rot - rot.transpose()) * (theta / two / theta.sin());
            so3 {
                val: na::Vector3::new(a[(2, 1)], a[(0, 2)], a[(1, 0)]),
            }
        }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct se3<T> {
    pub(crate) val: na::Vector6<T>,
}

impl<T: na::SimdRealField> se3<T>
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    pub fn zeros(&self) -> se3<T> {
        se3 { val: na::Vector6::zeros() }
    }

    pub fn from_vector(vec: na::Vector6<T>) -> se3<T> {
        se3 { val: vec }
    }

    pub fn to_vector(&self) -> &na::Vector6<T> {
        &self.val
    }

    pub fn angular(&self) -> so3<T> {
        so3::from_vector(self.val.fixed_view::<3, 1>(0, 0).into())
    }

    pub fn linear(&self) -> na::Vector3<T> {
        self.val.fixed_view::<3, 1>(3, 0).into()
    }

    pub fn hat(&self) -> na::Matrix4<T> {
        let mut mat = na::Matrix4::zeros();
        let top_left = self.angular().hat();
        let top_right = self.linear();
        mat.fixed_view_mut::<3, 3>(0, 0).copy_from(&top_left);
        mat.fixed_view_mut::<3, 1>(0, 3).copy_from(&top_right);
        mat
    }

    pub fn exp(&self) -> SE3<T> {
        SE3::from_so3_and_vector(self.angular().exp(), self.linear())
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SE3<T> {
    pub(crate) val: na::IsometryMatrix3<T>,
}

impl<T: na::SimdRealField> SE3<T> 
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    pub fn identity() -> SE3<T> {
        SE3 { val: na::IsometryMatrix3::identity() }
    }

    pub fn from_matrix(mat: na::Matrix4<T>) -> SE3<T> { 
        let rot : na::Matrix3<T> = mat.fixed_view::<3, 3>(0, 0).into();
        let trans : na::Vector3<T> = mat.fixed_view::<3, 1>(0, 3).into();
        SE3 { val: na::IsometryMatrix3::from_parts(na::Translation::from(trans), na::Rotation3::from_matrix(&rot)) }
    }

    pub fn from_iso(iso: na::IsometryMatrix3<T>) -> SE3<T> {
        SE3 { val: iso }
    }

    pub fn from_so3_and_vector(rot: SO3<T>, trans: na::Vector3<T>) -> SE3<T> {
        SE3 { val: na::IsometryMatrix3::from_parts(na::Translation::from(trans), *rot.to_rotation()) }
    }

    pub fn to_matrix(&self) -> na::Matrix4<T> {
        self.val.to_matrix()
    }

    pub fn to_iso(&self) -> &na::IsometryMatrix3<T> {
        &self.val
    }

    pub fn rotation_matrix(&self) -> &na::Matrix3<T> {
        self.val.rotation.matrix()
    }

    pub fn translation_vector(&self) -> &na::Vector3<T> {
        &self.val.translation.vector
    }

    pub fn log(&self) -> se3<T> {
        let vec = na::Vector6::zeros();
        se3::from_vector(vec)
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SE3Adjoint<T> {
    pub(crate) val: na::Matrix6<T>,
}

impl<T: na::SimdRealField> From<SE3<T>> for SE3Adjoint<T> 
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    fn from(tf : SE3<T>) -> SE3Adjoint<T> {
        let mut adj = na::Matrix6::<T>::zeros();
        adj.fixed_view_mut::<3, 3>(0, 0).copy_from(tf.rotation_matrix());
        let bot_left = maths::skew(*tf.translation_vector()) * tf.rotation_matrix();
        adj.fixed_view_mut::<3, 3>(3, 0).copy_from(&bot_left);
        adj.fixed_view_mut::<3, 3>(3, 3).copy_from(tf.rotation_matrix());
        SE3Adjoint { val: adj }
    }
}

#[derive(Debug, Clone, Copy)]
pub struct SE3DualAdjoint<T> {
    pub(crate) val: na::Matrix6<T>,
}

impl<T: na::SimdRealField> From<SE3<T>> for SE3DualAdjoint<T> 
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    fn from(tf : SE3<T>) -> SE3DualAdjoint<T> {
        let mut dadj = na::Matrix6::<T>::zeros();
        let RT = tf.rotation_matrix().transpose();
        let top_right = -RT * maths::skew(*tf.translation_vector());
        dadj.fixed_view_mut::<3, 3>(0, 0).copy_from(&RT);
        dadj.fixed_view_mut::<3, 3>(0, 3).copy_from(&top_right);
        dadj.fixed_view_mut::<3, 3>(3, 3).copy_from(&RT);
        SE3DualAdjoint { val: dadj }
    }
}

impl<T: na::SimdRealField> From<SE3DualAdjoint<T>> for SE3Adjoint<T> 
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    fn from(tf : SE3DualAdjoint<T>) -> SE3Adjoint<T> {
        SE3Adjoint { val: tf.val.transpose() }
    }
}

impl<T: na::SimdRealField> From<SE3Adjoint<T>> for SE3DualAdjoint<T> 
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    fn from(tf : SE3Adjoint<T>) -> SE3DualAdjoint<T> {
        SE3DualAdjoint { val: tf.val.transpose() }
    }
}

#[derive(Debug)]
pub struct se3adjoint<T> {
    pub(crate) val: na::Matrix6<T>,
}

impl<T: na::SimdRealField> From<se3<T>> for se3adjoint<T> 
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    fn from(vec : se3<T>) -> se3adjoint<T> {
        let mut adj = na::Matrix6::<T>::zeros();
        let skew_w = maths::skew(vec.angular().val);
        let skew_v = maths::skew(vec.linear());
        adj.fixed_view_mut::<3, 3>(0, 0).copy_from(&skew_w);
        adj.fixed_view_mut::<3, 3>(3, 0).copy_from(&skew_v);
        adj.fixed_view_mut::<3, 3>(3, 3).copy_from(&skew_w);
        se3adjoint { val: adj }
    }
}

impl<T: na::SimdRealField> From<se3dualadjoint<T>> for se3adjoint<T> 
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    fn from(vec : se3dualadjoint<T>) -> se3adjoint<T> {
        se3adjoint { val: vec.val.transpose() }
    }
}

#[derive(Debug)]
pub struct se3dualadjoint<T> {
    pub(crate) val: na::Matrix6<T>,
}

impl<T: na::SimdRealField> From<se3<T>> for se3dualadjoint<T> 
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    fn from(vec : se3<T>) -> se3dualadjoint<T> {
        let mut adj = na::Matrix6::<T>::zeros();
        let skew_wt = -maths::skew(vec.angular().val);
        let skew_vt = -maths::skew(vec.linear());
        adj.fixed_view_mut::<3, 3>(0, 0).copy_from(&skew_wt);
        adj.fixed_view_mut::<3, 3>(0, 3).copy_from(&skew_vt);
        adj.fixed_view_mut::<3, 3>(3, 3).copy_from(&skew_wt);
        se3dualadjoint { val: adj }
    }
}

impl<T: na::SimdRealField> From<se3adjoint<T>> for se3dualadjoint<T> 
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    fn from(vec : se3adjoint<T>) -> se3dualadjoint<T> {
        se3dualadjoint { val: vec.val.transpose() }
    }
}

pub(crate) trait SE3Space<X, T>
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField, SE3Adjoint<T>: std::ops::Mul<X, Output = X>
{
    fn get_val(&self) -> X;

    fn set_val(&mut self, val: X);

    fn apply(&self, adj: SE3Adjoint<T>) -> X {
        adj * self.get_val()
    }

    fn apply_inplace(&mut self, adj: SE3Adjoint<T>) {
        self.set_val(adj * self.get_val());
    }

    fn apply_iso(&self, iso: SE3<T>) -> X {
        self.apply(SE3Adjoint::<T>::from(iso))
    }

    fn apply_iso_inplace(&mut self, iso: SE3<T>) {
        self.apply_inplace(SE3Adjoint::<T>::from(iso))
    }
}

impl<T: na::SimdRealField> std::ops::Mul<se3<T>> for SE3Adjoint<T>
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    type Output = se3<T>;
    fn mul(self, rhs: se3<T>) -> se3<T> {
        se3::<T> { val: self.val * rhs.val }
    }
}

impl<T: na::SimdRealField> std::ops::Mul<na::Matrix6<T>> for SE3Adjoint<T>
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    type Output = na::Matrix6<T>;
    fn mul(self, rhs: na::Matrix6<T>) -> na::Matrix6<T> {
        let dadj = SE3DualAdjoint::from(self);
        self.val * rhs * dadj.val
    }
}

pub(crate) trait SE3DualSpace<X, T>
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField, SE3DualAdjoint<T>: std::ops::Mul<X, Output = X>
{
    fn get_val(&self) -> X;

    fn set_val(&mut self, val: X);

    fn apply(&self, adj: SE3DualAdjoint<T>) -> X{
        adj * self.get_val()
    }

    fn apply_inplace(&mut self, adj: SE3DualAdjoint<T>) {
        self.set_val(adj * self.get_val());
    }

    fn apply_iso(&self, iso: SE3<T>) -> X {
        self.apply(SE3DualAdjoint::<T>::from(iso))
    }

    fn apply_iso_inplace(&mut self, iso: SE3<T>) {
        self.apply_inplace(SE3DualAdjoint::<T>::from(iso))
    }
}

impl<T: na::SimdRealField> std::ops::Mul<se3<T>> for SE3DualAdjoint<T>
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    type Output = se3<T>;
    fn mul(self, rhs: se3<T>) -> se3<T> {
        se3::<T> { val: self.val * rhs.val }
    }
}

impl<T: na::SimdRealField> std::ops::Mul<na::Matrix6<T>> for SE3DualAdjoint<T>
    where T::Element: na::SimdRealField, T: Copy, T: na::RealField
{
    type Output = na::Matrix6<T>;
    fn mul(self, rhs: na::Matrix6<T>) -> na::Matrix6<T> {
        let adj = SE3Adjoint::from(self);
        self.val * rhs * adj.val
    }
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn AdT_is_dAdT_transpose() {
        let xyz = na::Vector3::new(1.3, 0.7, -0.4);
        let axis = na::UnitVector3::<f32>::new_unchecked(na::Vector3::z());
        let rot = SO3::from_rotation(na::Rotation3::from_axis_angle(&axis, std::f32::consts::FRAC_PI_3));
        let iso = SE3::from_so3_and_vector(rot, xyz);
        let AdT = SE3Adjoint::from(iso.clone());
        let dAdT = SE3DualAdjoint::from(iso);
        assert_eq!(AdT.val.transpose(), dAdT.val);
    }

    #[test]
    fn Ad_identity_is_identity() {
        let iso = na::IsometryMatrix3::<f64>::identity();
        let AdT = SE3Adjoint::from(SE3::from_iso(iso));
        let dAdT = SE3Adjoint::from(SE3::from_iso(iso));
        assert_eq!(AdT.val, na::Matrix6::identity());
        assert_eq!(dAdT.val, na::Matrix6::identity());
    }
}