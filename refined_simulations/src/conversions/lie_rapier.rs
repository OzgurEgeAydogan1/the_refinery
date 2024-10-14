use core::panic;

use nalgebra::{RealField, SimdRealField, SimdValue};
use ::nalgebra as na;
use refined_core::*;
use simba::scalar::SubsetOf;
use sophus::lie::traits::IsTranslationProductGroup;

pub trait ConvertLieToRapier<T> {
    fn to_rapier(&self) -> T;
}

pub trait ConvertRapierToLie<T> {
    fn to_lie(&self) -> T;
}

trait ConvenientFloat : SimdRealField + RealField + SubsetOf<REAL> + Copy + Into<REAL>
    where <Self as SimdValue>::Element: SimdRealField
{}

impl ConvenientFloat for f32 {}
impl ConvenientFloat for f64 {}

impl<F: ConvenientFloat> ConvertRapierToLie<RVector3> for rapier3d::na::Translation3<F>
{
    fn to_lie(&self) -> RVector3 {
        RVector3::new(self.x.into(), self.y.into(), self.z.into())
    }
}

impl<F: ConvenientFloat> ConvertLieToRapier<rapier3d::na::Vector3<F>> for RVector3
{
    fn to_rapier(&self) -> rapier3d::na::Vector3<F> {
        na::convert_unchecked(*self)
    }
}

impl<F: ConvenientFloat> ConvertRapierToLie<RRotation> for rapier3d::na::Rotation3<F>
{
    fn to_lie(&self) -> RRotation {
        let m_matrix: RMatrix3 = na::convert(self.matrix().clone());
        let rotation: RRotation = match RRotation::try_from_mat(&m_matrix) {
            Some(matrix) => matrix,
            None => panic!("Failed to convert {} to a rotation matrix", m_matrix)
        };
        rotation
    }
}

impl<F: ConvenientFloat> ConvertLieToRapier<rapier3d::na::UnitQuaternion<F>> for RRotation
{
    fn to_rapier(&self) -> rapier3d::na::UnitQuaternion<F> {
        rapier3d::na::UnitQuaternion::from_rotation_matrix(&rapier3d::na::Rotation3::from_matrix(&self.matrix()).cast())
    }
}

impl<F: ConvenientFloat> ConvertRapierToLie<RIsometry> for rapier3d::na::Isometry3<F>
{
    fn to_lie(&self) -> RIsometry {
        let m_rot = self.rotation.clone().to_rotation_matrix();
        RIsometry::from_translation_and_rotation(&self.translation.to_lie(), &m_rot.to_lie())
    }
}

impl<F: ConvenientFloat> ConvertLieToRapier<rapier3d::na::Isometry3<F>> for RIsometry
{
    fn to_rapier(&self) -> rapier3d::na::Isometry3<F> {
        rapier3d::na::Isometry3 {
            rotation: self.rotation().to_rapier(),
            translation: self.translation().to_rapier().into()
        }
    }
}