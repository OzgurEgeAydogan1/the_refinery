use sophus::lie as lie;
use nalgebra as na;

use crate::precision::REAL;

pub type RIsometry = lie::Isometry3<REAL, 1>;

pub type RRotation = lie::Rotation3<REAL, 1>;

pub type RVector3 = na::Vector3<REAL>;
pub type RVector6 = na::Vector6<REAL>;

pub type RPoint3 = na::Point3<REAL>;

pub type RMatrix3 = na::Matrix3<REAL>;
pub type RMatrix4 = na::Matrix4<REAL>;
pub type RMatrix6 = na::Matrix6<REAL>;