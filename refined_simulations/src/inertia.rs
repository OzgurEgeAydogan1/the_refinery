extern crate nalgebra as na;
use sophus::lie as lie;
use sophus::prelude::IsTranslationProductGroup;
extern crate rand;

use crate::precision::REAL;

use rand::Rng;

pub(crate) struct Inertia {
    data: na::Matrix3<REAL>,
}

impl Inertia {
    fn new_random() -> Inertia {
        let mut rng = rand::thread_rng();
        let ixx : REAL = rng.random();
        let iyy : REAL = rng.random();
        let izz : REAL = rng.random();
        let ixy : REAL = rng.random::<REAL>() * 2e-3 - 1e-3;
        let ixz : REAL = rng.random::<REAL>() * 2e-3 - 1e-3;
        let iyz : REAL = rng.random::<REAL>() * 2e-3 - 1e-3;

        Inertia {
            data: na::Matrix3::new(ixx, ixy, ixz,
                                   ixy, iyy, iyz,
                                   ixz, iyz, izz)
        }
    }
}

pub(crate) struct GeneralisedInertia {
    data: na::Matrix6<REAL>,
    mass: REAL,
}

impl GeneralisedInertia
{
    fn get_inertia_33(&self) -> Inertia {
        Inertia {
            data: self.data.fixed_view::<3, 3>(0, 0).into(),
        }
    }

    fn from_inertia_and_mass(i33 : &Inertia, mass : REAL) -> Self {
        let mut inertia = GeneralisedInertia {
            data : na::Matrix6::zeros(),
            mass : mass,
        };
        let mass_matrix = na::Matrix3::from_diagonal_element(mass);
        inertia.data.fixed_view_mut::<3, 3>(0, 0).copy_from(&i33.data);
        inertia.data.fixed_view_mut::<3, 3>(3, 3).copy_from(&mass_matrix);
        inertia
    }

    fn from_inertia_mass_and_transform(i33: &Inertia, mass: REAL, com: &lie::Isometry3<REAL, 1>) -> Self {
        // Equations from: http://www.cs.cmu.edu/~junggon/tools/liegroupdynamics.pdf
        let mut inertia = GeneralisedInertia {
            data : na::Matrix6::zeros(),
            mass : mass,
        };
        let rot : na::Matrix3<REAL> = com.rotation().matrix();
        // Slight abuse of notation here, but the functionality is identitcal
        let skew_p : na::Matrix3<REAL> = lie::Rotation3::<REAL,1>::hat(&com.translation());
        let top_left : na::Matrix3<REAL> =
            rot * i33.data * rot.transpose() + mass * skew_p.transpose() * skew_p;
        let top_right : na::Matrix3<REAL> = mass * skew_p;
        let bot_left : na::Matrix3<REAL> = mass * skew_p.transpose();
        let bot_right : na::Matrix3<REAL> = na::Matrix3::from_diagonal_element(mass);
        inertia.data.fixed_view_mut::<3, 3>(0, 0).copy_from(&top_left);
        inertia.data.fixed_view_mut::<3, 3>(0, 3).copy_from(&top_right);
        inertia.data.fixed_view_mut::<3, 3>(3, 0).copy_from(&bot_left);
        inertia.data.fixed_view_mut::<3, 3>(3, 3).copy_from(&bot_right);
        inertia
    }

    fn new_random_at_com() -> Self {
        let mut rng = rand::thread_rng();
        let mass : REAL = rng.random();

        let i33 = Inertia::new_random();
        Self::from_inertia_and_mass(&i33, mass)
    }
}

pub(crate) trait CanTransformGeneralisedInertia {
    fn act(&self, other : &GeneralisedInertia) -> GeneralisedInertia;
}

impl CanTransformGeneralisedInertia for lie::Isometry3<REAL, 1>
{
    fn act(&self, other : &GeneralisedInertia) -> GeneralisedInertia {
        let adj : na::Matrix6<REAL> = self.adj().into();
        println!("{}", adj);
        GeneralisedInertia{
            // Sophus stores rotation-second, so the order of operations is reversed compared to
            // http://www.cs.cmu.edu/~junggon/tools/liegroupdynamics.pdf
            data: adj * other.data * adj.transpose(),
            mass: other.mass
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    use all_asserts::*;

    #[test]
    fn construction() {
        let i33 = Inertia::new_random();
        let mass = 0.33;
        let i66 = GeneralisedInertia::from_inertia_and_mass(&i33, mass);
        assert_eq!(i66.get_inertia_33().data, i33.data);
        assert_eq!(i66.mass, mass);
    }

    #[test]
    fn transform() {
        let i66 = GeneralisedInertia::new_random_at_com();
        let trans : na::Vector3<REAL> = na::Vector3::new(0.2, 0.4, -0.8);
        let rot = lie::Rotation3::exp(&na::Vector3::new(0.1, -0.3, 0.2));
        let com_tf = lie::Isometry3::<REAL, 1>::from_translation_and_rotation(&trans, &rot);

        let i66_constructed = GeneralisedInertia::from_inertia_mass_and_transform(
            &i66.get_inertia_33(), i66.mass, &com_tf);
        let i66_transformed = com_tf.act(&i66);

        // Top left
        assert_near!(i66_constructed.data.fixed_view::<3, 3>(0, 0).clone_owned(),
                     i66_transformed.data.fixed_view::<3, 3>(0, 0).clone_owned(),
                     na::Matrix3::from_element(1e-6));
        // Top right
        assert_near!(i66_constructed.data.fixed_view::<3, 3>(0, 3).clone_owned(),
                     i66_transformed.data.fixed_view::<3, 3>(0, 3).clone_owned(),
                     na::Matrix3::from_element(1e-6));
        // Bot left
        assert_near!(i66_constructed.data.fixed_view::<3, 3>(3, 0).clone_owned(),
                     i66_transformed.data.fixed_view::<3, 3>(3, 0).clone_owned(),
                     na::Matrix3::from_element(1e-6));
        // Bot right
        assert_near!(i66_constructed.data.fixed_view::<3, 3>(3, 3).clone_owned(),
                     i66_transformed.data.fixed_view::<3, 3>(3, 3).clone_owned(),
                     na::Matrix3::from_element(1e-6));
    }
}