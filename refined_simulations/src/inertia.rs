use nalgebra as na;
use sophus::eframe::glow::MAX_WIDTH;
use sophus::prelude::IsTranslationProductGroup;
extern crate rand;

use refined_core as core;
use core::conversions as conversions;
use core::{REAL, RIsometry, RRotation, RVector3, RMatrix3, RMatrix6};
use std::fmt::{format, Display};
use conversions::FromUrdf;

use rand::Rng;


#[derive(Clone, Copy, Debug)]
pub struct Inertia {
    data: RMatrix3,
}

impl Inertia {
    pub(crate) fn new_random() -> Inertia {
        let mut rng = rand::thread_rng();
        let ixx : REAL = rng.random();
        let iyy : REAL = rng.random();
        let izz : REAL = rng.random();
        let ixy : REAL = rng.random::<REAL>() * 2e-3 - 1e-3;
        let ixz : REAL = rng.random::<REAL>() * 2e-3 - 1e-3;
        let iyz : REAL = rng.random::<REAL>() * 2e-3 - 1e-3;

        Inertia {
            data: RMatrix3::new(ixx, ixy, ixz,
                                   ixy, iyy, iyz,
                                   ixz, iyz, izz)
        }
    }
}

impl Display for Inertia {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let strings: Vec<Vec<String>> = (0..3).map(|i| {
            (0..3).map(|j| self.data[(i, j)].to_string()).collect()
        }).collect();

        let max_width = strings.iter().flatten().map(|s| s.len()).max().unwrap_or(0);

        let mut formatted_matrix = String::new();
        for row in strings {
            let formatted_row: Vec<String> = row.iter()
                .map(|s| format!("{:>width$}", s, width=max_width))
                .collect();
            formatted_matrix.push_str(&formatted_row.join(", "));
            formatted_matrix.push('\n');
        }
        write!(f, "{}", formatted_matrix)
    }
}

#[derive(Clone, Copy, Debug)]
pub struct GeneralisedInertia {
    data: RMatrix6,
    mass: REAL,
}

impl GeneralisedInertia
{
    pub fn get_inertia_33(&self) -> Inertia {
        Inertia {
            data: self.data.fixed_view::<3, 3>(0, 0).into(),
        }
    }

    pub fn get_mass(&self) -> REAL {
        self.mass
    }

    pub fn from_inertia_and_mass(i33 : &Inertia, mass : REAL) -> Self {
        let mut inertia = GeneralisedInertia {
            data : RMatrix6::zeros(),
            mass : mass,
        };
        let mass_matrix = RMatrix3::from_diagonal_element(mass);
        inertia.data.fixed_view_mut::<3, 3>(0, 0).copy_from(&i33.data);
        inertia.data.fixed_view_mut::<3, 3>(3, 3).copy_from(&mass_matrix);
        inertia
    }

    pub fn from_inertia_mass_and_transform(i33: &Inertia, mass: REAL, com: &RIsometry) -> Self {
        // Equations from: http://www.cs.cmu.edu/~junggon/tools/liegroupdynamics.pdf
        let mut inertia = GeneralisedInertia {
            data : RMatrix6::zeros(),
            mass : mass,
        };
        let rot : RMatrix3 = com.rotation().matrix();
        // Slight abuse of notation here, but the functionality is identitcal
        let skew_p : RMatrix3 = RRotation::hat(&com.translation());
        let top_left : RMatrix3 =
            rot * i33.data * rot.transpose() + mass * skew_p.transpose() * skew_p;
        let top_right : RMatrix3 = mass * skew_p;
        let bot_left : RMatrix3 = mass * skew_p.transpose();
        let bot_right : RMatrix3 = RMatrix3::from_diagonal_element(mass);
        inertia.data.fixed_view_mut::<3, 3>(0, 0).copy_from(&top_left);
        inertia.data.fixed_view_mut::<3, 3>(0, 3).copy_from(&top_right);
        inertia.data.fixed_view_mut::<3, 3>(3, 0).copy_from(&bot_left);
        inertia.data.fixed_view_mut::<3, 3>(3, 3).copy_from(&bot_right);
        inertia
    }

    pub(crate) fn new_random_at_com() -> Self {
        let mut rng = rand::thread_rng();
        let mass : REAL = rng.random();

        let i33 = Inertia::new_random();
        Self::from_inertia_and_mass(&i33, mass)
    }
}

impl Display for GeneralisedInertia {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let mut formatted_string = String::new();
        formatted_string.push_str("Inertia:\n");
        formatted_string.push_str(&core::formatting::indent_lines(&self.get_inertia_33().to_string(), 2));
        formatted_string.push_str(&format!("Mass: {}\n", self.mass));
        write!(f, "{}", formatted_string)
    }
}

pub(crate) trait CanTransformGeneralisedInertia {
    fn act(&self, other : &GeneralisedInertia) -> GeneralisedInertia;
}

impl CanTransformGeneralisedInertia for RIsometry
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

core::impl_from_urdf!(urdf_rs::Inertia, Inertia, |urdf_member: &urdf_rs::Inertia| {
    Inertia {
        data: RMatrix3::new(urdf_member.ixx, urdf_member.ixy, urdf_member.ixz,
                                urdf_member.ixy, urdf_member.iyy, urdf_member.iyz,
                                urdf_member.ixz, urdf_member.iyz, urdf_member.izz),
    }
});

core::impl_from_urdf!(urdf_rs::Inertial, GeneralisedInertia, |urdf_member : &urdf_rs::Inertial| {
    let i33 : Inertia = (&urdf_member.inertia).into();
    let mass : REAL = urdf_member.mass.value;
    let com : RIsometry = RIsometry::from_urdf(&urdf_member.origin);
    Self::from_inertia_mass_and_transform(&i33, mass, &com)
});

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
        let trans : RVector3 = RVector3::new(0.2, 0.4, -0.8);
        let rot = RRotation::exp(&RVector3::new(0.1, -0.3, 0.2));
        let com_tf = RIsometry::from_translation_and_rotation(&trans, &rot);

        let i66_constructed = GeneralisedInertia::from_inertia_mass_and_transform(
            &i66.get_inertia_33(), i66.mass, &com_tf);
        let i66_transformed = com_tf.act(&i66);

        // Top left
        assert_near!(i66_constructed.data.fixed_view::<3, 3>(0, 0).clone_owned(),
                     i66_transformed.data.fixed_view::<3, 3>(0, 0).clone_owned(),
                     RMatrix3::from_element(1e-6));
        // Top right
        assert_near!(i66_constructed.data.fixed_view::<3, 3>(0, 3).clone_owned(),
                     i66_transformed.data.fixed_view::<3, 3>(0, 3).clone_owned(),
                     RMatrix3::from_element(1e-6));
        // Bot left
        assert_near!(i66_constructed.data.fixed_view::<3, 3>(3, 0).clone_owned(),
                     i66_transformed.data.fixed_view::<3, 3>(3, 0).clone_owned(),
                     RMatrix3::from_element(1e-6));
        // Bot right
        assert_near!(i66_constructed.data.fixed_view::<3, 3>(3, 3).clone_owned(),
                     i66_transformed.data.fixed_view::<3, 3>(3, 3).clone_owned(),
                     RMatrix3::from_element(1e-6));
    }
}