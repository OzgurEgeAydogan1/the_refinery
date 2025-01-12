use num_traits::Float;
use std::{marker::PhantomData, usize};

use refined_core::helpers::HasThreshold;

pub trait RequiredFloat<F>: Float + HasThreshold<F> + std::fmt::Display {}

impl<F: Float + HasThreshold<F> + std::fmt::Display> RequiredFloat<F> for F {}

#[derive(Clone, Copy, Debug)]
pub struct PlanetaryModel<F: RequiredFloat<F> + std::fmt::Display, const NUM_INPUTS: usize> {
    ring_teeth: u16,
    planet_teeth: u16,
    sun_teeth: u16,

    ring_type: MotionType,
    planet_type: MotionType,
    sun_type: MotionType,

    _marker: PhantomData<F>,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum MotionType {
    INPUT,
    OUTPUT,
    FIXED,
}

#[derive(Debug, PartialEq)]
pub enum InvalidPlanetarySetupError {
    InvalidInputCount,
    InvalidOutputCount,
    InvalidGearRatio,
}

impl std::fmt::Display for InvalidPlanetarySetupError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(f, "{:?}", self)
    }
}

impl std::error::Error for InvalidPlanetarySetupError {}

type PlanetaryModelResult<F, const N: usize> =
    Result<PlanetaryModel<F, N>, InvalidPlanetarySetupError>;

impl<F: RequiredFloat<F>> PlanetaryModel<F, 2> {
    pub fn new_ring_out(
        ring_teeth: u16,
        planet_teeth: u16,
        sun_teeth: u16,
    ) -> PlanetaryModelResult<F, 2> {
        PlanetaryModel::<F, 2> {
            ring_teeth,
            planet_teeth,
            sun_teeth,
            ring_type: MotionType::OUTPUT,
            planet_type: MotionType::INPUT,
            sun_type: MotionType::INPUT,
            _marker: PhantomData,
        }
        .is_valid()
    }

    pub fn new_sun_out(
        ring_teeth: u16,
        planet_teeth: u16,
        sun_teeth: u16,
    ) -> PlanetaryModelResult<F, 2> {
        PlanetaryModel::<F, 2> {
            ring_teeth,
            planet_teeth,
            sun_teeth,
            ring_type: MotionType::INPUT,
            planet_type: MotionType::INPUT,
            sun_type: MotionType::OUTPUT,
            _marker: PhantomData,
        }
        .is_valid()
    }

    pub fn new_planet_out(
        ring_teeth: u16,
        planet_teeth: u16,
        sun_teeth: u16,
    ) -> PlanetaryModelResult<F, 2> {
        PlanetaryModel::<F, 2> {
            ring_teeth,
            planet_teeth,
            sun_teeth,
            ring_type: MotionType::INPUT,
            planet_type: MotionType::OUTPUT,
            sun_type: MotionType::INPUT,
            _marker: PhantomData,
        }
        .is_valid()
    }

    pub fn fix_ring(&self) -> PlanetaryModelResult<F, 1> {
        PlanetaryModel::<F, 1> {
            ring_teeth: self.ring_teeth,
            planet_teeth: self.planet_teeth,
            sun_teeth: self.sun_teeth,
            ring_type: MotionType::FIXED,
            planet_type: self.planet_type,
            sun_type: self.sun_type,
            _marker: PhantomData,
        }
        .is_valid()
    }

    pub fn fix_sun(&self) -> PlanetaryModelResult<F, 1> {
        PlanetaryModel::<F, 1> {
            ring_teeth: self.ring_teeth,
            planet_teeth: self.planet_teeth,
            sun_teeth: self.sun_teeth,
            ring_type: self.ring_type,
            planet_type: self.planet_type,
            sun_type: MotionType::FIXED,
            _marker: PhantomData,
        }
        .is_valid()
    }

    pub fn fix_planet(&self) -> PlanetaryModelResult<F, 1> {
        PlanetaryModel::<F, 1> {
            ring_teeth: self.ring_teeth,
            planet_teeth: self.planet_teeth,
            sun_teeth: self.sun_teeth,
            ring_type: self.ring_type,
            planet_type: MotionType::FIXED,
            sun_type: self.sun_type,
            _marker: PhantomData,
        }
        .is_valid()
    }
}

impl<F: RequiredFloat<F>, const N: usize> PlanetaryModel<F, N> {
    const EPSILON: f64 = 1e-3;

    fn is_valid(&self) -> PlanetaryModelResult<F, N> {
        let valid_gear_ratio = self.ring_teeth == self.sun_teeth + 2 * self.planet_teeth;
        if !valid_gear_ratio
            || self.ring_teeth == 0
            || self.sun_teeth == 0
            || self.planet_teeth == 0
        {
            return Err(InvalidPlanetarySetupError::InvalidGearRatio);
        }

        let mut n_outputs: usize = 0;
        let mut n_inputs: usize = 0;

        let mut count_enum = |val: &MotionType| match val {
            MotionType::INPUT => n_inputs += 1,
            MotionType::OUTPUT => n_outputs += 1,
            MotionType::FIXED => {}
        };

        count_enum(&self.ring_type);
        count_enum(&self.planet_type);
        count_enum(&self.sun_type);

        if n_outputs != 1 {
            return Err(InvalidPlanetarySetupError::InvalidOutputCount);
        }

        if n_inputs != N {
            return Err(InvalidPlanetarySetupError::InvalidInputCount);
        }
        Ok(*self)
    }

    fn vel_planets(&self, omega_r: F, omega_s: F) -> F {
        assert!(self.planet_type == MotionType::OUTPUT);
        let r = F::from(self.ring_teeth).unwrap();
        let s = F::from(self.sun_teeth).unwrap();
        (omega_r * r + omega_s * s) / (r + s)
    }

    fn vel_sun(&self, omega_r: F, omega_p: F) -> F {
        assert!(self.sun_type == MotionType::OUTPUT);
        let r = F::from(self.ring_teeth).unwrap();
        let s = F::from(self.sun_teeth).unwrap();
        (omega_p * (r + s) - omega_r * r) / s
    }

    fn vel_ring(&self, omega_p: F, omega_s: F) -> F {
        assert!(self.ring_type == MotionType::OUTPUT);
        let r = F::from(self.ring_teeth).unwrap();
        let s = F::from(self.sun_teeth).unwrap();
        (omega_p * (r + s) - omega_s * s) / r
    }

    fn torque_ring(&self, omega_r: F, omega_p: F, omega_s: F, tau_p: F, tau_s: F, tau_acc: F) -> F {
        assert!(
            !omega_r.is_zero(),
            "Singularity when the ring velocity is zero ({}), please sanitise the input",
            omega_r
        );
        (tau_p * omega_p + tau_s * omega_s + tau_acc) / omega_r
    }

    fn torque_planets(
        &self,
        omega_r: F,
        omega_p: F,
        omega_s: F,
        tau_r: F,
        tau_s: F,
        tau_acc: F,
    ) -> F {
        assert!(
            !omega_p.is_zero(),
            "Singularity when the planets velocity is zero ({}), please sanitise the input",
            omega_p
        );
        (tau_r * omega_r + tau_s * omega_s + tau_acc) / omega_p
    }

    fn torque_sun(&self, omega_r: F, omega_p: F, omega_s: F, tau_r: F, tau_p: F, tau_acc: F) -> F {
        assert!(
            !omega_s.is_zero(),
            "Singularity when the sun velocity is zero {}, please sanitise the input",
            omega_s
        );
        (tau_r * omega_r + tau_p * omega_p + tau_acc) / omega_s
    }

    pub fn output_torque(
        &self,
        omega_r: F,
        omega_p: F,
        omega_s: F,
        tau_outer: F,
        tau_inner: F,
    ) -> F {
        self.output_torque_with_inertial_term(
            omega_r,
            omega_p,
            omega_s,
            tau_outer,
            tau_inner,
            F::zero(),
        )
    }

    pub fn output_torque_with_inertial_term(
        &self,
        omega_r: F,
        omega_p: F,
        omega_s: F,
        tau_outer: F,
        tau_inner: F,
        tau_acc: F,
    ) -> F {
        let mut om_r = self.thresh_vel(omega_r, self.ring_type);
        let mut om_p = self.thresh_vel(omega_p, self.planet_type);
        let mut om_s = self.thresh_vel(omega_s, self.sun_type);
        if self.ring_type == MotionType::OUTPUT {
            if om_r != omega_r {
                om_r = self.vel_ring(om_p, om_s);
            }
            self.torque_ring(om_r, om_p, om_s, tau_outer, tau_inner, tau_acc)
        } else if self.planet_type == MotionType::OUTPUT {
            if om_p != omega_p {
                om_p = self.vel_planets(om_r, om_s);
            }
            self.torque_planets(om_r, om_p, om_s, tau_outer, tau_inner, tau_acc)
        } else {
            if om_s != omega_s {
                om_s = self.vel_sun(om_r, om_p);
            }
            self.torque_sun(om_r, om_p, om_s, tau_outer, tau_inner, tau_acc)
        }
    }

    fn thresh_vel(&self, vel: F, motion_type: MotionType) -> F {
        if motion_type == MotionType::FIXED {
            return F::zero();
        }
        let limit = F::from(Self::EPSILON).unwrap();
        vel.threshold(limit)
    }
}

impl<F: RequiredFloat<F>> PlanetaryModel<F, 1> {
    pub fn velocity(&self, input_vel: F) -> F {
        if self.planet_type == MotionType::OUTPUT {
            if self.sun_type == MotionType::INPUT {
                return self.vel_planets(F::zero(), input_vel);
            } else {
                return self.vel_planets(input_vel, F::zero());
            }
        } else if self.sun_type == MotionType::OUTPUT {
            if self.planet_type == MotionType::INPUT {
                return self.vel_sun(F::zero(), input_vel);
            } else {
                return self.vel_sun(input_vel, F::zero());
            }
        } else {
            if self.sun_type == MotionType::INPUT {
                return self.vel_ring(F::zero(), input_vel);
            } else {
                return self.vel_ring(input_vel, F::zero());
            }
        }
    }

    pub fn torque_with_inertial_term(
        &self,
        input_vel: F,
        input_torque: F,
        output_acc_torque: F,
    ) -> F {
        let out_vel = self.velocity(input_vel);
        if self.ring_type == MotionType::INPUT {
            if self.planet_type == MotionType::OUTPUT {
                return self.output_torque_with_inertial_term(
                    input_vel,
                    out_vel,
                    F::zero(),
                    input_torque,
                    F::zero(),
                    output_acc_torque,
                );
            } else {
                return self.output_torque_with_inertial_term(
                    input_vel,
                    F::zero(),
                    out_vel,
                    input_torque,
                    F::zero(),
                    output_acc_torque,
                );
            }
        } else if self.planet_type == MotionType::INPUT {
            if self.sun_type == MotionType::OUTPUT {
                return self.output_torque_with_inertial_term(
                    F::zero(),
                    input_vel,
                    out_vel,
                    F::zero(),
                    input_torque,
                    output_acc_torque,
                );
            } else {
                return self.output_torque_with_inertial_term(
                    out_vel,
                    input_vel,
                    F::zero(),
                    input_torque,
                    F::zero(),
                    output_acc_torque,
                );
            }
        } else {
            if self.ring_type == MotionType::OUTPUT {
                return self.output_torque_with_inertial_term(
                    out_vel,
                    F::zero(),
                    input_vel,
                    F::zero(),
                    input_torque,
                    output_acc_torque,
                );
            } else {
                return self.output_torque_with_inertial_term(
                    F::zero(),
                    out_vel,
                    input_vel,
                    F::zero(),
                    input_torque,
                    output_acc_torque,
                );
            }
        }
    }

    pub fn torque(&self, input_vel: F, input_torque: F) -> F {
        self.torque_with_inertial_term(input_vel, input_torque, F::zero())
    }
}

impl<F: RequiredFloat<F>> PlanetaryModel<F, 2> {
    pub fn velocity(&self, outer_vel: F, inner_vel: F) -> F {
        if self.sun_type == MotionType::OUTPUT {
            return self.vel_sun(outer_vel, inner_vel);
        } else if self.planet_type == MotionType::OUTPUT {
            return self.vel_planets(outer_vel, inner_vel);
        } else {
            return self.vel_ring(outer_vel, inner_vel);
        }
    }

    pub fn torque_with_inertial_term(
        &self,
        outer_vel: F,
        inner_vel: F,
        outer_torque: F,
        inner_torque: F,
        output_acc_torque: F,
    ) -> F {
        let vel_output = self.velocity(outer_vel, inner_vel);
        if self.ring_type == MotionType::OUTPUT {
            return self.output_torque_with_inertial_term(
                vel_output,
                outer_vel,
                inner_vel,
                outer_torque,
                inner_torque,
                output_acc_torque,
            );
        } else if self.planet_type == MotionType::OUTPUT {
            return self.output_torque_with_inertial_term(
                outer_vel,
                vel_output,
                inner_vel,
                outer_torque,
                inner_torque,
                output_acc_torque,
            );
        } else {
            return self.output_torque_with_inertial_term(
                outer_vel,
                inner_vel,
                vel_output,
                outer_torque,
                inner_torque,
                output_acc_torque,
            );
        }
    }

    pub fn torque(&self, outer_vel: F, inner_vel: F, outer_torque: F, inner_torque: F) -> F {
        self.torque_with_inertial_term(outer_vel, inner_vel, outer_torque, inner_torque, F::zero())
    }
}

#[cfg(test)]
mod tests {
    use std::fmt::Debug;

    use crate::{planetary_model::MotionType, InvalidPlanetarySetupError};

    use super::{PlanetaryModel, RequiredFloat};

    use all_asserts::*;

    #[test]
    fn builds_correct() {
        let ring_teeth = 72;
        let sun_teeth = 24;
        let planet_teeth = 24;
        let _ring: PlanetaryModel<f32, 2> =
            PlanetaryModel::new_ring_out(ring_teeth, planet_teeth, sun_teeth).unwrap();
        assert_eq!(_ring.ring_type, MotionType::OUTPUT);
        assert_eq!(_ring.planet_type, MotionType::INPUT);
        assert_eq!(_ring.sun_type, MotionType::INPUT);
        let _planet: PlanetaryModel<f32, 2> =
            PlanetaryModel::new_planet_out(ring_teeth, planet_teeth, sun_teeth).unwrap();
        assert_eq!(_planet.ring_type, MotionType::INPUT);
        assert_eq!(_planet.planet_type, MotionType::OUTPUT);
        assert_eq!(_planet.sun_type, MotionType::INPUT);
        let _sun: PlanetaryModel<f64, 2> =
            PlanetaryModel::new_sun_out(ring_teeth, planet_teeth, sun_teeth).unwrap();
        assert_eq!(_sun.ring_type, MotionType::INPUT);
        assert_eq!(_sun.planet_type, MotionType::INPUT);
        assert_eq!(_sun.sun_type, MotionType::OUTPUT);

        assert_eq!(
            _ring.fix_ring().err().unwrap(),
            InvalidPlanetarySetupError::InvalidOutputCount
        );
        let _ring_f_sun = _ring.fix_sun().unwrap();
        assert_eq!(_ring_f_sun.ring_type, MotionType::OUTPUT);
        assert_eq!(_ring_f_sun.planet_type, MotionType::INPUT);
        assert_eq!(_ring_f_sun.sun_type, MotionType::FIXED);
        let _ring_f_planet = _ring.fix_planet().unwrap();
        assert_eq!(_ring_f_planet.ring_type, MotionType::OUTPUT);
        assert_eq!(_ring_f_planet.planet_type, MotionType::FIXED);
        assert_eq!(_ring_f_planet.sun_type, MotionType::INPUT);

        let _planet_f_ring = _planet.fix_ring().unwrap();
        assert_eq!(_planet_f_ring.ring_type, MotionType::FIXED);
        assert_eq!(_planet_f_ring.planet_type, MotionType::OUTPUT);
        assert_eq!(_planet_f_ring.sun_type, MotionType::INPUT);
        let _planet_f_sun = _planet.fix_sun().unwrap();
        assert_eq!(_planet_f_sun.ring_type, MotionType::INPUT);
        assert_eq!(_planet_f_sun.planet_type, MotionType::OUTPUT);
        assert_eq!(_planet_f_sun.sun_type, MotionType::FIXED);

        let _sun_f_ring = _sun.fix_ring().unwrap();
        assert_eq!(_sun_f_ring.ring_type, MotionType::FIXED);
        assert_eq!(_sun_f_ring.planet_type, MotionType::INPUT);
        assert_eq!(_sun_f_ring.sun_type, MotionType::OUTPUT);
        assert_eq!(
            _sun.fix_sun().err().unwrap(),
            InvalidPlanetarySetupError::InvalidOutputCount
        );
        let _sun_f_planet = _sun.fix_planet().unwrap();
        assert_eq!(_sun_f_planet.ring_type, MotionType::INPUT);
        assert_eq!(_sun_f_planet.planet_type, MotionType::FIXED);
        assert_eq!(_sun_f_planet.sun_type, MotionType::OUTPUT);
        assert_eq!(
            _planet.fix_planet().err().unwrap(),
            InvalidPlanetarySetupError::InvalidOutputCount
        );
    }

    #[test]
    fn invalid_ratio() {
        assert_eq!(
            PlanetaryModel::<f64, 2>::new_planet_out(12, 2, 2)
                .err()
                .unwrap(),
            InvalidPlanetarySetupError::InvalidGearRatio
        );
        assert_eq!(
            PlanetaryModel::<f32, 2>::new_planet_out(72, 24, 0)
                .err()
                .unwrap(),
            InvalidPlanetarySetupError::InvalidGearRatio
        );
        assert_eq!(
            PlanetaryModel::<f32, 2>::new_planet_out(0, 0, 0)
                .err()
                .unwrap(),
            InvalidPlanetarySetupError::InvalidGearRatio
        );
    }

    fn test_fixed_system<F: RequiredFloat<F> + Debug>(
        system: &PlanetaryModel<F, 1>,
        expected_ratio: F,
    ) {
        let eps = F::from(PlanetaryModel::<F, 1>::EPSILON).unwrap();
        let input_velocity = F::from(12.4).unwrap();
        let expected_output_velocity = input_velocity / expected_ratio;
        assert_near!(
            system.velocity(input_velocity),
            expected_output_velocity,
            eps
        );
        let input_torque = F::from(6.8).unwrap();
        let expected_output_torque = input_torque * expected_ratio;
        assert_near!(
            system.torque(input_velocity, input_torque),
            expected_output_torque,
            eps
        );
        // This is kind of a singularity point, it depends how the spring system behaves, but if the ring is FIXED we should get the same result as expected_output_torque
        let _expected_output_torque_at_zero_velocity = input_torque;
        assert_near!(
            system.torque(F::zero(), input_torque),
            expected_output_torque,
            eps
        );
    }

    #[test]
    fn sun_input_ring_fixed() {
        let ring_teeth = 72;
        let planet_teeth = 24;
        let sun_teeth = 24;
        let sun_input_ring_fixed: PlanetaryModel<f32, 1> =
            PlanetaryModel::new_planet_out(ring_teeth, planet_teeth, sun_teeth)
                .unwrap()
                .fix_ring()
                .unwrap();
        let expected_ratio = 1. + (f32::from(ring_teeth) / f32::from(sun_teeth));
        test_fixed_system(&sun_input_ring_fixed, expected_ratio);
    }

    #[test]
    fn sun_input_planets_fixed() {
        let ring_teeth = 94;
        let planet_teeth = 33;
        let sun_teeth = 28;
        let sun_input_planets_fixed: PlanetaryModel<f32, 1> =
            PlanetaryModel::new_ring_out(ring_teeth, planet_teeth, sun_teeth)
                .unwrap()
                .fix_planet()
                .unwrap();
        let expected_ratio = -f32::from(ring_teeth) / f32::from(sun_teeth);
        test_fixed_system(&sun_input_planets_fixed, expected_ratio);
    }

    #[test]
    fn planets_input_ring_fixed() {
        let ring_teeth = 72;
        let planet_teeth = 24;
        let sun_teeth = 24;
        let planets_input_ring_fixed: PlanetaryModel<f32, 1> =
            PlanetaryModel::new_sun_out(ring_teeth, planet_teeth, sun_teeth)
                .unwrap()
                .fix_ring()
                .unwrap();
        let expected_ratio = 1. / (1. + (f32::from(ring_teeth) / f32::from(sun_teeth)));
        test_fixed_system(&planets_input_ring_fixed, expected_ratio);
    }

    #[test]
    fn planets_input_sun_fixed() {
        let ring_teeth = 82;
        let planet_teeth = 24;
        let sun_teeth = 34;
        let planets_input_sun_fixed: PlanetaryModel<f32, 1> =
            PlanetaryModel::new_ring_out(ring_teeth, planet_teeth, sun_teeth)
                .unwrap()
                .fix_sun()
                .unwrap();
        let expected_ratio = f32::from(ring_teeth) / f32::from(ring_teeth + sun_teeth);
        test_fixed_system(&planets_input_sun_fixed, expected_ratio);
    }

    #[test]
    fn ring_input_planets_fixed() {
        let ring_teeth = 72;
        let planet_teeth = 24;
        let sun_teeth = 24;
        let ring_input_planets_fixed: PlanetaryModel<f32, 1> =
            PlanetaryModel::new_sun_out(ring_teeth, planet_teeth, sun_teeth)
                .unwrap()
                .fix_planet()
                .unwrap();
        let expected_ratio = -f32::from(sun_teeth) / f32::from(ring_teeth);
        test_fixed_system(&ring_input_planets_fixed, expected_ratio);
    }

    #[test]
    fn ring_input_sun_fixed() {
        let ring_teeth = 90;
        let planet_teeth = 33;
        let sun_teeth = 24;
        let ring_input_sun_fixed: PlanetaryModel<f32, 1> =
            PlanetaryModel::new_planet_out(ring_teeth, planet_teeth, sun_teeth)
                .unwrap()
                .fix_sun()
                .unwrap();
        let expected_ratio = f32::from(ring_teeth + sun_teeth) / f32::from(ring_teeth);
        test_fixed_system(&ring_input_sun_fixed, expected_ratio);
    }

    #[test]
    fn carrier_output() {
        let ring_teeth = 72;
        let planet_teeth = 24;
        let sun_teeth = 24;
        let system: PlanetaryModel<f64, 2> =
            PlanetaryModel::new_planet_out(ring_teeth, planet_teeth, sun_teeth).unwrap();

        let eps = PlanetaryModel::<f64, 2>::EPSILON;

        // Testing against values taken from https://www.thecatalystis.com/gears/
        // A planetary gear simulator
        let mut sun_speed = 5.;
        let mut ring_speed = -6.;
        let mut carrier_speed = -3.25;
        assert_near!(system.velocity(ring_speed, sun_speed), carrier_speed, eps);

        sun_speed = 0.;
        ring_speed = 5.;
        carrier_speed = 3.75;
        assert_near!(system.velocity(ring_speed, sun_speed), carrier_speed, eps);

        sun_speed = 0.;
        ring_speed = 0.;
        carrier_speed = 0.;
        assert_near!(system.velocity(ring_speed, sun_speed), carrier_speed, eps);

        sun_speed = 12.;
        ring_speed = 12.;
        carrier_speed = 12.;
        assert_near!(system.velocity(ring_speed, sun_speed), carrier_speed, eps);

        sun_speed = 3.;
        ring_speed = 1.;
        carrier_speed = 1.5;
        assert_near!(system.velocity(ring_speed, sun_speed), carrier_speed, eps);

        // Conservatuon of momentum
        let sun_torque = 3.;
        let ring_torque = 7.;
        let power = sun_torque * sun_speed + ring_torque * ring_speed;
        assert_near!(
            system.torque(ring_speed, sun_speed, ring_torque, sun_torque) * carrier_speed - power,
            0.,
            1e-9
        );

        // Edge case
        sun_speed = 0.;
        ring_speed = 0.;
        let sun_torque = 3.;
        let ring_torque = 7.;
        // Check we don't crash
        let carrier_torque = system.torque(ring_speed, sun_speed, ring_torque, sun_torque);
        // Until we break static friction the gear ratio will not apply
        assert_near!(carrier_torque, sun_torque + ring_torque, eps);
    }
}
