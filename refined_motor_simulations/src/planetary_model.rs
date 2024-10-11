use std::{marker::PhantomData, usize};
use num_traits::Float;

use refined_core::helpers::HasThreshold;

pub trait RequiredFloat<F>: Float + HasThreshold<F> + std::fmt::Display {}

impl<F : Float + HasThreshold<F> + std::fmt::Display> RequiredFloat<F> for F {}

#[derive(Clone, Copy, Debug)]
pub struct PlanetaryModel<F: RequiredFloat<F> + std::fmt::Display, const NUM_INPUTS : usize> {
    ring_teeth : u16,
    planet_teeth : u16,
    sun_teeth : u16,

    ring_type : MotionType,
    planet_type : MotionType,
    sun_type : MotionType,

    _marker: PhantomData<F>
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum MotionType {
    INPUT,
    OUTPUT,
    FIXED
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

type PlanetaryModelResult<F, const N : usize> = Result<PlanetaryModel<F, N>, InvalidPlanetarySetupError>;

impl<F: RequiredFloat<F>> PlanetaryModel<F, 2> {
    pub fn new_ring_out(ring_teeth : u16, planet_teeth : u16, sun_teeth : u16) -> PlanetaryModelResult<F, 2> {
        PlanetaryModel::<F, 2> {
            ring_teeth,
            planet_teeth,
            sun_teeth,
            ring_type : MotionType::OUTPUT,
            planet_type : MotionType::INPUT,
            sun_type : MotionType::INPUT,
            _marker : PhantomData
        }.is_valid()
    }

    pub fn new_sun_out(ring_teeth : u16, planet_teeth : u16, sun_teeth : u16) -> PlanetaryModelResult<F, 2> {
        PlanetaryModel::<F, 2> {
            ring_teeth,
            planet_teeth,
            sun_teeth,
            ring_type : MotionType::INPUT,
            planet_type : MotionType::INPUT,
            sun_type : MotionType::OUTPUT,
            _marker : PhantomData
        }.is_valid()
    }

    pub fn new_planet_out(ring_teeth : u16, planet_teeth : u16, sun_teeth : u16) -> PlanetaryModelResult<F, 2> {
        PlanetaryModel::<F, 2> {
            ring_teeth,
            planet_teeth,
            sun_teeth,
            ring_type : MotionType::INPUT,
            planet_type : MotionType::OUTPUT,
            sun_type : MotionType::INPUT,
            _marker : PhantomData
        }.is_valid()
    }

    pub fn fix_ring(&self) -> PlanetaryModelResult<F, 1> {
        PlanetaryModel::<F, 1>{
            ring_teeth : self.ring_teeth,
            planet_teeth : self.planet_teeth,
            sun_teeth : self.sun_teeth,
            ring_type : MotionType::FIXED,
            planet_type : self.planet_type,
            sun_type : self.sun_type,
            _marker : PhantomData
        }.is_valid()
    }

    pub fn fix_sun(&self) -> PlanetaryModelResult<F, 1> {
        PlanetaryModel::<F, 1> {
            ring_teeth : self.ring_teeth,
            planet_teeth : self.planet_teeth,
            sun_teeth : self.sun_teeth,
            ring_type : self.ring_type,
            planet_type : self.planet_type,
            sun_type : MotionType::FIXED,
            _marker : PhantomData
        }.is_valid()
    }

    pub fn fix_planet(&self) -> PlanetaryModelResult<F, 1> {
        PlanetaryModel::<F, 1> {
            ring_teeth : self.ring_teeth,
            planet_teeth : self.planet_teeth,
            sun_teeth : self.sun_teeth,
            ring_type : self.ring_type,
            planet_type : MotionType::FIXED,
            sun_type : self.sun_type,
            _marker : PhantomData
        }.is_valid()
    }
}

impl<F: RequiredFloat<F>, const N : usize> PlanetaryModel<F, N> {
    const EPSILON: f64 = 1e-3;

    fn is_valid(&self) -> PlanetaryModelResult<F, N> {
        let valid_gear_ratio = self.ring_teeth == self.sun_teeth + 2 * self.planet_teeth;
        if !valid_gear_ratio || self.ring_teeth == 0 || self.sun_teeth == 0 || self.planet_teeth == 0 {
            return Err(InvalidPlanetarySetupError::InvalidGearRatio);
        }

        let mut n_outputs : usize = 0;
        let mut n_inputs : usize = 0;

        let mut count_enum = |val : &MotionType| {
            match val {
                MotionType::INPUT => n_inputs += 1,
                MotionType::OUTPUT => n_outputs += 1,
                MotionType::FIXED => {}
            }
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

    fn vel_planets(&self, omega_r : F, omega_s : F) -> F {
        assert!(self.planet_type == MotionType::OUTPUT);
        let r = F::from(self.ring_teeth).unwrap();
        let s = F::from(self.sun_teeth).unwrap();
        (omega_r * r + omega_s * s) / (r + s)
    }

    fn vel_sun(&self, omega_r : F, omega_p : F) -> F {
        assert!(self.sun_type == MotionType::OUTPUT);
        let r = F::from(self.ring_teeth).unwrap();
        let s = F::from(self.sun_teeth).unwrap();
        (omega_p * (r + s) - omega_r * r) / s
    }

    fn vel_ring(&self, omega_p : F, omega_s : F) -> F {
        assert!(self.ring_type == MotionType::OUTPUT);
        let r = F::from(self.ring_teeth).unwrap();
        let s = F::from(self.sun_teeth).unwrap();
        (omega_p * (r + s) - omega_s * r) / s
    }

    pub fn torque_ring(&self, omega_r : F, omega_p : F, omega_s : F, tau_p : F, tau_s : F, tau_acc : F) -> F {
        let limit = F::from(Self::EPSILON).unwrap();
        let om_r = omega_r.threshold(limit);
        let om_p = omega_p.threshold(limit);
        let om_s = omega_s.threshold(limit);
        (tau_p * om_p + tau_s * om_s - tau_acc) / om_r
    }

    pub fn torque_planets(&self, omega_r : F, omega_p : F, omega_s : F, tau_r : F, tau_s : F, tau_acc : F) -> F {
        let limit = F::from(Self::EPSILON).unwrap();
        let om_r = omega_r.threshold(limit);
        let om_p = omega_p.threshold(limit);
        let om_s = omega_s.threshold(limit);
        println!("om_r: {om_r} / {omega_r}, om_p: {om_p} / {omega_p}, om_s: {om_s} / {omega_s}, tau_r: {tau_r}, tau_s: {tau_s}");
        (tau_r * om_r + tau_s * om_s - tau_acc) / om_p
    }

    pub fn torque_sun(&self, omega_r : F, omega_p : F, omega_s : F, tau_r : F, tau_p : F, tau_acc : F) -> F {
        let limit = F::from(Self::EPSILON).unwrap();
        let om_r = omega_r.threshold(limit);
        let om_p = omega_p.threshold(limit);
        let om_s = omega_s.threshold(limit);
        (tau_r * om_r + tau_p * om_p - tau_acc) / om_s
    }

    pub fn output_torque(&self, omega_r : F, omega_p : F, omega_s : F, tau_outer : F, tau_inner : F) -> F {
        self.output_torque_with_inertial_term(omega_r, omega_p, omega_s, tau_outer, tau_inner, F::zero())
    }

    pub fn output_torque_with_inertial_term(&self, omega_r : F, omega_p : F, omega_s : F, tau_outer : F, tau_inner : F, tau_acc : F) -> F {
        if self.ring_type == MotionType::OUTPUT {
            self.torque_ring(omega_r, omega_p, omega_s, tau_outer, tau_inner, tau_acc)
        }
        else if self.planet_type == MotionType::OUTPUT {
            self.torque_planets(omega_r, omega_p, omega_s, tau_outer, tau_inner, tau_acc)
        }
        else {
            self.torque_sun(omega_r, omega_p, omega_s, tau_outer, tau_inner, tau_acc)
        }
    }
}

impl<F: RequiredFloat<F>> PlanetaryModel<F, 1> {
    pub fn velocity(&self, input_vel : F) -> F {
        if self.planet_type == MotionType::OUTPUT {
            if self.sun_type == MotionType::INPUT { return self.vel_planets(F::zero(), input_vel) }
            else { return self.vel_planets(input_vel, F::zero()) }
        }
        else if self.sun_type == MotionType::OUTPUT {
            if self.planet_type == MotionType::INPUT { return self.vel_sun(F::zero(), input_vel) }
            else { return self.vel_sun(input_vel, F::zero()) }
        }
        else {
            if self.sun_type == MotionType::INPUT { return self.vel_ring(F::zero(), input_vel) }
            else { return self.vel_ring(input_vel, F::zero()) }
        }
    }

    pub fn torque_with_inertial_term(&self, input_vel : F, input_torque : F, output_acc_torque : F) -> F {
        let out_vel = self.velocity(input_vel);
        if self.ring_type == MotionType::INPUT {
            if self.planet_type == MotionType::OUTPUT { return self.torque_planets(input_vel, out_vel, F::zero(), input_torque, F::zero(), output_acc_torque) }
            else { return self.torque_sun(input_vel, F::zero(), out_vel, input_torque, F::zero(), output_acc_torque) }
        }
        else if self.planet_type == MotionType::INPUT {
            if self.sun_type == MotionType::OUTPUT { return self.torque_sun(F::zero(), input_vel, out_vel, F::zero(), input_torque, output_acc_torque) }
            else { return self.torque_ring(out_vel, input_vel, F::zero(), input_torque, F::zero(), output_acc_torque) }
        }
        else {
            if self.ring_type == MotionType::OUTPUT { return self.torque_ring(out_vel, F::zero(), input_vel, F::zero(), input_torque, output_acc_torque) }
            else { return self.torque_planets(F::zero(), out_vel, input_vel, F::zero(), input_torque, output_acc_torque) }
        }
    }

    pub fn torque(&self, input_vel : F, input_torque : F) -> F {
        self.torque_with_inertial_term(input_vel, input_torque, F::zero())
    }
}

impl<F: RequiredFloat<F>> PlanetaryModel<F, 2> {
    pub fn velocity(&self, outer_vel : F, inner_vel : F) -> F {
        if self.sun_type == MotionType::OUTPUT {
            return self.vel_sun(outer_vel, inner_vel)
        }
        else if self.planet_type == MotionType::OUTPUT {
            return self.vel_planets(outer_vel, inner_vel)
        }
        else {
            return self.vel_ring(outer_vel, inner_vel)
        }
    }

    pub fn torque_with_inertial_term(&self, outer_vel : F, inner_vel : F, outer_torque : F, inner_torque : F, output_acc_torque : F) -> F {
        let vel_output = self.velocity(outer_vel, inner_vel);
        if self.ring_type == MotionType::OUTPUT {
            return self.torque_ring(vel_output, outer_vel, inner_vel, outer_torque, inner_torque, output_acc_torque)
        }
        else if self.planet_type == MotionType::OUTPUT {
            return self.torque_planets(outer_vel, vel_output, inner_vel, outer_torque, inner_torque, output_acc_torque)
        }
        else {
            return self.torque_sun(outer_vel, inner_vel, vel_output, outer_torque, inner_torque, output_acc_torque)
        }
    }

    pub fn torque(&self, outer_vel : F, inner_vel : F, outer_torque : F, inner_torque : F) -> F {
        self.torque_with_inertial_term(outer_vel, inner_vel, outer_torque, inner_torque, F::zero())
    }
}

#[cfg(test)]
mod tests {
    use crate::{planetary_model::MotionType, InvalidPlanetarySetupError};

    use super::PlanetaryModel;

    #[test]
    fn builds_correct() {
        let ring_teeth = 72;
        let sun_teeth = 24;
        let planet_teeth = 24;
        let _ring: PlanetaryModel<f32, 2> = PlanetaryModel::new_ring_out(ring_teeth, planet_teeth, sun_teeth).unwrap();
        assert_eq!(_ring.ring_type, MotionType::OUTPUT);
        assert_eq!(_ring.planet_type, MotionType::INPUT);
        assert_eq!(_ring.sun_type, MotionType::INPUT);
        let _planet: PlanetaryModel<f32, 2> = PlanetaryModel::new_planet_out(ring_teeth, planet_teeth, sun_teeth).unwrap();
        assert_eq!(_planet.ring_type, MotionType::INPUT);
        assert_eq!(_planet.planet_type, MotionType::OUTPUT);
        assert_eq!(_planet.sun_type, MotionType::INPUT);
        let _sun: PlanetaryModel<f64, 2> = PlanetaryModel::new_sun_out(ring_teeth, planet_teeth, sun_teeth).unwrap();
        assert_eq!(_sun.ring_type, MotionType::INPUT);
        assert_eq!(_sun.planet_type, MotionType::INPUT);
        assert_eq!(_sun.sun_type, MotionType::OUTPUT);

        assert_eq!(_ring.fix_ring().err().unwrap(), InvalidPlanetarySetupError::InvalidOutputCount);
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
        assert_eq!(_sun.fix_sun().err().unwrap(), InvalidPlanetarySetupError::InvalidOutputCount);
        let _sun_f_planet = _sun.fix_planet().unwrap();
        assert_eq!(_sun_f_planet.ring_type, MotionType::INPUT);
        assert_eq!(_sun_f_planet.planet_type, MotionType::FIXED);
        assert_eq!(_sun_f_planet.sun_type, MotionType::OUTPUT);
        assert_eq!(_planet.fix_planet().err().unwrap(), InvalidPlanetarySetupError::InvalidOutputCount);
    }

    #[test]
    fn invalid_ratio() {
        assert_eq!(PlanetaryModel::<f64, 2>::new_planet_out(12, 2, 2).err().unwrap(), InvalidPlanetarySetupError::InvalidGearRatio);
        assert_eq!(PlanetaryModel::<f32, 2>::new_planet_out(72, 24, 0).err().unwrap(), InvalidPlanetarySetupError::InvalidGearRatio);
        assert_eq!(PlanetaryModel::<f32, 2>::new_planet_out(0, 0, 0).err().unwrap(), InvalidPlanetarySetupError::InvalidGearRatio);
    }

    #[test]
    fn sun_input_ring_fixed() {
        let ring_teeth = 72;
        let planet_teeth = 24;
        let sun_teeth = 24;
        let sun_input_ring_fixed : PlanetaryModel::<f32, 1> = PlanetaryModel::new_planet_out(ring_teeth, planet_teeth, sun_teeth).unwrap().fix_ring().unwrap();
        let input_velocity = 12.2;
        let expected_ratio = 1. + (f32::from(ring_teeth) / f32::from(sun_teeth));
        let expected_output_velocity = input_velocity / expected_ratio;
        assert_eq!(sun_input_ring_fixed.vel_planets(0., input_velocity), expected_output_velocity);
        assert_eq!(sun_input_ring_fixed.velocity(input_velocity), expected_output_velocity);
        let input_torque = 12.2;
        let expected_output_torque = input_torque * expected_ratio;
        assert_eq!(sun_input_ring_fixed.torque(input_velocity, input_torque), expected_output_torque);
        // This is kind of a singularity point, it depends how the spring system behaves, but if the ring is FIXED we should get the same result as expected_output_torque
        let _expected_output_torque_at_zero_velocity = input_torque;
        assert_eq!(sun_input_ring_fixed.torque(0., input_torque), expected_output_torque);
    }
}