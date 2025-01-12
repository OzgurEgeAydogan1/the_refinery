use crate::{PlanetaryModel, RequiredFloat, SpringModel};

pub struct SpringGearboxModel<F: RequiredFloat<F>> {
    gearbox: PlanetaryModel<F, 2>,
    spring: SpringModel<F>,
    spring_torque_ratio: F,
    state: SpringGearboxState<F>,
    ring_inertia: F,
}

#[derive(Clone, Copy, Debug)]
pub struct SpringGearboxState<F: RequiredFloat<F>> {
    spring_pos: F,
    spring_vel: F,
    spring_acc: F,
    ring_pos: F,
    ring_vel: F,
    ring_acc: F,
    carrier_pos: F,
    carrier_vel: F,
    carrier_acc: F,
    sun_pos: F,
    sun_vel: F,
    sun_acc: F,
}

impl<F: RequiredFloat<F>> Default for SpringGearboxState<F> {
    fn default() -> Self {
        SpringGearboxState {
            spring_pos: F::zero(),
            spring_vel: F::zero(),
            spring_acc: F::zero(),
            ring_pos: F::zero(),
            ring_vel: F::zero(),
            ring_acc: F::zero(),
            carrier_pos: F::zero(),
            carrier_vel: F::zero(),
            carrier_acc: F::zero(),
            sun_pos: F::zero(),
            sun_vel: F::zero(),
            sun_acc: F::zero(),
        }
    }
}

impl<F: RequiredFloat<F>> SpringGearboxModel<F> {
    pub fn new(
        ring_teeth: u16,
        planet_teeth: u16,
        sun_teeth: u16,
        ring_inertia: F,
        spring: SpringModel<F>,
        spring_torque_ratio: F,
    ) -> Self {
        let gearbox: PlanetaryModel<F, 2> =
            PlanetaryModel::new_planet_out(ring_teeth, planet_teeth, sun_teeth).unwrap();
        let mut model = SpringGearboxModel {
            gearbox,
            spring,
            spring_torque_ratio,
            ring_inertia,
            state: SpringGearboxState::default(),
        };
        model.state.spring_pos = model.spring.pos();
        model
    }

    pub fn step(&mut self, timestep: F, motor_torque: F, output_inertia: F) {
        let spring_torque = self.spring.force() * self.spring_torque_ratio;
        let inertia_force =
            output_inertia * self.state.carrier_acc + self.ring_inertia * self.state.ring_acc;
        let output_torque = self.gearbox.output_torque_with_inertial_term(
            self.state.ring_vel,
            self.state.carrier_vel,
            self.state.sun_vel,
            spring_torque,
            motor_torque,
            inertia_force,
        );
        self.state.carrier_acc = output_torque / output_inertia;
        self.state.ring_acc = -spring_torque / self.ring_inertia;
    }

    pub fn get_state_copy(&self) -> SpringGearboxState<F> {
        self.state
    }

    pub fn get_state_ref(&self) -> &SpringGearboxState<F> {
        &self.state
    }
}
