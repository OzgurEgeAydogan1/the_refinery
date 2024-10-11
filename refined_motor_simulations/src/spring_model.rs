use num_traits::Float;

pub struct SpringModel<F>
    where F: Float
{
    spring_constant : F,
    min_extension : F,
    max_extension : F,
    current_extension : F,
    zero_force : F,
}

impl<F: Float> SpringModel<F>
{
    pub fn new(spring_constant : F, min : F, max : F) -> Self {
        SpringModel {
            spring_constant : spring_constant,
            min_extension : min,
            max_extension : max,
            current_extension : min,
            zero_force : F::zero(),
        }
    }

    pub fn new_with_min_force(spring_constant : F, min : F, max : F, min_force : F) -> Self {
        SpringModel {
            spring_constant: spring_constant,
            min_extension: min,
            max_extension: max,
            current_extension: min,
            zero_force: min_force
        }
    }

    pub fn pos(&self) -> F {
        self.current_extension
    }

    pub fn set_pos(&mut self, pos : F) {
        self.current_extension = pos.clamp(self.min_extension, self.max_extension);
    }

    pub fn k(&self) -> F {
        self.spring_constant
    }

    pub fn min(&self) -> F {
        self.min_extension
    }

    pub fn max(&self) -> F {
        self.max_extension
    }

    pub fn force(&self) -> F {
        (self.current_extension - self.min_extension) * self.spring_constant + self.zero_force
    }
}

#[cfg(test)]
mod tests {
    use super::SpringModel;

    #[test]
    fn hookes_law() {
        let k : f32 = 10.;
        let min : f32 = 0.;
        let max : f32 = 10.;
        let mut model = SpringModel::new(k, min, max);

        let mut pos = 0.3;
        model.set_pos(pos);
        assert_eq!(model.pos(), pos);
        assert_eq!(model.force(), k * pos);
        pos = 6.5;
        model.set_pos(pos);
        assert_eq!(model.pos(), pos);
        assert_eq!(model.force(), k * pos);
        model.set_pos(min);
        assert_eq!(model.pos(), min);
        assert_eq!(model.force(), 0.);
        model.set_pos(max);
        assert_eq!(model.pos(), max);
        assert_eq!(model.force(), k * (max - min));
    }

    #[test]
    fn pre_wound() {
        let k : f64 = 5.;
        let min : f64 = 0.3;
        let max : f64 = 27.8;
        let min_f : f64 = 10.2;
        let mut model = SpringModel::new_with_min_force(k, min, max, min_f);

        let pos : f64 = 17.;
        model.set_pos(pos);
        assert_eq!(model.pos(), pos);
        assert_eq!(model.force(), k * (pos - min) + min_f);
        model.set_pos(min);
        assert_eq!(model.pos(), min);
        assert_eq!(model.force(), min_f);
        model.set_pos(max);
        assert_eq!(model.pos(), max);
        assert_eq!(model.force(), min_f + k * (max - min));
    }

    #[test]
    fn respect_limits() {
        let k = 17.;
        let min = 0.5;
        let max = 0.83;
        let mut model = SpringModel::new(k, min, max);

        assert_eq!(model.pos(), min);
        model.set_pos(min - 0.2);
        assert_eq!(model.pos(), min);
        model.set_pos(max + 0.4);
        assert_eq!(model.pos(), max);
    }
}