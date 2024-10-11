use std::ops::Mul;
use num_traits::{Float, Signed};

pub trait HasThreshold<T>
    where Self : Signed + Sized + PartialOrd<T> + Mul<T, Output = Self>
{
    fn threshold(self, limit : T) -> Self {
        if self.abs() < limit {
            self.signum() * limit
        }
        else {
            self
        }
    }
}

impl<T> HasThreshold<T> for T where T : Float + Signed {}

#[cfg(test)]
mod tests {
    use crate::helpers::threshold::HasThreshold;

    #[test]
    fn threshold_f32() {
        const THRESH : f32 = 1e-3;
        let big : f32 = 1.;
        let small : f32 = 1e-6;
        let big_neg: f32 = -1.;
        let small_neg: f32 = -1e-7;
        assert_eq!(big.threshold(THRESH), big);
        assert_eq!(small.threshold(THRESH), THRESH);
        assert_eq!(big_neg.threshold(THRESH), big_neg);
        assert_eq!(small_neg.threshold(THRESH), -THRESH);
    }

    #[test]
    fn threshold_f64() {
        const THRESH : f64 = 1e-5;
        let big : f64 = 1.;
        let small : f64 = 1e-6;
        let big_neg: f64 = -1.;
        let small_neg: f64 = -1e-7;
        assert_eq!(big.threshold(THRESH), big);
        assert_eq!(small.threshold(THRESH), THRESH);
        assert_eq!(big_neg.threshold(THRESH), big_neg);
        assert_eq!(small_neg.threshold(THRESH), -THRESH);
    }
}