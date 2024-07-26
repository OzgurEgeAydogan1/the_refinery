use nalgebra as na;

pub fn skew<T>(v: na::Vector3<T>) -> na::Matrix3<T>
    where T: na::SimdRealField, T: Copy
{
    na::Matrix3::<T>::new(T::zero(),      -v.z,       v.y,
                                v.z, T::zero(),      -v.x,
                               -v.y,       v.x, T::zero())
}

#[cfg(test)]
mod test {
    use super::*;

    #[test]
    fn skew_is_skew_symmetric() {
        let xyz = na::Vector3::new(0.1, 0.4, -0.5);
        let skew_xyz = skew(xyz.clone());
        assert_eq!(-skew_xyz.clone(), skew_xyz.transpose());
        assert_eq!(skew_xyz[(0, 1)], -xyz.z);
        assert_eq!(skew_xyz[(0, 2)],  xyz.y);
        assert_eq!(skew_xyz[(1, 2)], -xyz.x);
        assert_eq!(skew_xyz.diagonal(), na::Vector3::zeros());
    }

    #[test]
    fn skew_vec_is_cross_product() {
        let v1 = na::Vector3::new(1.8, -18.14, 2.9914);
        let v2 = na::Vector3::new(18.12, -12.4251, -0.1);
        let skew_1 = skew(v1.clone());
        let v1_cross_v2 = v1.cross(&v2);
        let skew_v2 = skew_1 * v2;
        assert_eq!(v1_cross_v2, skew_v2);
    }
}