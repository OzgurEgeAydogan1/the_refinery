pub trait FromUrdf<U> {
    fn from_urdf(urdf_member : &U) -> Self;
}

// Implements both from_urdf<Urdf> and from<Urdf> for Type given a lambda expression conversion function
#[macro_export]
macro_rules! impl_from_urdf {
    ($UrdfItem:ty, $Type:ty, $from_urdf_fn:expr) => {
        impl FromUrdf<$UrdfItem> for $Type {
            fn from_urdf(urdf : &$UrdfItem) -> Self {
                $from_urdf_fn(urdf)
            }
        }

        impl From<&$UrdfItem> for $Type {
            fn from(value: &$UrdfItem) -> Self {
                <$Type as FromUrdf<$UrdfItem>>::from_urdf(value)
            }
        }
    };
}