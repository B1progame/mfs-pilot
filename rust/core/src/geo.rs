//! Small geodesy helpers, ported from `mfs_pilot/geo.py` (spherical earth).

pub const R_EARTH_M: f64 = 6_371_008.8;
pub const M_PER_FT: f64 = 0.3048;
pub const KT_TO_MS: f64 = 0.514444;

pub fn wrap180(a: f64) -> f64 {
    (a + 180.0).rem_euclid(360.0) - 180.0
}

pub fn wrap360(a: f64) -> f64 {
    a.rem_euclid(360.0)
}

pub fn distance_m(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let (p1, p2) = (lat1.to_radians(), lat2.to_radians());
    let (dp, dl) = (p2 - p1, (lon2 - lon1).to_radians());
    let a = (dp / 2.0).sin().powi(2) + p1.cos() * p2.cos() * (dl / 2.0).sin().powi(2);
    2.0 * R_EARTH_M * a.sqrt().min(1.0).asin()
}

pub fn bearing_deg(lat1: f64, lon1: f64, lat2: f64, lon2: f64) -> f64 {
    let (p1, p2) = (lat1.to_radians(), lat2.to_radians());
    let dl = (lon2 - lon1).to_radians();
    let y = dl.sin() * p2.cos();
    let x = p1.cos() * p2.sin() - p1.sin() * p2.cos() * dl.cos();
    wrap360(y.atan2(x).to_degrees())
}

/// Point reached from (lat, lon) going `dist_m` along `bearing` (degrees true).
pub fn offset(lat: f64, lon: f64, bearing: f64, dist_m: f64) -> (f64, f64) {
    let d = dist_m / R_EARTH_M;
    let b = bearing.to_radians();
    let (p1, l1) = (lat.to_radians(), lon.to_radians());
    let p2 = (p1.sin() * d.cos() + p1.cos() * d.sin() * b.cos()).asin();
    let l2 = l1 + (b.sin() * d.sin() * p1.cos()).atan2(d.cos() - p1.sin() * p2.sin());
    (p2.to_degrees(), (l2.to_degrees() + 540.0).rem_euclid(360.0) - 180.0)
}

/// (east_m, north_m) of a point relative to an origin (fine below 50 km).
pub fn to_local(lat0: f64, lon0: f64, lat: f64, lon: f64) -> (f64, f64) {
    let n = (lat - lat0).to_radians() * R_EARTH_M;
    let e = (lon - lon0).to_radians() * R_EARTH_M * lat0.to_radians().cos();
    (e, n)
}

/// (along_m, cross_m) relative to a course line; cross > 0 is right of the course.
pub fn along_cross(lat0: f64, lon0: f64, course_deg: f64, lat: f64, lon: f64) -> (f64, f64) {
    let (e, n) = to_local(lat0, lon0, lat, lon);
    let c = course_deg.to_radians();
    (n * c.cos() + e * c.sin(), e * c.cos() - n * c.sin())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn offset_and_back() {
        let (lat, lon) = offset(47.0, 11.0, 90.0, 1000.0);
        assert!((distance_m(47.0, 11.0, lat, lon) - 1000.0).abs() < 0.01);
        assert!((bearing_deg(47.0, 11.0, lat, lon) - 90.0).abs() < 0.1);
        assert_eq!(wrap180(270.0), -90.0);
        let (along, cross) = along_cross(47.0, 11.0, 0.0, lat, lon);
        assert!(along.abs() < 1.0 && (cross - 1000.0).abs() < 2.0);
    }
}
