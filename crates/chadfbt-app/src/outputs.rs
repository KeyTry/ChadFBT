//! VRChat's OSC tracker contract uses Unity left-handed space and Z-X-Y Euler rotations.
//! This adapter is deliberately separate from the right-handed estimation core.
use glam::{EulerRot, Quat};

pub const TRACKER_POSITION_ADDRESSES: [&str; 8] = [
    "/tracking/trackers/1/position",
    "/tracking/trackers/2/position",
    "/tracking/trackers/3/position",
    "/tracking/trackers/4/position",
    "/tracking/trackers/5/position",
    "/tracking/trackers/6/position",
    "/tracking/trackers/7/position",
    "/tracking/trackers/8/position",
];

pub const TRACKER_ROTATION_ADDRESSES: [&str; 8] = [
    "/tracking/trackers/1/rotation",
    "/tracking/trackers/2/rotation",
    "/tracking/trackers/3/rotation",
    "/tracking/trackers/4/rotation",
    "/tracking/trackers/5/rotation",
    "/tracking/trackers/6/rotation",
    "/tracking/trackers/7/rotation",
    "/tracking/trackers/8/rotation",
];

fn osc_string(out: &mut Vec<u8>, value: &str) {
    out.extend_from_slice(value.as_bytes());
    out.push(0);
    while !out.len().is_multiple_of(4) {
        out.push(0);
    }
}

fn write_vec3_message(out: &mut Vec<u8>, address: &str, value: [f32; 3]) -> bool {
    if !value.iter().all(|v| v.is_finite()) || !address.starts_with('/') {
        return false;
    }
    osc_string(out, address);
    osc_string(out, ",fff");
    for component in value {
        out.extend_from_slice(&component.to_be_bytes());
    }
    true
}

#[cfg_attr(not(test), allow(dead_code))]
pub fn osc_vec3(address: &str, value: [f32; 3]) -> Option<Vec<u8>> {
    let mut out = Vec::with_capacity(64);
    write_vec3_message(&mut out, address, value).then_some(out)
}

/// Reusable OSC 1.0 `#bundle` encoder (immediate timetag `1`) so all valid
/// tracker poses in one frame are sent atomically in a single UDP datagram.
pub struct OscBundle {
    bytes: Vec<u8>,
    count: usize,
}

impl Default for OscBundle {
    fn default() -> Self {
        Self::new()
    }
}

impl OscBundle {
    const HEADER: [u8; 16] = [
        b'#', b'b', b'u', b'n', b'd', b'l', b'e', 0, // "#bundle\0"
        0, 0, 0, 0, 0, 0, 0, 1, // timetag 1 = immediately
    ];

    pub fn new() -> Self {
        let mut bytes = Vec::with_capacity(1024);
        bytes.extend_from_slice(&Self::HEADER);
        Self { bytes, count: 0 }
    }

    pub fn clear(&mut self) {
        self.bytes.clear();
        self.bytes.extend_from_slice(&Self::HEADER);
        self.count = 0;
    }

    pub fn push_vec3(&mut self, address: &str, value: [f32; 3]) -> bool {
        if !value.iter().all(|v| v.is_finite()) || !address.starts_with('/') {
            return false;
        }
        let size_pos = self.bytes.len();
        self.bytes.extend_from_slice(&0i32.to_be_bytes());
        let msg_start = self.bytes.len();
        write_vec3_message(&mut self.bytes, address, value);
        let msg_len = (self.bytes.len() - msg_start) as i32;
        self.bytes[size_pos..size_pos + 4].copy_from_slice(&msg_len.to_be_bytes());
        self.count += 1;
        true
    }

    pub fn is_empty(&self) -> bool {
        self.count == 0
    }

    pub fn as_bytes(&self) -> &[u8] {
        &self.bytes
    }
}

/// Reflect through XY: p' = (x,y,-z), q' = (-x,-y,z,w).
pub fn unity_pose(position: [f32; 3], xyzw: [f32; 4]) -> Option<([f32; 3], [f32; 3])> {
    if !position.iter().chain(xyzw.iter()).all(|x| x.is_finite()) {
        return None;
    }
    let q = Quat::from_xyzw(-xyzw[0], -xyzw[1], xyzw[2], xyzw[3]);
    if !(0.99..=1.01).contains(&q.length_squared()) {
        return None;
    }
    // glam intrinsic YXZ corresponds to Unity's extrinsic Z, X, Y application.
    let (y, x, z) = q.normalize().to_euler(EulerRot::YXZ);
    Some((
        [position[0], position[1], -position[2]],
        [x.to_degrees(), y.to_degrees(), z.to_degrees()],
    ))
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn osc_wire_padding_types_and_endianness() {
        let bytes = osc_vec3("/test", [1., 2., 3.]).unwrap();
        assert_eq!(&bytes[..8], b"/test\0\0\0");
        assert_eq!(&bytes[8..16], b",fff\0\0\0\0");
        assert_eq!(&bytes[16..20], &1f32.to_be_bytes());
        assert_eq!(bytes.len(), 28);
    }
    #[test]
    fn rejects_nonfinite() {
        assert!(unity_pose([f32::NAN, 0., 0.], [0., 0., 0., 1.]).is_none());
    }
    #[test]
    fn reflection_matches_basis_vectors_for_combined_rotations() {
        let q = Quat::from_euler(EulerRot::YXZ, 0.7, -0.4, 0.2);
        let (p, e) = unity_pose([1., 2., -3.], q.to_array()).unwrap();
        assert_eq!(p, [1., 2., 3.]);
        let u = Quat::from_euler(
            EulerRot::YXZ,
            e[1].to_radians(),
            e[0].to_radians(),
            e[2].to_radians(),
        );
        let reflect = |v: glam::Vec3| glam::Vec3::new(v.x, v.y, -v.z);
        for v in [glam::Vec3::X, glam::Vec3::Y, glam::Vec3::Z] {
            assert!((u * reflect(v) - reflect(q * v)).length() < 1e-5);
        }
    }
    #[test]
    fn osc_bundle_encodes_header_timetag_and_length_prefixed_messages() {
        let mut bundle = OscBundle::new();
        assert!(bundle.is_empty());
        assert!(!bundle.push_vec3("/bad", [f32::NAN, 0., 0.]));
        assert!(!bundle.push_vec3("no_slash", [1., 2., 3.]));
        assert!(bundle.is_empty());

        let m1 = osc_vec3(TRACKER_POSITION_ADDRESSES[0], [1., 2., 3.]).unwrap();
        let m2 = osc_vec3(TRACKER_ROTATION_ADDRESSES[0], [10., -20., 30.]).unwrap();
        assert!(bundle.push_vec3(TRACKER_POSITION_ADDRESSES[0], [1., 2., 3.]));
        assert!(bundle.push_vec3(TRACKER_ROTATION_ADDRESSES[0], [10., -20., 30.]));
        assert!(!bundle.is_empty());

        let bytes = bundle.as_bytes();
        assert_eq!(&bytes[..8], b"#bundle\0");
        assert_eq!(&bytes[8..16], &1u64.to_be_bytes());
        let len1 = i32::from_be_bytes(bytes[16..20].try_into().unwrap()) as usize;
        assert_eq!(len1, m1.len());
        assert_eq!(&bytes[20..20 + len1], m1.as_slice());
        let off2 = 20 + len1;
        let len2 = i32::from_be_bytes(bytes[off2..off2 + 4].try_into().unwrap()) as usize;
        assert_eq!(len2, m2.len());
        assert_eq!(&bytes[off2 + 4..off2 + 4 + len2], m2.as_slice());
        assert_eq!(bytes.len(), off2 + 4 + len2);

        bundle.clear();
        assert!(bundle.is_empty());
        assert_eq!(bundle.as_bytes().len(), 16);
    }
}
