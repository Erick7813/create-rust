//! Engine-independent prototype. No Horizon runtime adapter exists yet.
use std::collections::{BTreeMap, VecDeque};

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Axis {
    X,
    Y,
    Z,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Face {
    East,
    West,
    Up,
    Down,
    South,
    North,
}
impl Face {
    pub fn axis(self) -> Axis {
        match self {
            Self::East | Self::West => Axis::X,
            Self::Up | Self::Down => Axis::Y,
            _ => Axis::Z,
        }
    }
    pub fn opposite(self) -> Self {
        match self {
            Self::East => Self::West,
            Self::West => Self::East,
            Self::Up => Self::Down,
            Self::Down => Self::Up,
            Self::South => Self::North,
            Self::North => Self::South,
        }
    }
    pub fn next(self) -> Self {
        match self {
            Self::South => Self::West,
            Self::West => Self::North,
            Self::North => Self::East,
            Self::East => Self::Up,
            Self::Up => Self::Down,
            Self::Down => Self::South,
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub enum Placement {
    Axial,
    HorizontalAxial,
    Directional,
    Upright,
}
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Orientation {
    Axis(Axis),
    Facing(Face),
}
/// Written placement policy, pending in-game parity validation against Create.
/// Normal axial placement aligns to an existing drive when available; sneaking
/// bypasses alignment. Directional machines face the player in all six directions.
pub fn placement(
    kind: Placement,
    clicked: Face,
    look: Face,
    horizontal: Face,
    sneaking: bool,
    neighbour: Option<Axis>,
) -> Orientation {
    match kind {
        Placement::Axial => Orientation::Axis(if sneaking {
            clicked.axis()
        } else {
            neighbour.unwrap_or(clicked.axis())
        }),
        Placement::HorizontalAxial => Orientation::Axis(
            match if sneaking {
                clicked.axis()
            } else {
                neighbour.unwrap_or(clicked.axis())
            } {
                Axis::Y => horizontal.axis(),
                a => a,
            },
        ),
        Placement::Directional => {
            Orientation::Facing(if sneaking { look } else { look.opposite() })
        }
        Placement::Upright => Orientation::Facing(horizontal.opposite()),
    }
}
pub fn wrench(orientation: Orientation, reverse: bool) -> Orientation {
    match orientation {
        Orientation::Axis(a) => Orientation::Axis(match (a, reverse) {
            (Axis::X, false) | (Axis::Z, true) => Axis::Y,
            (Axis::Y, false) | (Axis::X, true) => Axis::Z,
            _ => Axis::X,
        }),
        Orientation::Facing(mut f) => {
            for _ in 0..if reverse { 5 } else { 1 } {
                f = f.next()
            }
            Orientation::Facing(f)
        }
    }
}
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct Pos(pub i32, pub i32, pub i32);
impl Pos {
    fn along(self, axis: Axis, sign: i32) -> Self {
        match axis {
            Axis::X => Self(self.0 + sign, self.1, self.2),
            Axis::Y => Self(self.0, self.1 + sign, self.2),
            Axis::Z => Self(self.0, self.1, self.2 + sign),
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub enum Kind {
    Shaft,
    WaterWheel,
    CreativeMotor(f64),
}
#[derive(Clone, Copy, Debug)]
pub struct Node {
    pub axis: Axis,
    pub kind: Kind,
    pub rpm: f64,
    pub angle: f64,
    pub jammed: bool,
}
impl Node {
    pub fn new(axis: Axis, kind: Kind) -> Self {
        Self {
            axis,
            kind,
            rpm: 0.0,
            angle: 0.0,
            jammed: false,
        }
    }
}
#[derive(Clone, Copy, Debug)]
pub struct FlowSample {
    pub offset: [f64; 3],
    pub velocity: [f64; 3],
}
/// Tangential flow torque around the wheel axis. Still water has no torque.
/// This is a prototype physical rule, not an assertion of original Create parity.
pub fn wheel_rpm(axis: Axis, flow: &[FlowSample]) -> f64 {
    let a = match axis {
        Axis::X => 0,
        Axis::Y => 1,
        Axis::Z => 2,
    };
    let torque: f64 = flow
        .iter()
        .map(|s| {
            let r = s.offset;
            let v = s.velocity;
            [
                r[1] * v[2] - r[2] * v[1],
                r[2] * v[0] - r[0] * v[2],
                r[0] * v[1] - r[1] * v[0],
            ][a]
        })
        .sum();
    if !torque.is_finite() || torque.abs() < 1e-6 {
        0.0
    } else {
        torque.signum() * 8.0
    }
}
#[derive(Default)]
pub struct Network {
    pub nodes: BTreeMap<Pos, Node>,
}
impl Network {
    /// Recompute from topology every tick: removing a source or connection stops
    /// disconnected shafts immediately. Only coaxial, directly touching shafts
    /// and sources connect in this first stage. Conflicting drives jam safely.
    pub fn tick(&mut self, seconds: f64, flows: &BTreeMap<Pos, Vec<FlowSample>>) {
        if !seconds.is_finite() || seconds < 0.0 {
            return;
        }
        let mut remaining: std::collections::BTreeSet<_> = self.nodes.keys().copied().collect();
        for node in self.nodes.values_mut() {
            node.rpm = 0.0;
            node.jammed = false;
        }
        while let Some(start) = remaining.pop_first() {
            let mut queue = VecDeque::from([start]);
            let mut group = vec![];
            let mut drive: Option<f64> = None;
            let mut jam = false;
            while let Some(pos) = queue.pop_front() {
                let node = self.nodes[&pos];
                group.push(pos);
                let rpm = match node.kind {
                    Kind::Shaft => 0.0,
                    Kind::CreativeMotor(r) => {
                        if r.is_finite() {
                            r.clamp(-256.0, 256.0)
                        } else {
                            0.0
                        }
                    }
                    Kind::WaterWheel => {
                        wheel_rpm(node.axis, flows.get(&pos).map(Vec::as_slice).unwrap_or(&[]))
                    }
                };
                if rpm != 0.0 {
                    if let Some(old) = drive {
                        if (old - rpm).abs() > 1e-6 {
                            jam = true
                        }
                    } else {
                        drive = Some(rpm)
                    }
                }
                for sign in [-1, 1] {
                    let next = pos.along(node.axis, sign);
                    if self.nodes.get(&next).is_some_and(|n| n.axis == node.axis)
                        && remaining.remove(&next)
                    {
                        queue.push_back(next)
                    }
                }
            }
            for pos in group {
                let n = self.nodes.get_mut(&pos).unwrap();
                n.jammed = jam;
                n.rpm = if jam { 0.0 } else { drive.unwrap_or(0.0) };
                n.angle = (n.angle + n.rpm * 6.0 * seconds).rem_euclid(360.0);
            }
        }
    }
}
/// Rotate the orientation-bearing properties understood by this runtime.
///
/// Returns None for malformed or unsupported orientation values. Callers should
/// reject the entire contraption plan when this happens; silently retaining an
/// unknown directional property would create blocks with incorrect behavior.
pub fn rotate_block_properties(
    properties: &BTreeMap<String, String>,
    axis: Axis,
    quarter_turns: i32,
) -> Option<BTreeMap<String, String>> {
    let turns = quarter_turns.rem_euclid(4);
    let mut result = properties.clone();
    if turns == 0 {
        return Some(result);
    }

    let rotate_vector = |mut v: [i32; 3]| {
        for _ in 0..turns {
            v = match axis {
                Axis::X => [v[0], -v[2], v[1]],
                Axis::Y => [v[2], v[1], -v[0]],
                Axis::Z => [-v[1], v[0], v[2]],
            };
        }
        v
    };
    let vector_for = |value: &str| -> Option<[i32; 3]> {
        Some(match value {
            "east" => [1, 0, 0],
            "west" => [-1, 0, 0],
            "up" => [0, 1, 0],
            "down" => [0, -1, 0],
            "south" => [0, 0, 1],
            "north" => [0, 0, -1],
            _ => return None,
        })
    };
    let name_for = |v: [i32; 3]| -> Option<&'static str> {
        Some(match v {
            [1, 0, 0] => "east",
            [-1, 0, 0] => "west",
            [0, 1, 0] => "up",
            [0, -1, 0] => "down",
            [0, 0, 1] => "south",
            [0, 0, -1] => "north",
            _ => return None,
        })
    };

    if let Some(value) = properties.get("axis") {
        let vector = match value.as_str() {
            "x" => [1, 0, 0],
            "y" => [0, 1, 0],
            "z" => [0, 0, 1],
            _ => return None,
        };
        let rotated = rotate_vector(vector);
        let next = match rotated {
            [1, 0, 0] | [-1, 0, 0] => "x",
            [0, 1, 0] | [0, -1, 0] => "y",
            [0, 0, 1] | [0, 0, -1] => "z",
            _ => return None,
        };
        result.insert("axis".into(), next.into());
    }

    if let Some(value) = properties.get("facing") {
        let rotated = rotate_vector(vector_for(value)?);
        result.insert("facing".into(), name_for(rotated)?.into());
    }

    if let Some(value) = properties.get("rotation") {
        if axis != Axis::Y {
            return None;
        }
        let rotation: i32 = value.parse().ok()?;
        if !(0..16).contains(&rotation) {
            return None;
        }
        result.insert(
            "rotation".into(),
            ((rotation - turns * 4).rem_euclid(16)).to_string(),
        );
    }

    if let Some(value) = properties.get("hinge") {
        if axis != Axis::Y {
            return None;
        }
        let next = match value.as_str() {
            "left" if turns % 2 == 1 => "right",
            "right" if turns % 2 == 1 => "left",
            "left" | "right" => value.as_str(),
            _ => return None,
        };
        result.insert("hinge".into(), next.into());
    }

    // Cardinal connection properties (fences, panes, redstone, walls, etc.)
    // are keys, not values. Rotate their keys while preserving their values.
    let directions = ["north", "east", "south", "west"];
    let mut connections = Vec::new();
    for direction in directions {
        if let Some(value) = properties.get(direction) {
            let rotated = rotate_vector(vector_for(direction)?);
            connections.push((name_for(rotated)?.to_owned(), value.clone()));
            result.remove(direction);
        }
    }
    for (direction, value) in connections {
        result.insert(direction, value);
    }

    // These properties encode block-specific orientation rules not represented
    // by the generic facing/axis model. Reject them rather than corrupt them.
    if properties.contains_key("orientation") {
        return None;
    }
    Some(result)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn directional_placement_has_all_six_faces() {
        for f in [
            Face::Up,
            Face::Down,
            Face::East,
            Face::West,
            Face::North,
            Face::South,
        ] {
            assert_eq!(
                placement(
                    Placement::Directional,
                    Face::Up,
                    f,
                    Face::South,
                    false,
                    None
                ),
                Orientation::Facing(f.opposite())
            );
        }
    }
    #[test]
    fn shaft_alignment_can_be_bypassed() {
        assert_eq!(
            placement(
                Placement::Axial,
                Face::Up,
                Face::North,
                Face::North,
                false,
                Some(Axis::X)
            ),
            Orientation::Axis(Axis::X)
        );
        assert_eq!(
            placement(
                Placement::Axial,
                Face::Up,
                Face::North,
                Face::North,
                true,
                Some(Axis::X)
            ),
            Orientation::Axis(Axis::Y)
        );
    }
    #[test]
    fn wheels_stay_horizontal_and_machines_upright() {
        assert_eq!(
            placement(
                Placement::HorizontalAxial,
                Face::Up,
                Face::Down,
                Face::East,
                false,
                None
            ),
            Orientation::Axis(Axis::X)
        );
        assert_eq!(
            placement(
                Placement::Upright,
                Face::Down,
                Face::Up,
                Face::West,
                false,
                None
            ),
            Orientation::Facing(Face::East)
        );
    }
    #[test]
    fn wrench_is_reversible() {
        for o in [Orientation::Axis(Axis::X), Orientation::Facing(Face::Down)] {
            assert_eq!(wrench(wrench(o, false), true), o)
        }
    }
    fn flow(v: f64) -> Vec<FlowSample> {
        vec![FlowSample {
            offset: [1.0, 0.0, 0.0],
            velocity: [0.0, v, 0.0],
        }]
    }
    #[test]
    fn still_water_stops_and_reversed_flow_reverses() {
        assert_eq!(wheel_rpm(Axis::Z, &flow(0.0)), 0.0);
        assert_eq!(wheel_rpm(Axis::Z, &flow(-1.0)), -8.0);
        assert_eq!(wheel_rpm(Axis::Z, &flow(1.0)), 8.0);
    }
    #[test]
    fn radial_flow_does_not_drive_a_wheel() {
        assert_eq!(wheel_rpm(Axis::X, &flow(1.0)), 0.0)
    }
    #[test]
    fn connected_shaft_rotates_then_stops_when_source_removed() {
        let mut n = Network::default();
        n.nodes
            .insert(Pos(0, 0, 0), Node::new(Axis::Z, Kind::WaterWheel));
        n.nodes
            .insert(Pos(0, 0, 1), Node::new(Axis::Z, Kind::Shaft));
        let flows = BTreeMap::from([(Pos(0, 0, 0), flow(1.0))]);
        n.tick(1.0, &flows);
        assert_eq!(n.nodes[&Pos(0, 0, 1)].rpm, 8.0);
        assert_eq!(n.nodes[&Pos(0, 0, 1)].angle, 48.0);
        n.nodes.remove(&Pos(0, 0, 0));
        n.tick(1.0, &flows);
        assert_eq!(n.nodes[&Pos(0, 0, 1)].rpm, 0.0);
    }
    #[test]
    fn perpendicular_shafts_do_not_connect() {
        let mut n = Network::default();
        n.nodes
            .insert(Pos(0, 0, 0), Node::new(Axis::Z, Kind::CreativeMotor(16.0)));
        n.nodes
            .insert(Pos(0, 0, 1), Node::new(Axis::X, Kind::Shaft));
        n.tick(1.0, &BTreeMap::new());
        assert_eq!(n.nodes[&Pos(0, 0, 1)].rpm, 0.0);
    }
    #[test]
    fn incompatible_sources_jam_and_recover() {
        let mut n = Network::default();
        for (z, rpm) in [(0, 16.0), (1, -16.0)] {
            n.nodes
                .insert(Pos(0, 0, z), Node::new(Axis::Z, Kind::CreativeMotor(rpm)));
        }
        n.tick(1.0, &BTreeMap::new());
        assert!(n.nodes.values().all(|n| n.jammed && n.rpm == 0.0));
        n.nodes.remove(&Pos(0, 0, 1));
        n.tick(1.0, &BTreeMap::new());
        assert_eq!(n.nodes[&Pos(0, 0, 0)].rpm, 16.0);
    }
    #[test]
    fn block_properties_rotate_facing_axis_and_connections() {
        let properties = BTreeMap::from([
            ("axis".into(), "x".into()),
            ("facing".into(), "south".into()),
            ("north".into(), "false".into()),
            ("east".into(), "true".into()),
        ]);
        let rotated = rotate_block_properties(&properties, Axis::Y, 1).unwrap();
        assert_eq!(rotated["axis"], "z");
        assert_eq!(rotated["facing"], "east");
        assert_eq!(rotated["west"], "false");
        assert_eq!(rotated["north"], "true");
        assert!(!rotated.contains_key("east"));
    }

    #[test]
    fn block_rotation_property_wraps_and_hinge_flips() {
        let properties = BTreeMap::from([
            ("rotation".into(), "14".into()),
            ("hinge".into(), "left".into()),
        ]);
        let rotated = rotate_block_properties(&properties, Axis::Y, 1).unwrap();
        assert_eq!(rotated["rotation"], "10");
        assert_eq!(rotated["hinge"], "right");
    }

    #[test]
    fn unsupported_orientation_values_fail_closed() {
        let properties = BTreeMap::from([("facing".into(), "sideways".into())]);
        assert_eq!(
            rotate_block_properties(&properties, Axis::Y, 1),
            None
        );
        let properties = BTreeMap::from([("orientation".into(), "up_north".into())]);
        assert_eq!(
            rotate_block_properties(&properties, Axis::Y, 1),
            None
        );
        let properties = BTreeMap::from([("rotation".into(), "3".into())]);
        assert_eq!(
            rotate_block_properties(&properties, Axis::X, 1),
            None
        );
    }

    #[test]
    fn rotation_wraps_and_frame_duration_is_consistent() {
        let mut a = Network::default();
        a.nodes
            .insert(Pos(0, 0, 0), Node::new(Axis::X, Kind::CreativeMotor(64.0)));
        let mut b = Network {
            nodes: a.nodes.clone(),
        };
        a.tick(1.0, &BTreeMap::new());
        for _ in 0..20 {
            b.tick(0.05, &BTreeMap::new());
        }
        assert!((a.nodes[&Pos(0, 0, 0)].angle - b.nodes[&Pos(0, 0, 0)].angle).abs() < 1e-9);
    }
}
