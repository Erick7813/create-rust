//! Rotation propagation and stress networks, after Create 6.0.10.
//!
//! The rules and numbers here were read from the 1.21.1 jar
//! (`RotationPropagator`, `ICogWheel`, `AllBlocks`, `CKinetics`):
//!
//! * a shaft joins the blocks at both ends of its axis, speed unchanged;
//! * two small cogwheels side by side (same axis, offset along another axis)
//!   turn against each other at the same speed (modifier -1);
//! * a large cogwheel and a small one meet diagonally in the plane of their
//!   axis: large to small is -2, small to large is -0.5;
//! * a network's capacity is the sum of `capacity * |speed|` of its sources,
//!   its stress the sum of `impact * |speed|` of every block, and it is
//!   overstressed, and stands still, when stress is greater than capacity;
//! * no block turns faster than 256 RPM (`CKinetics.maxRotationSpeed`).
//!
//! Belt transport, windmill sails, and contraptions remain separate work.
//! The host supplies redstone, crank and water source state.
//!
//! The crate has no dependencies and knows nothing about Horizon: the mod
//! feeds it the blocks it sees and reads speeds back.

use std::collections::{BTreeMap, BTreeSet, HashMap, VecDeque};

/// A block position: x, y, z.
pub type Pos = [i32; 3];

/// `CKinetics.maxRotationSpeed`.
pub const MAX_RPM: f32 = 256.0;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Axis {
    X,
    Y,
    Z,
}

impl Axis {
    pub fn index(self) -> usize { self as usize }
    pub fn parse(s: &str) -> Option<Axis> {
        match s { "x" => Some(Axis::X), "y" => Some(Axis::Y), "z" => Some(Axis::Z), _ => None }
    }
    pub fn name(self) -> &'static str { ["x", "y", "z"][self.index()] }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord)]
pub enum Kind {
    Shaft, Cogwheel, LargeCogwheel, CreativeMotor, HandCrank, WaterWheel,
    LargeWaterWheel, EncasedFan, Millstone, MechanicalPress, MechanicalMixer,
    MechanicalCrafter, MechanicalSaw, MechanicalDrill, Clutch, Gearshift,
    CrushingWheel, Deployer, Gearbox, EncasedChainDrive, Belt, MechanicalPump,
}

impl Kind {
    pub const ALL: [Kind; 22] = [
        Kind::Shaft, Kind::Cogwheel, Kind::LargeCogwheel, Kind::CreativeMotor,
        Kind::HandCrank, Kind::WaterWheel, Kind::LargeWaterWheel, Kind::EncasedFan,
        Kind::Millstone, Kind::MechanicalPress, Kind::MechanicalMixer,
        Kind::MechanicalCrafter, Kind::MechanicalSaw, Kind::MechanicalDrill,
        Kind::Clutch, Kind::Gearshift, Kind::CrushingWheel, Kind::Deployer,
        Kind::Gearbox, Kind::EncasedChainDrive, Kind::Belt, Kind::MechanicalPump,
    ];
    pub fn id(self) -> &'static str {
        match self {
            Kind::Shaft => "shaft", Kind::Cogwheel => "cogwheel",
            Kind::LargeCogwheel => "large_cogwheel", Kind::CreativeMotor => "creative_motor",
            Kind::HandCrank => "hand_crank", Kind::WaterWheel => "water_wheel",
            Kind::LargeWaterWheel => "large_water_wheel", Kind::EncasedFan => "encased_fan",
            Kind::Millstone => "millstone", Kind::MechanicalPress => "mechanical_press",
            Kind::MechanicalMixer => "mechanical_mixer", Kind::MechanicalCrafter => "mechanical_crafter",
            Kind::MechanicalSaw => "mechanical_saw", Kind::MechanicalDrill => "mechanical_drill",
            Kind::Clutch => "clutch", Kind::Gearshift => "gearshift",
            Kind::CrushingWheel => "crushing_wheel", Kind::Deployer => "deployer",
            Kind::Gearbox => "gearbox", Kind::EncasedChainDrive => "encased_chain_drive",
            Kind::Belt => "belt", Kind::MechanicalPump => "mechanical_pump",
        }
    }
    pub fn from_id(path: &str) -> Option<Kind> { Kind::ALL.into_iter().find(|k| k.id() == path) }
    pub fn impact(self) -> f32 {
        match self {
            Kind::EncasedFan => 2.0, Kind::Millstone => 4.0, Kind::MechanicalPress => 8.0,
            Kind::MechanicalMixer => 4.0, Kind::MechanicalCrafter => 2.0,
            Kind::MechanicalSaw | Kind::MechanicalDrill => 4.0, Kind::CrushingWheel => 8.0,
            Kind::Deployer | Kind::MechanicalPump => 4.0, Kind::Belt => 1.0, _ => 0.0,
        }
    }
    pub fn capacity(self) -> f32 {
        match self { Kind::CreativeMotor => 16384.0, Kind::HandCrank => 8.0,
            Kind::WaterWheel => 32.0, Kind::LargeWaterWheel => 128.0, _ => 0.0 }
    }
    pub fn generated_rpm(self) -> f32 {
        match self { Kind::CreativeMotor => 256.0, Kind::HandCrank => 32.0,
            Kind::WaterWheel => 8.0, Kind::LargeWaterWheel => 4.0, _ => 0.0 }
    }
    pub fn is_source(self) -> bool { self.capacity() > 0.0 }
    pub fn is_small_cog(self) -> bool {
        matches!(self, Kind::Cogwheel | Kind::Millstone | Kind::MechanicalMixer | Kind::MechanicalPump)
    }
    pub fn is_large_cog(self) -> bool { self == Kind::LargeCogwheel }
}

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Node {
    pub kind: Kind,
    pub axis: Axis,
    pub direction: i8,
    pub active: bool,
    pub ports: u8,
    pub configured_rpm: Option<f32>,
}
impl Node {
    pub fn new(kind: Kind, axis: Axis) -> Node {
        Node { kind, axis, direction: 1, configured_rpm: None, active: true,
            ports: if kind == Kind::Gearbox { 0b111111 ^ (3 << (axis.index() * 2)) }
                else { 3 << (axis.index() * 2) } }
    }
    fn generated(&self) -> f32 {
        if self.kind.is_source() && self.active {
            (match self.configured_rpm { Some(r) if r.is_finite() => r.clamp(0.0, MAX_RPM),
                Some(_) => 0.0, None => self.kind.generated_rpm().min(MAX_RPM) })
                * f32::from(self.direction.signum())
        } else { 0.0 }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum State { Idle, Running, Overstressed, Conflict }

#[derive(Clone, Debug)]
pub struct Network {
    pub members: Vec<Pos>,
    pub state: State,
    pub capacity: f32,
    pub stress: f32,
}
#[derive(Clone, Debug, Default)]
pub struct Solution {
    pub speeds: HashMap<Pos, f32>,
    pub network_of: HashMap<Pos, usize>,
    pub networks: Vec<Network>,
}
fn manhattan(d: Pos) -> i32 { d.iter().map(|v| v.abs()).sum() }
fn has_shaft_towards(n: &Node, d: Pos) -> bool {
    if n.kind == Kind::Clutch && !n.active { return false; }
    let Some(i) = d.iter().position(|v| *v != 0) else { return false; };
    n.ports & (1 << (i * 2 + usize::from(d[i] > 0))) != 0
}
fn half_sign(n: &Node, d: Pos) -> f32 {
    if n.kind == Kind::Gearbox {
        let port = d.iter().position(|v| *v != 0).unwrap();
        let first = (0..3).find(|i| *i != n.axis.index()).unwrap();
        return if port == first { 1.0 } else { -d[port].signum() as f32 };
    }
    if n.kind == Kind::Belt { return f32::from(n.direction.signum()); }
    if n.kind == Kind::Gearshift && d[n.axis.index()] > 0 && n.direction < 0 { -1.0 } else { 1.0 }
}
pub fn modifier(a: &Node, b: &Node, d: Pos) -> Option<f32> {
    if d.iter().any(|v| !(-1..=1).contains(v)) { return None; }
    let touching = (manhattan(d) == 1).then(|| d.iter().position(|v| *v != 0).unwrap());
    if a.kind == Kind::MechanicalCrafter && b.kind == Kind::MechanicalCrafter
        && a.axis == b.axis && touching.is_some() && d[a.axis.index()] == 0 { return Some(-1.0); }
    if touching.is_some() && has_shaft_towards(a, d) && has_shaft_towards(b, d.map(|v| -v)) {
        return Some(half_sign(a, d) / half_sign(b, d.map(|v| -v)));
    }
    if a.kind == Kind::Belt && b.kind == Kind::Belt && a.axis == b.axis
        && manhattan(d) == 1 && d[1] == 0 && d[a.axis.index()] == 0 {
        return Some(f32::from(a.direction.signum()) / f32::from(b.direction.signum()));
    }
    if a.kind == Kind::EncasedChainDrive && b.kind == Kind::EncasedChainDrive
        && a.axis == b.axis && manhattan(d) == 1 && d[a.axis.index()] == 0 { return Some(1.0); }
    if a.kind.is_large_cog() && b.kind.is_large_cog() && a.axis != b.axis {
        let ai = a.axis.index(); let bi = b.axis.index();
        if d[ai].abs() == 1 && d[bi].abs() == 1
            && d.iter().enumerate().all(|(i, v)| i == ai || i == bi || *v == 0) {
            return Some(if (d[ai] > 0) ^ (d[bi] > 0) { -1.0 } else { 1.0 });
        }
    }
    let same_axis = a.axis == b.axis;
    let in_plane_diagonal = d[a.axis.index()] == 0 && d.iter().enumerate()
        .filter(|(i, _)| *i != a.axis.index()).all(|(_, v)| v.abs() == 1);
    if same_axis && in_plane_diagonal {
        if a.kind.is_large_cog() && b.kind.is_small_cog() { return Some(-2.0); }
        if a.kind.is_small_cog() && b.kind.is_large_cog() { return Some(-0.5); }
    }
    if a.kind.is_small_cog() && b.kind.is_small_cog() && same_axis
        && let Some(i) = touching && i != a.axis.index() { return Some(-1.0); }
    None
}
const NEIGHBOURS: [Pos; 6] = [[1,0,0],[-1,0,0],[0,1,0],[0,-1,0],[0,0,1],[0,0,-1]];
fn candidate_offsets(n: &Node) -> Vec<Pos> {
    let mut v = NEIGHBOURS.to_vec();
    if n.kind.is_large_cog() || n.kind.is_small_cog() {
        let others: Vec<usize> = (0..3).filter(|i| *i != n.axis.index()).collect();
        for s0 in [-1,1] { for s1 in [-1,1] {
            let mut d = [0;3]; d[others[0]]=s0; d[others[1]]=s1; v.push(d);
        }}
    }
    if n.kind.is_large_cog() { for other in 0..3 { if other != n.axis.index() {
        for sa in [-1,1] { for sb in [-1,1] {
            let mut d=[0;3]; d[n.axis.index()]=sa; d[other]=sb; v.push(d);
        }}
    }}}
    v
}
fn offset(p: Pos, d: Pos) -> Option<Pos> {
    Some([p[0].checked_add(d[0])?,p[1].checked_add(d[1])?,p[2].checked_add(d[2])?])
}
pub fn solve(nodes: &BTreeMap<Pos, Node>) -> Solution {
    let mut sol=Solution::default(); let mut seen=BTreeSet::new();
    for &start in nodes.keys() {
        if seen.contains(&start) { continue; }
        let mut members=Vec::new(); let mut queue=VecDeque::from([start]); seen.insert(start);
        while let Some(p)=queue.pop_front() {
            members.push(p);
            for d in candidate_offsets(&nodes[&p]) {
                let Some(q)=offset(p,d) else {continue}; let Some(nb)=nodes.get(&q) else {continue};
                if modifier(&nodes[&p],nb,d).is_some() && !seen.contains(&q) {seen.insert(q);queue.push_back(q);}
            }
        }
        members.sort(); let idx=sol.networks.len();
        let report=solve_component(nodes,&members,&mut sol.speeds);
        for p in &members {sol.network_of.insert(*p,idx);}
        sol.networks.push(report);
    }
    sol
}
fn solve_component(nodes:&BTreeMap<Pos,Node>,members:&[Pos],speeds:&mut HashMap<Pos,f32>)->Network {
    let still=|speeds:&mut HashMap<Pos,f32>| {for p in members {speeds.insert(*p,0.0);}};
    let root=members[0]; let mut ratios=HashMap::from([(root,1.0_f64)]);
    let mut queue=VecDeque::from([root]); let mut conflict=false;
    while let Some(p)=queue.pop_front() {
        for d in candidate_offsets(&nodes[&p]) {
            let Some(q)=offset(p,d) else {continue}; let Some(nb)=nodes.get(&q) else {continue};
            let Some(m)=modifier(&nodes[&p],nb,d) else {continue};
            let next=ratios[&p]*f64::from(m);
            if !next.is_finite() || next==0.0 {conflict=true;continue;}
            match ratios.get(&q) {
                None=>{ratios.insert(q,next);queue.push_back(q);}
                Some(have) if (have-next).abs()>1e-9*have.abs().max(next.abs())=>conflict=true,
                _=>{}
            }
        }
    }
    let lead=members.iter().filter_map(|p| {
        let g=nodes[p].generated(); let ratio=ratios.get(p).copied()?;
        (g!=0.0).then_some((*p,f64::from(g)/ratio))
    }).max_by(|a,b|a.1.abs().total_cmp(&b.1.abs()).then(b.0.cmp(&a.0)));
    let Some((_,reference))=lead else {
        still(speeds); return Network{members:members.to_vec(),state:State::Idle,capacity:0.0,stress:0.0};
    };
    let turn:HashMap<Pos,f32>=members.iter().map(|p|(*p,(ratios.get(p).copied().unwrap_or(0.0)*reference) as f32)).collect();
    if turn.values().any(|s|!s.is_finite()||s.abs()>MAX_RPM+1e-3){conflict=true;}
    let mut capacity=0.0;
    for p in members {
        let n=&nodes[p]; let g=n.generated(); if g==0.0 {continue;} let at=turn[p];
        if (at-g).abs()<=1e-3 {capacity+=n.kind.capacity()*g.abs();}
        else if at*g<0.0 {conflict=true;}
    }
    let stress:f32=members.iter().map(|p|nodes[p].kind.impact()*turn.get(p).copied().unwrap_or(0.0).abs()).sum();
    if conflict {still(speeds);return Network{members:members.to_vec(),state:State::Conflict,capacity,stress};}
    if stress>capacity {still(speeds);return Network{members:members.to_vec(),state:State::Overstressed,capacity,stress};}
    for p in members {speeds.insert(*p,turn.get(p).copied().unwrap_or(0.0));}
    Network{members:members.to_vec(),state:State::Running,capacity,stress}
}

pub mod contraption;
pub mod state;

#[cfg(test)]
mod tests;
