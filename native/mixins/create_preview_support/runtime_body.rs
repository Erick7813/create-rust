use super::{Game, Hit, Screen};
use horizon_client::{
    Result,
    hud::{HudBatch, rgba},
    items::ItemStack,
    mesher::Vertex,
};
use horizon_core::position::BlockPos;
use horizon_world::{fluid::FluidState, fluid_flow::FluidFlowWorld, registry::BlockStateId};
use kinetic::{Axis, Face, FlowSample, Kind, Network, Node, Orientation, Placement, Pos};
use std::{
    cell::Cell,
    collections::BTreeMap,
    sync::{Mutex, OnceLock, atomic::Ordering},
};
thread_local! {static HIT_FACE:Cell<Option<([i32;3],Face)>>=const{Cell::new(None)};}
fn face(v: [i32; 3]) -> Face {
    match v {
        [1, 0, 0] => Face::East,
        [-1, 0, 0] => Face::West,
        [0, 1, 0] => Face::Up,
        [0, -1, 0] => Face::Down,
        [0, 0, -1] => Face::North,
        _ => Face::South,
    }
}
fn face_name(f: Face) -> &'static str {
    match f {
        Face::East => "east",
        Face::West => "west",
        Face::Up => "up",
        Face::Down => "down",
        Face::North => "north",
        Face::South => "south",
    }
}
fn axis_name(a: Axis) -> &'static str {
    match a {
        Axis::X => "x",
        Axis::Y => "y",
        Axis::Z => "z",
    }
}
fn horizontal(yaw: f32) -> Face {
    match ((yaw / 90.0).round() as i32).rem_euclid(4) {
        0 => Face::South,
        1 => Face::West,
        2 => Face::North,
        _ => Face::East,
    }
}
fn read_axis(s: &horizon_world::chunk::BlockState) -> Axis {
    match s.properties.get("axis").map(String::as_str).unwrap_or("y") {
        "x" => Axis::X,
        "z" => Axis::Z,
        _ => Axis::Y,
    }
}

/// Resolve the stationary Create mechanical bearing and its adjacent
/// structure seed. Activation/redstone state is intentionally checked by the
/// future server-tick controller, not inferred here.
pub(super) fn mechanical_bearing_mount(
    game: &Game<'_>,
    position: [i32; 3],
) -> Option<machines::contraptions::BearingMount> {
    let state_id = game.world.block(position[0], position[1], position[2]);
    let state = game.pack.assets.registry.state(state_id)?;
    if state.name != "create:mechanical_bearing" {
        return None;
    }
    let facing = match state.properties.get("facing")?.as_str() {
        "east" => Face::East,
        "west" => Face::West,
        "up" => Face::Up,
        "down" => Face::Down,
        "south" => Face::South,
        "north" => Face::North,
        _ => return None,
    };
    let facing = match facing {
        Face::East => machines::contraptions::BearingFacing::East,
        Face::West => machines::contraptions::BearingFacing::West,
        Face::Up => machines::contraptions::BearingFacing::Up,
        Face::Down => machines::contraptions::BearingFacing::Down,
        Face::South => machines::contraptions::BearingFacing::South,
        Face::North => machines::contraptions::BearingFacing::North,
    };
    machines::contraptions::bearing_mount(position, facing).ok()
}

/// Resolve a rotated registry state without mutating the world. Unsupported
/// property combinations fail closed so the caller can reject assembly.
pub(super) fn rotate_state_id(
    game: &Game<'_>,
    state_id: u32,
    axis: transmission::Axis,
    quarter_turns: i8,
) -> Option<u32> {
    let state = game.pack.assets.registry.state(BlockStateId(state_id))?;
    let core_axis = match axis {
        transmission::Axis::X => kinetic::Axis::X,
        transmission::Axis::Y => kinetic::Axis::Y,
        transmission::Axis::Z => kinetic::Axis::Z,
    };
    let properties = kinetic::rotate_block_properties(
        &state.properties,
        core_axis,
        i32::from(quarter_turns),
    )?;
    let descriptor = horizon_world::chunk::BlockState {
        name: state.name.clone(),
        properties,
    };
    game.pack.assets.registry.resolve(&descriptor).ok().map(|id| id.0)
}
/// Read-only bridge from the contraption capture API to loaded Horizon chunks.
/// Missing chunks are reported as unavailable instead of being mistaken for air.
struct HorizonCaptureWorld<'a, 'g> {
    game: &'a Game<'g>,
}
impl transmission::capture::CaptureWorld for HorizonCaptureWorld<'_, '_> {
    fn get_block(&self, position: Pos) -> std::result::Result<Option<u32>, String> {
        let chunk_key = (position[0] >> 4, position[2] >> 4);
        if !self.game.world.chunks.contains_key(&chunk_key) {
            return Ok(None);
        }
        Ok(Some(self.game.world.block(position[0], position[1], position[2]).0))
    }
}

/// Capture a bearing's connected structure from currently loaded world data.
/// This is preview-only: it never writes blocks or changes the bearing.
pub(super) fn capture_bearing_preview(
    game: &Game<'_>,
    bearing_position: [i32; 3],
    air_state_id: u32,
) -> Option<std::result::Result<Vec<transmission::contraption::BlockSnapshot>, transmission::capture::CaptureError>> {
    let mount = mechanical_bearing_mount(game, bearing_position)?;
    let rotation_axis = match mount.rotation_axis {
        kinetic::Axis::X => transmission::Axis::X,
        kinetic::Axis::Y => transmission::Axis::Y,
        kinetic::Axis::Z => transmission::Axis::Z,
    };
    let world = HorizonCaptureWorld { game };
    Some(machines::contraptions::capture_bearing(
        &world,
        mount,
        air_state_id,
        |state_id| {
            game.pack
                .assets
                .registry
                .state(BlockStateId(state_id))
                .is_some_and(|state| {
                    machines::contraptions::is_supported_bearing_block(&state.name)
                        && rotate_state_id(game, state_id, rotation_axis, 1).is_some()
                })
        },
    ))
}
/// Errors produced while preparing a registry-backed bearing preview.
#[derive(Debug)]
pub(super) enum BearingPreviewError {
    Capture(transmission::capture::CaptureError),
    Plan(transmission::contraption::PlanError),
    DestinationChunkUnloaded { position: [i32; 3] },
}

/// Build a registry-resolved one-step rotation preview. Every destination
/// outside the source footprint must be in a loaded chunk and currently air.
/// This does not mutate the world or authorize a later commit.
pub(super) fn plan_bearing_preview(
    game: &Game<'_>,
    bearing_position: [i32; 3],
    air_state_id: u32,
    quarter_turns: i8,
) -> Option<std::result::Result<Vec<transmission::contraption::PlannedBlock>, BearingPreviewError>> {
    let mount = mechanical_bearing_mount(game, bearing_position)?;
    let snapshots = match capture_bearing_preview(game, bearing_position, air_state_id)? {
        Ok(blocks) => blocks,
        Err(error) => return Some(Err(BearingPreviewError::Capture(error))),
    };
    let plan = match machines::contraptions::plan_bearing_rotation(
        &snapshots,
        mount,
        quarter_turns,
        [0, 0, 0],
        &std::collections::BTreeSet::new(),
        |state_id, axis, turns| rotate_state_id(game, state_id, axis, turns),
    ) {
        Ok(plan) => plan,
        Err(error) => return Some(Err(BearingPreviewError::Plan(error))),
    };

    let sources: std::collections::BTreeSet<[i32; 3]> =
        snapshots.iter().map(|block| block.position).collect();
    for block in &plan {
        if sources.contains(&block.destination) {
            continue;
        }
        let chunk_key = (block.destination[0] >> 4, block.destination[2] >> 4);
        if !game.world.chunks.contains_key(&chunk_key) {
            return Some(Err(BearingPreviewError::DestinationChunkUnloaded {
                position: block.destination,
            }));
        }
        if game.world.block(
            block.destination[0],
            block.destination[1],
            block.destination[2],
        ).0 != air_state_id {
            return Some(Err(BearingPreviewError::Plan(
                transmission::contraption::PlanError::Obstructed,
            )));
        }
    }
    Some(Ok(plan))
}


/// Mutable bridge used only by the authoritative server-side commit path.
/// Every write goes through Horizon's level API so normal chunk bookkeeping
/// and block update notifications remain owned by the engine.
struct HorizonContraptionWorld<'a, 'g> {
    game: &'a mut Game<'g>,
}
impl machines::contraptions::BlockWorld for HorizonContraptionWorld<'_, '_> {
    fn get_block(&self, position: Pos) -> std::result::Result<u32, String> {
        if !self.game.world.loaded(position[0], position[2]) {
            return Err("source or destination chunk is no longer loaded".into());
        }
        Ok(self.game.world.block(position[0], position[1], position[2]).0)
    }
    fn set_block(&mut self, position: Pos, state_id: u32) -> std::result::Result<(), String> {
        if !self.game.world.loaded(position[0], position[2]) {
            return Err("target chunk unloaded during contraption commit".into());
        }
        self.game
            .level_set(position, BlockStateId(state_id))
            .map_err(|_| "Horizon rejected a contraption block update".to_string())
    }
}

#[derive(Debug)]
pub(super) enum BearingCommitError {
    Preview(BearingPreviewError),
    UnsupportedBlockEntity { position: [i32; 3] },
    OutsideBuildHeight { position: [i32; 3] },
    Commit(machines::contraptions::CommitError),
}

/// Apply one discrete bearing quarter-turn. The allowlist contains only
/// state-only blocks; nevertheless, both source and destination block-entity
/// maps are checked immediately before mutation. No inventories or block
/// entities are silently discarded.
pub(super) fn commit_bearing_quarter_turn(
    game: &mut Game<'_>,
    bearing_position: [i32; 3],
    quarter_turns: i8,
) -> std::result::Result<usize, BearingCommitError> {
    let air = game
        .pack
        .assets
        .registry
        .default_state("minecraft:air")
        .ok_or(BearingCommitError::Preview(BearingPreviewError::Plan(
            transmission::contraption::PlanError::Obstructed,
        )))?
        .0;
    let plan = plan_bearing_preview(game, bearing_position, air, quarter_turns)
        .ok_or(BearingCommitError::Preview(BearingPreviewError::Plan(
            transmission::contraption::PlanError::Empty,
        )))?
        .map_err(BearingCommitError::Preview)?;
    for block in &plan {
        for position in [block.source, block.destination] {
            if position[1] < game.world.shape.min_y || position[1] >= game.world.shape.max_y() {
                return Err(BearingCommitError::OutsideBuildHeight { position });
            }
            let key = (position[0], position[1], position[2]);
            if game.world.block_entities.contains_key(&key) {
                return Err(BearingCommitError::UnsupportedBlockEntity { position });
            }
        }
    }
    // Destination block entities are rejected even if their block state looks
    // replaceable. The planner already proved all external destination cells
    // are air and all relevant chunks are loaded.
    let count = plan.len();
    let mut world = HorizonContraptionWorld { game };
    machines::contraptions::commit(&mut world, &plan, air)
        .map_err(BearingCommitError::Commit)?;
    Ok(count)
}

type BearingSectionKey = (i32, usize, i32);
#[derive(Default)]
struct BearingSectionScan {
    sections: BTreeMap<
        BearingSectionKey,
        (std::sync::Arc<horizon_client::chunk::Section>, Vec<[i32; 3]>),
    >,
}
fn all_mechanical_bearings(game: &Game<'_>) -> Vec<[i32; 3]> {
    thread_local! {
        static SCANS: std::cell::RefCell<BTreeMap<(std::path::PathBuf, String), BearingSectionScan>> =
            const { std::cell::RefCell::new(BTreeMap::new()) };
    }
    SCANS.with(|all| {
        let mut all = all.borrow_mut();
        if all.len() > 8 { all.clear(); }
        let cache = all
            .entry((game.save.root.clone(), format!("{:?}", game.dim)))
            .or_default();
        let mut live = std::collections::BTreeSet::new();
        let mut found = Vec::new();
        for (&(cx, cz), chunk) in &game.world.chunks {
            for (sy, section) in chunk.sections.iter().enumerate() {
                let key = (cx, sy, cz);
                live.insert(key);
                if cache.sections.get(&key).is_none_or(|(old, _)| !std::sync::Arc::ptr_eq(old, section)) {
                    let mut positions = Vec::new();
                    match section.blocks.uniform() {
                        Some(id) => {
                            if game.pack.assets.registry.state(BlockStateId(id))
                                .is_some_and(|state| state.name == "create:mechanical_bearing")
                            {
                                for i in 0..4096 {
                                    positions.push([
                                        cx * 16 + (i & 15) as i32,
                                        chunk.min_y() + sy as i32 * 16 + (i >> 8) as i32,
                                        cz * 16 + ((i >> 4) & 15) as i32,
                                    ]);
                                }
                            }
                        }
                        None => {
                            for i in 0..4096 {
                                let id = section.get(i);
                                if game.pack.assets.registry.state(BlockStateId(id))
                                    .is_some_and(|state| state.name == "create:mechanical_bearing")
                                {
                                    positions.push([
                                        cx * 16 + (i & 15) as i32,
                                        chunk.min_y() + sy as i32 * 16 + (i >> 8) as i32,
                                        cz * 16 + ((i >> 4) & 15) as i32,
                                    ]);
                                }
                            }
                        }
                    }
                    cache.sections.insert(key, (std::sync::Arc::clone(section), positions));
                }
                found.extend(cache.sections[&key].1.iter().copied());
            }
        }
        cache.sections.retain(|key, _| live.contains(key));
        found.sort_unstable();
        found
    })
}

/// A rising redstone edge performs one safe 90-degree move on the server.
/// Releasing and powering the bearing again advances the next quarter-turn.
pub(super) fn tick_bearing_contraptions(game: &mut Game<'_>) {
    if game.native_window() || game.remote.is_some() || game.title.is_some() {
        return;
    }
    type Key = (std::path::PathBuf, String, [i32; 3]);
    thread_local! {
        static POWERED: std::cell::RefCell<BTreeMap<Key, bool>> =
            const { std::cell::RefCell::new(BTreeMap::new()) };
    }
    let bearings = all_mechanical_bearings(game);
    let world_key = (game.save.root.clone(), format!("{:?}", game.dim));
    let live: std::collections::BTreeSet<[i32; 3]> = bearings.iter().copied().collect();
    POWERED.with(|map| {
        map.borrow_mut().retain(|(root, dim, pos), _| {
            root != &world_key.0 || dim != &world_key.1 || live.contains(pos)
        });
    });
    for position in bearings {
        let powered = game.with_level(|b, l, t| {
            b.has_neighbor_signal(l, t, BlockPos::new(position[0], position[1], position[2]))
        });
        let key = (world_key.0.clone(), world_key.1.clone(), position);
        let was_powered = POWERED.with(|map| map.borrow_mut().insert(key, powered).unwrap_or(false));
        let rising = powered && !was_powered;
        if rising {
            match commit_bearing_quarter_turn(game, position, 1) {
                Ok(moved) => game.native_chat(&format!("Create bearing: moved {moved} blocks by 90 degrees")),
                Err(BearingCommitError::Commit(machines::contraptions::CommitError::WriteFailed {
                    rollback_failures,
                    ..
                })) if !rollback_failures.is_empty() => {
                    game.native_chat("Create bearing: critical error; world rollback was incomplete");
                }
                Err(BearingCommitError::Commit(machines::contraptions::CommitError::WriteFailed { .. })) => {
                    game.native_chat("Create bearing: write failed; original block states were restored");
                }
                Err(_) => game.native_chat("Create bearing: assembly blocked; no block changes were applied"),
            }
        }
    }
}

pub(super) fn remember_hit(hit: Option<&Hit>) {
    HIT_FACE.with(|f| f.set(hit.map(|h| (h.pos, face(h.face)))));
}
pub(super) fn placed(
    game: &mut Game<'_>,
    pos: [i32; 3],
    state: BlockStateId,
) -> Result<BlockStateId> {
    let Some(s) = game.pack.assets.registry.state(state) else {
        return Ok(state);
    };
    let name = s.name.clone();
    if !name.starts_with("create:") {
        return Ok(state);
    }
    let Some((clicked, clicked_face)) = HIT_FACE.with(Cell::get) else {
        return Ok(state);
    };
    let normal = match clicked_face {
        Face::East => [1, 0, 0],
        Face::West => [-1, 0, 0],
        Face::Up => [0, 1, 0],
        Face::Down => [0, -1, 0],
        Face::North => [0, 0, -1],
        Face::South => [0, 0, 1],
    };
    if pos != clicked
        && pos
            != [
                clicked[0] + normal[0],
                clicked[1] + normal[1],
                clicked[2] + normal[2],
            ]
    {
        return Ok(state);
    };

    let sneak = game.keys.contains(&winit::keyboard::KeyCode::ShiftLeft);
    let horizontal = horizontal(game.yaw);
    let look = if game.pitch > 45.0 {
        Face::Down
    } else if game.pitch < -45.0 {
        Face::Up
    } else {
        horizontal
    };
    let kind = if s.properties.contains_key("facing") {
        if matches!(
            name.as_str(),
            "create:mechanical_press"
                | "create:mechanical_mixer"
                | "create:mechanical_crafter"
                | "create:millstone"
                | "create:belt"
                | "create:andesite_funnel"
                | "create:brass_funnel"
        ) {
            Placement::Upright
        } else {
            Placement::Directional
        }
    } else if s.properties.contains_key("axis") {
        if name.ends_with("water_wheel") {
            Placement::HorizontalAxial
        } else {
            Placement::Axial
        }
    } else {
        return Ok(state);
    };
    let mut neighbour = None;
    for d in [
        [0, 1, 0],
        [0, -1, 0],
        [1, 0, 0],
        [-1, 0, 0],
        [0, 0, 1],
        [0, 0, -1],
    ] {
        let p = [pos[0] + d[0], pos[1] + d[1], pos[2] + d[2]];
        if let Some(n) = game
            .pack
            .assets
            .registry
            .state(game.world.block(p[0], p[1], p[2]))
        {
            if n.name.starts_with("create:")
                && n.properties.contains_key("axis")
                && read_axis(n) == face(d).axis()
            {
                neighbour = Some(read_axis(n));
                break;
            }
        }
    }
    let orientation = kinetic::placement(kind, clicked_face, look, horizontal, sneak, neighbour);
    let orientation = if name == "create:gearbox" {
        let axis = clicked_face.axis();
        let axis = if neighbour == Some(axis) {
            if axis == Axis::Y { Axis::X } else { Axis::Y }
        } else {
            axis
        };
        Orientation::Axis(axis)
    } else {
        orientation
    };
    let (key, value) = match orientation {
        Orientation::Axis(a) => ("axis", axis_name(a)),
        Orientation::Facing(f) => ("facing", face_name(f)),
    };
    let new = game.with_props(state, &[(key, value)]).unwrap_or(state);
    if new != state {
        game.level_set(pos, new)?;
    }
    Ok(new)
}
pub(super) fn wrench_block(game: &mut Game<'_>, pos: [i32; 3]) -> Result<bool> {
    let state = game.world.block(pos[0], pos[1], pos[2]);
    let Some(s) = game.pack.assets.registry.state(state) else {
        return Ok(false);
    };
    if !s.name.starts_with("create:") {
        return Ok(false);
    }
    let (key, values): (&str, &[&str]) = if s.properties.contains_key("facing") {
        if matches!(
            s.name.as_str(),
            "create:mechanical_press"
                | "create:mechanical_mixer"
                | "create:mechanical_crafter"
                | "create:millstone"
                | "create:belt"
                | "create:andesite_funnel"
                | "create:brass_funnel"
        ) {
            ("facing", &["south", "west", "north", "east"])
        } else {
            ("facing", &["south", "west", "north", "east", "up", "down"])
        }
    } else if s.properties.contains_key("axis") {
        ("axis", &["x", "y", "z"])
    } else {
        return Ok(false);
    };
    let index = values
        .iter()
        .position(|v| s.properties.get(key).is_some_and(|s| s == v))
        .unwrap_or(0);
    let step = if game.keys.contains(&winit::keyboard::KeyCode::ShiftLeft) {
        values.len() - 1
    } else {
        1
    };
    let next = values[(index + step) % values.len()];
    if let Some(new) = game.with_props(state, &[(key, next)]) {
        game.level_set(pos, new)?;
        return Ok(true);
    }
    Ok(false)
}
struct Water<'a, 'b> {
    game: &'a Game<'b>,
}
impl FluidFlowWorld for Water<'_, '_> {
    type Error = std::io::Error;
    type Block = BlockStateId;
    fn fluid(&mut self, p: BlockPos) -> std::io::Result<FluidState> {
        Ok(self
            .game
            .res
            .behaviours()
            .fluid(self.game.world.block(p.x, p.y, p.z)))
    }
    fn block(&mut self, p: BlockPos) -> std::io::Result<BlockStateId> {
        Ok(self.game.world.block(p.x, p.y, p.z))
    }
    fn blocks_fluid_flow(&self, s: BlockStateId) -> bool {
        self.game
            .pack
            .assets
            .registry
            .state(s)
            .is_some_and(|s| self.game.pack.assets.blocks_fluid_flow.contains(&s.name))
    }
    fn is_ice_class(&self, s: BlockStateId) -> bool {
        self.game
            .res
            .facts()
            .get(s)
            .classes
            .iter()
            .any(|c| c.as_ref() == "IceBlock")
    }
    fn is_face_sturdy(
        &mut self,
        s: BlockStateId,
        _: BlockPos,
        d: horizon_core::geometry::Direction,
    ) -> std::io::Result<bool> {
        Ok(self.game.res.facts().get(s).sturdy_full & (1 << d as u8) != 0)
    }
}
#[derive(Default)]
struct Cache {
    world: usize,
    sections: BTreeMap<
        (i32, usize, i32),
        (
            std::sync::Arc<horizon_client::chunk::Section>,
            Vec<(Pos, u32)>,
        ),
    >,
    network: Network,
}
fn dynamic(name: &str) -> bool {
    matches!(
        name,
        "create:shaft"
            | "create:water_wheel"
            | "create:large_water_wheel"
            | "create:cogwheel"
            | "create:large_cogwheel"
            | "create:crushing_wheel"
    )
}
fn refresh(game: &Game<'_>, cache: &mut Cache) {
    let world = &game.world as *const _ as usize;
    if cache.world != world {
        *cache = Cache {
            world,
            ..Cache::default()
        };
    }
    let mut live = std::collections::BTreeSet::new();
    let mut nodes = BTreeMap::new();
    for (&(cx, cz), chunk) in &game.world.chunks {
        for (sy, section) in chunk.sections.iter().enumerate() {
            let key = (cx, sy, cz);
            live.insert(key);
            let token = std::sync::Arc::clone(section);
            let changed = cache
                .sections
                .get(&key)
                .is_none_or(|(old, _)| !std::sync::Arc::ptr_eq(old, &token));
            if changed {
                let mut found = vec![];
                // Skip uniform air/stone sections before walking the palette.
                if !section.blocks.uniform().is_some_and(|id| {
                    game.pack
                        .assets
                        .registry
                        .state(BlockStateId(id))
                        .is_none_or(|s| !dynamic(&s.name) && s.name != "create:creative_motor")
                }) {
                    for i in 0..4096 {
                        let id = section.get(i);
                        let Some(s) = game.pack.assets.registry.state(BlockStateId(id)) else {
                            continue;
                        };
                        if dynamic(&s.name) || s.name == "create:creative_motor" {
                            let pos = Pos(
                                cx * 16 + (i & 15) as i32,
                                chunk.min_y() + sy as i32 * 16 + (i >> 8) as i32,
                                cz * 16 + ((i >> 4) & 15) as i32,
                            );
                            found.push((pos, id));
                        }
                    }
                }
                cache.sections.insert(key, (token, found));
            }
            for &(pos, id) in &cache.sections[&key].1 {
                let s = game.pack.assets.registry.state(BlockStateId(id)).unwrap();
                let axis = if s.name == "create:creative_motor" {
                    match s.properties.get("facing").map(String::as_str) {
                        Some("east" | "west") => Axis::X,
                        Some("north" | "south") => Axis::Z,
                        _ => Axis::Y,
                    }
                } else {
                    read_axis(s)
                };
                let kind = if s.name == "create:shaft" {
                    Kind::Shaft
                } else if s.name == "create:creative_motor" {
                    Kind::CreativeMotor(16.0)
                } else {
                    Kind::WaterWheel
                };
                let mut node = Node::new(axis, kind);
                if let Some(old) = cache.network.nodes.get(&pos) {
                    node.angle = old.angle;
                }
                nodes.insert(pos, node);
            }
        }
    }
    cache.sections.retain(|k, _| live.contains(k));
    cache.network.nodes = nodes;
}
fn flows(game: &Game<'_>, network: &Network) -> BTreeMap<Pos, Vec<FlowSample>> {
    let mut out = BTreeMap::new();
    let mut water = Water { game };
    for (&pos, node) in &network.nodes {
        if !matches!(node.kind, Kind::WaterWheel) {
            continue;
        }
        let s = game
            .pack
            .assets
            .registry
            .state(game.world.block(pos.0, pos.1, pos.2))
            .unwrap();
        let radius: i32 = if s.name == "create:large_water_wheel" {
            2
        } else {
            1
        };
        let mut samples = vec![];
        for u in -radius..=radius {
            for v in -radius..=radius {
                if u.abs() != radius && v.abs() != radius {
                    continue;
                }
                let offset = match node.axis {
                    Axis::X => [0, u, v],
                    Axis::Y => [u, 0, v],
                    Axis::Z => [u, v, 0],
                };
                let p = BlockPos::new(pos.0 + offset[0], pos.1 + offset[1], pos.2 + offset[2]);
                let Ok(fluid) = water.fluid(p) else { continue };
                if fluid.kind() != horizon_world::fluid::FluidKind::Water {
                    continue;
                }
                if let Ok(flow) = horizon_world::fluid_flow::flow_at(&mut water, fluid, p) {
                    samples.push(FlowSample {
                        offset: offset.map(f64::from),
                        velocity: [flow.x, flow.y, flow.z],
                    });
                }
            }
        }
        out.insert(pos, samples);
    }
    out
}
pub(super) fn draw_rotation(
    game: &mut Game<'_>,
    camera: glam::DVec3,
    alpha: f64,
    out: &mut Vec<Vertex>,
) {
    static CACHE: OnceLock<Mutex<Cache>> = OnceLock::new();
    let Ok(mut cache) = CACHE.get_or_init(|| Mutex::new(Cache::default())).lock() else {
        return;
    };
    refresh(game, &mut cache);
    for (&pos, node) in &cache.network.nodes {
        let at =
            glam::DVec3::new(pos.0 as f64 + 0.5, pos.1 as f64 + 0.5, pos.2 as f64 + 0.5) - camera;
        if at.length_squared() > 96.0 * 96.0 {
            continue;
        }
        let state_id = game.world.block(pos.0, pos.1, pos.2);
        let Some(state) = game.pack.assets.registry.state(state_id) else {
            continue;
        };
        if !dynamic(&state.name) {
            continue;
        }
        let item = ItemStack::new(&state.name, 1);
        let model = game.resolve_item(
            &item,
            horizon_assets::item_model::DisplayContext::None,
            None,
            0,
        );
        let rotation = glam::Mat4::from_axis_angle(
            match node.axis {
                Axis::X => glam::Vec3::X,
                Axis::Y => glam::Vec3::Y,
                Axis::Z => glam::Vec3::Z,
            },
            rotation_angle(game, (pos.0, pos.1, pos.2), alpha as f32).to_radians(),
        );
        let orientation = match node.axis {
            Axis::Y => glam::Mat4::IDENTITY,
            Axis::X => glam::Mat4::from_rotation_z(-std::f32::consts::FRAC_PI_2),
            Axis::Z => glam::Mat4::from_rotation_x(std::f32::consts::FRAC_PI_2),
        };
        let pose = glam::Mat4::from_translation(at.as_vec3()) * rotation * orientation;
        game.submit_item_world(
            &model,
            pose,
            horizon_client::block_entity_render::vertex_light(
                game.world.light(pos.0, pos.1, pos.2),
            ),
            out,
        );
    }
}
pub(super) fn draw_pages(game: &mut Game<'_>, batch: &mut HudBatch) {
    if game.screen != Screen::Creative
        || !game
            .creative_screen
            .tabs
            .iter()
            .any(|t| t.id == "create:main")
    {
        return;
    }
    let (x, y) = Game::creative_origin(batch);
    let page = horizon_client::mod_content::create_preview_support::PAGE.load(Ordering::Relaxed);
    batch.fill(
        &game.gui.atlas,
        x + 65.0,
        y - 48.0,
        65.0,
        17.0,
        rgba(35, 35, 35, 255),
    );
    batch.text(
        &game.gui.atlas,
        &format!("<   {} / 2   >", page + 1),
        x + 68.0,
        y - 44.0,
        u32::MAX,
        false,
    );
}
pub(super) fn click_page(game: &mut Game<'_>) -> bool {
    let Some(r) = &game.renderer else {
        return false;
    };
    let batch = HudBatch::new([r.config.width, r.config.height]);
    let (x, y) = Game::creative_origin(&batch);
    let (mx, my) = game.cursor;
    if mx < x + 65.0 || mx >= x + 130.0 || my < y - 48.0 || my >= y - 31.0 {
        return false;
    }
    let page = &horizon_client::mod_content::create_preview_support::PAGE;
    let target = 1 - page.load(Ordering::Relaxed);
    let index = game.creative_screen.tabs.iter().position(|t| {
        if target == 1 {
            t.id == "create:main"
        } else {
            t.id != "create:main" && !t.search && !t.inventory
        }
    });
    let Some(index) = index else { return false };
    page.store(target, Ordering::Relaxed);
    super::select_creative_tab(&mut game.creative_screen, &mut game.inv_clicks, index);
    game.inv_drag = None;
    game.last_inv_click = None;
    true
}
