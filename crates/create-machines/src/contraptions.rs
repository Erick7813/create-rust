//! Transactional world application for a planned moving contraption.
//!
//! This layer is independent of Horizon. A native adapter implements
//! BlockWorld using the server-side world API and calls commit while holding
//! the world's mutation lock for the current tick. Inventory/block-entity
//! transfer is intentionally not attempted here: it needs host-specific
//! serialization and ownership rules.

use std::collections::{BTreeMap, BTreeSet};

use super::kinetics::{Pos, contraption::{MAX_CONTRAPTION_BLOCKS, PlannedBlock}};

/// Conservative first-pass whitelist for bearing preview assembly.
///
/// These entries are deliberately limited to simple Create structural/kinetic
/// blocks whose data is represented by their block state in this prototype.
/// Unknown names are rejected; in particular, inventories, processing blocks,
/// bearings, controllers and vanilla terrain are never swept into a structure.
pub fn is_supported_bearing_block(name: &str) -> bool {
    matches!(
        name,
        "create:shaft"
            | "create:cogwheel"
            | "create:large_cogwheel"
            | "create:andesite_casing"
            | "create:brass_casing"
            | "create:copper_casing"
            | "create:railway_casing"
            | "create:industrial_iron_block"
    )
}

/// Geometry resolved from a Create mechanical bearing block state.
///
/// `facing` is supplied by the host after reading the registry property. The
/// adjacent block in that direction is the first candidate structure block;
/// the bearing itself remains stationary and is the rotation pivot.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BearingFacing { East, West, Up, Down, South, North }

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct BearingMount {
    pub bearing: Pos,
    pub assembly_seed: Pos,
    pub facing: BearingFacing,
    pub rotation_axis: super::kinetics::Axis,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum BearingMountError {
    CoordinateOverflow,
}

/// Resolve a bearing's first structure position using its registry facing.
///
/// This helper does not decide whether the bearing is engaged or whether the
/// candidate structure is valid. The host must verify those conditions and
/// keep the bearing out of the movable-state predicate.
pub fn bearing_mount(
    bearing: Pos,
    facing: BearingFacing,
) -> Result<BearingMount, BearingMountError> {
    let direction = match facing {
        BearingFacing::East => [1, 0, 0],
        BearingFacing::West => [-1, 0, 0],
        BearingFacing::Up => [0, 1, 0],
        BearingFacing::Down => [0, -1, 0],
        BearingFacing::South => [0, 0, 1],
        BearingFacing::North => [0, 0, -1],
    };
    let assembly_seed = [
        bearing[0].checked_add(direction[0]).ok_or(BearingMountError::CoordinateOverflow)?,
        bearing[1].checked_add(direction[1]).ok_or(BearingMountError::CoordinateOverflow)?,
        bearing[2].checked_add(direction[2]).ok_or(BearingMountError::CoordinateOverflow)?,
    ];
    Ok(BearingMount {
        bearing,
        assembly_seed,
        facing,
        rotation_axis: match facing {
            BearingFacing::East | BearingFacing::West => super::kinetics::Axis::X,
            BearingFacing::Up | BearingFacing::Down => super::kinetics::Axis::Y,
            BearingFacing::South | BearingFacing::North => super::kinetics::Axis::Z,
        },
    })
}

/// Build a complete rotation plan around a bearing's stationary pivot.
///
/// The state callback must resolve every rotated state through the host
/// registry. No world writes occur here.
pub fn plan_bearing_rotation(
    blocks: &[super::kinetics::contraption::BlockSnapshot],
    mount: BearingMount,
    quarter_turns: i8,
    translation: Pos,
    occupied: &BTreeSet<Pos>,
    rotate_state: impl FnMut(u32, super::kinetics::Axis, i8) -> Option<u32>,
) -> Result<
    Vec<PlannedBlock>,
    super::kinetics::contraption::PlanError,
> {
    let transform = super::kinetics::contraption::Transform {
        pivot: mount.bearing,
        translation,
        axis: mount.rotation_axis,
        quarter_turns,
    };
    super::kinetics::contraption::plan_with_state_transform(
        blocks,
        transform,
        occupied,
        rotate_state,
    )
}

/// Capture the connected structure adjacent to a resolved bearing mount.
///
/// The host predicate must reject the bearing and every block whose entity or
/// directional behavior cannot yet be preserved. Capture remains read-only.
pub fn capture_bearing(
    world: &impl super::kinetics::capture::CaptureWorld,
    mount: BearingMount,
    air_state_id: u32,
    can_move: impl FnMut(u32) -> bool,
) -> Result<
    Vec<super::kinetics::contraption::BlockSnapshot>,
    super::kinetics::capture::CaptureError,
> {
    super::kinetics::capture::capture_connected(
        world,
        mount.assembly_seed,
        air_state_id,
        can_move,
    )
}

/// Minimal server-world operations needed to relocate a set of block states.
pub trait BlockWorld {
    /// Read the registry state ID at a world position.
    fn get_block(&self, position: Pos) -> Result<u32, String>;

    /// Replace the registry state ID at a world position.
    fn set_block(&mut self, position: Pos, state_id: u32) -> Result<(), String>;
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CommitError {
    Empty,
    TooManyBlocks,
    AirStateInPlan,
    DuplicateSource,
    DuplicateDestination,
    SourceChanged { position: Pos, expected: u32, actual: u32 },
    DestinationOccupied { position: Pos, actual: u32 },
    ReadFailed { position: Pos, reason: String },
    WriteFailed { position: Pos, reason: String, rollback_failures: Vec<(Pos, String)> },
}

/// Apply a previously validated transform plan.
///
/// The operation first snapshots every source and destination, checks that
/// sources have not changed and that external destinations are empty, then
/// clears all sources and writes all destinations. If any write fails, it
/// attempts to restore every affected position from the snapshot.
///
/// The caller must prevent concurrent world edits for the duration of this
/// call. Block entities, inventories, scheduled ticks and entities are not
/// moved by this primitive and must be handled by a higher native layer.
pub fn commit(
    world: &mut impl BlockWorld,
    blocks: &[PlannedBlock],
    air_state_id: u32,
) -> Result<(), CommitError> {
    if blocks.is_empty() {
        return Err(CommitError::Empty);
    }
    if blocks.len() > MAX_CONTRAPTION_BLOCKS {
        return Err(CommitError::TooManyBlocks);
    }
    if blocks.iter().any(|block| block.state_id == air_state_id) {
        return Err(CommitError::AirStateInPlan);
    }

    let mut sources = BTreeSet::new();
    let mut destinations = BTreeSet::new();
    for block in blocks {
        if !sources.insert(block.source) {
            return Err(CommitError::DuplicateSource);
        }
        if !destinations.insert(block.destination) {
            return Err(CommitError::DuplicateDestination);
        }
    }

    let affected: BTreeSet<Pos> = sources.union(&destinations).copied().collect();
    let mut before = BTreeMap::new();
    for position in affected {
        let state = world.get_block(position).map_err(|reason| CommitError::ReadFailed {
            position,
            reason,
        })?;
        before.insert(position, state);
    }

    for block in blocks {
        let actual = before[&block.source];
        if actual != block.state_id {
            return Err(CommitError::SourceChanged {
                position: block.source,
                expected: block.state_id,
                actual,
            });
        }
        let destination_state = before[&block.destination];
        if !sources.contains(&block.destination) && destination_state != air_state_id {
            return Err(CommitError::DestinationOccupied {
                position: block.destination,
                actual: destination_state,
            });
        }
    }

    // Clearing first permits swaps and rotations whose destinations overlap
    // the original source footprint.
    let mut writes = Vec::with_capacity(sources.len() + blocks.len());
    for position in &sources {
        writes.push((*position, air_state_id));
    }
    for block in blocks {
        writes.push((block.destination, block.state_id));
    }

    for (position, state_id) in writes {
        if let Err(reason) = world.set_block(position, state_id) {
            let mut rollback_failures = Vec::new();
            for (&restore_position, &restore_state) in &before {
                if let Err(error) = world.set_block(restore_position, restore_state) {
                    rollback_failures.push((restore_position, error));
                }
            }
            return Err(CommitError::WriteFailed {
                position,
                reason,
                rollback_failures,
            });
        }
    }

    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct FakeWorld {
        blocks: BTreeMap<Pos, u32>,
        fail_at_write: Option<usize>,
        writes: usize,
    }

    impl BlockWorld for FakeWorld {
        fn get_block(&self, position: Pos) -> Result<u32, String> {
            Ok(*self.blocks.get(&position).unwrap_or(&0))
        }

        fn set_block(&mut self, position: Pos, state_id: u32) -> Result<(), String> {
            self.writes += 1;
            if self.fail_at_write == Some(self.writes) {
                return Err("simulated write failure".into());
            }
            if state_id == 0 {
                self.blocks.remove(&position);
            } else {
                self.blocks.insert(position, state_id);
            }
            Ok(())
        }
    }

    #[test]
    fn bearing_mount_points_to_adjacent_structure_and_uses_facing_axis() {
        use super::super::kinetics::Axis;
        let cases = [
            (BearingFacing::East, [5, 4, 3], Axis::X),
            (BearingFacing::West, [3, 4, 3], Axis::X),
            (BearingFacing::Up, [4, 5, 3], Axis::Y),
            (BearingFacing::Down, [4, 3, 3], Axis::Y),
            (BearingFacing::South, [4, 4, 4], Axis::Z),
            (BearingFacing::North, [4, 4, 2], Axis::Z),
        ];
        for (facing, seed, axis) in cases {
            let mount = bearing_mount([4, 4, 3], facing).unwrap();
            assert_eq!(mount.assembly_seed, seed);
            assert_eq!(mount.rotation_axis, axis);
            assert_eq!(mount.bearing, [4, 4, 3]);
        }
    }

    #[test]
    fn bearing_rotation_plans_around_the_stationary_mount() {
        use super::super::kinetics::contraption::BlockSnapshot;
        let mount = bearing_mount([0, 0, 0], BearingFacing::East).unwrap();
        let blocks = [BlockSnapshot {
            position: [0, 1, 0],
            state_id: 17,
        }];
        let plan = plan_bearing_rotation(
            &blocks,
            mount,
            1,
            [0, 0, 0],
            &BTreeSet::new(),
            |state, _, _| Some(state),
        )
        .unwrap();
        assert_eq!(plan[0].source, [0, 1, 0]);
        assert_eq!(plan[0].destination, [0, 0, 1]);
        assert_eq!(plan[0].state_id, 17);
    }

    impl super::super::kinetics::capture::CaptureWorld for FakeWorld {
        fn get_block(&self, position: Pos) -> Result<Option<u32>, String> {
            Ok(Some(*self.blocks.get(&position).unwrap_or(&0)))
        }
    }

    #[test]
    fn capture_bearing_starts_in_front_and_keeps_bearing_stationary() {
        use super::super::kinetics::Axis;
        let mount = bearing_mount([0, 0, 0], BearingFacing::East).unwrap();
        let mut world = FakeWorld::default();
        world.blocks.insert([0, 0, 0], 90); // bearing
        world.blocks.insert([1, 0, 0], 11);
        world.blocks.insert([2, 0, 0], 12);
        let captured = capture_bearing(&world, mount, 0, |state| state != 90).unwrap();
        assert_eq!(
            captured.iter().map(|b| (b.position, b.state_id)).collect::<Vec<_>>(),
            vec![([1, 0, 0], 11), ([2, 0, 0], 12)]
        );
        assert_eq!(mount.rotation_axis, Axis::X);
        assert_eq!(world.blocks.get(&[0, 0, 0]), Some(&90));
    }

    #[test]
    fn bearing_mount_rejects_coordinate_overflow() {
        
        assert_eq!(
            bearing_mount([i32::MAX, 0, 0], BearingFacing::East),
            Err(BearingMountError::CoordinateOverflow)
        );
    }

    fn block(source: Pos, destination: Pos, state_id: u32) -> PlannedBlock {
        PlannedBlock { source, destination, state_id }
    }

    #[test]
    fn commits_translation_and_preserves_each_state() {
        let mut world = FakeWorld::default();
        world.blocks.insert([0, 0, 0], 11);
        world.blocks.insert([1, 0, 0], 12);
        commit(
            &mut world,
            &[block([0, 0, 0], [5, 0, 0], 11), block([1, 0, 0], [6, 0, 0], 12)],
            0,
        ).unwrap();
        assert_eq!(world.blocks.get(&[0, 0, 0]), None);
        assert_eq!(world.blocks.get(&[1, 0, 0]), None);
        assert_eq!(world.blocks.get(&[5, 0, 0]), Some(&11));
        assert_eq!(world.blocks.get(&[6, 0, 0]), Some(&12));
    }

    #[test]
    fn supports_rotation_inside_the_original_footprint() {
        let mut world = FakeWorld::default();
        world.blocks.insert([0, 0, 0], 21);
        world.blocks.insert([1, 0, 0], 22);
        commit(
            &mut world,
            &[block([0, 0, 0], [1, 0, 0], 21), block([1, 0, 0], [0, 0, 0], 22)],
            0,
        ).unwrap();
        assert_eq!(world.blocks.get(&[0, 0, 0]), Some(&22));
        assert_eq!(world.blocks.get(&[1, 0, 0]), Some(&21));
    }

    #[test]
    fn rejects_stale_source_without_mutating_world() {
        let mut world = FakeWorld::default();
        world.blocks.insert([0, 0, 0], 99);
        let before = world.blocks.clone();
        let error = commit(&mut world, &[block([0, 0, 0], [2, 0, 0], 11)], 0).unwrap_err();
        assert_eq!(error, CommitError::SourceChanged {
            position: [0, 0, 0], expected: 11, actual: 99
        });
        assert_eq!(world.blocks, before);
        assert_eq!(world.writes, 0);
    }

    #[test]
    fn rejects_external_obstruction_without_mutating_world() {
        let mut world = FakeWorld::default();
        world.blocks.insert([0, 0, 0], 11);
        world.blocks.insert([2, 0, 0], 77);
        let before = world.blocks.clone();
        let error = commit(&mut world, &[block([0, 0, 0], [2, 0, 0], 11)], 0).unwrap_err();
        assert_eq!(error, CommitError::DestinationOccupied { position: [2, 0, 0], actual: 77 });
        assert_eq!(world.blocks, before);
        assert_eq!(world.writes, 0);
    }

    #[test]
    fn rolls_back_all_positions_after_a_write_failure() {
        let mut world = FakeWorld::default();
        world.blocks.insert([0, 0, 0], 11);
        world.blocks.insert([1, 0, 0], 12);
        let before = world.blocks.clone();
        // First clear succeeds; second clear fails. Rollback writes are allowed.
        world.fail_at_write = Some(2);
        let error = commit(
            &mut world,
            &[block([0, 0, 0], [5, 0, 0], 11), block([1, 0, 0], [6, 0, 0], 12)],
            0,
        ).unwrap_err();
        assert!(matches!(error, CommitError::WriteFailed { rollback_failures, .. } if rollback_failures.is_empty()));
        assert_eq!(world.blocks, before);
    }

    #[test]
    fn rejects_unbounded_or_air_only_plans_before_world_reads() {
        let mut world = FakeWorld::default();
        assert_eq!(commit(&mut world, &[], 0), Err(CommitError::Empty));
        assert_eq!(
            commit(&mut world, &[block([0,0,0], [1,0,0], 0)], 0),
            Err(CommitError::AirStateInPlan)
        );
        let oversized = vec![block([0,0,0], [1,0,0], 1); MAX_CONTRAPTION_BLOCKS + 1];
        assert_eq!(commit(&mut world, &oversized, 0), Err(CommitError::TooManyBlocks));
        assert_eq!(world.writes, 0);
    }

    #[test]
    fn rejects_duplicate_sources_and_destinations() {
        let mut world = FakeWorld::default();
        assert_eq!(
            commit(&mut world, &[block([0,0,0],[2,0,0],1), block([0,0,0],[3,0,0],1)], 0),
            Err(CommitError::DuplicateSource)
        );
        assert_eq!(
            commit(&mut world, &[block([0,0,0],[2,0,0],1), block([1,0,0],[2,0,0],2)], 0),
            Err(CommitError::DuplicateDestination)
        );
    }
    #[test]
    fn bearing_capture_plan_and_commit_move_only_the_connected_structure() {
        use super::super::kinetics::contraption::BlockSnapshot;

        let mount = bearing_mount([0, 0, 0], BearingFacing::East).unwrap();
        let mut world = FakeWorld::default();
        world.blocks.insert([0, 0, 0], 90); // stationary bearing
        world.blocks.insert([1, 0, 0], 11); // seed on the bearing axis
        world.blocks.insert([1, 1, 0], 12); // rotates around the bearing
        world.blocks.insert([8, 0, 0], 77); // disconnected structure

        let captured = capture_bearing(&world, mount, 0, |state| state == 11 || state == 12).unwrap();
        assert_eq!(captured.len(), 2);
        let plan = plan_bearing_rotation(
            &captured,
            mount,
            1,
            [0, 0, 0],
            &BTreeSet::new(),
            |state, _, _| Some(state),
        ).unwrap();

        commit(&mut world, &plan, 0).unwrap();
        assert_eq!(world.blocks.get(&[0, 0, 0]), Some(&90));
        assert_eq!(world.blocks.get(&[1, 0, 0]), Some(&11));
        assert_eq!(world.blocks.get(&[1, 0, 1]), Some(&12));
        assert_eq!(world.blocks.get(&[8, 0, 0]), Some(&77));
        assert_eq!(world.blocks.get(&[1, 1, 0]), None);
    }

    #[test]
    fn bearing_whitelist_accepts_only_reviewed_state_only_blocks() {
        for name in [
            "create:shaft",
            "create:cogwheel",
            "create:large_cogwheel",
            "create:andesite_casing",
            "create:brass_casing",
            "create:copper_casing",
            "create:railway_casing",
            "create:industrial_iron_block",
        ] {
            assert!(is_supported_bearing_block(name), "{name}");
        }
        for name in [
            "minecraft:stone",
            "create:mechanical_bearing",
            "create:mechanical_press",
            "create:deployer",
            "create:basin",
            "create:unknown_block",
        ] {
            assert!(!is_supported_bearing_block(name), "{name}");
        }
    }

}
