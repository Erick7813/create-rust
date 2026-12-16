//! Transactional world application for a planned moving contraption.
//!
//! This layer is independent of Horizon. A native adapter implements
//! BlockWorld using the server-side world API and calls commit while holding
//! the world's mutation lock for the current tick. Inventory/block-entity
//! transfer is intentionally not attempted here: it needs host-specific
//! serialization and ownership rules.

use std::collections::{BTreeMap, BTreeSet};

use create_kinetics::{Pos, contraption::{MAX_CONTRAPTION_BLOCKS, PlannedBlock}};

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
}
