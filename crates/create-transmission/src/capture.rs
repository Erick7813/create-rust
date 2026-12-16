//! Bounded connected-component capture for moving contraptions.
//!
//! The host decides which block states are movable. This module never assumes
//! that every non-air block can move: bearings, block entities, protected
//! blocks and unsupported states must be rejected by the host predicate.
//! Encountering an unloaded neighbor fails closed so a partial structure is
//! never mistaken for a complete assembly.

use std::collections::{BTreeMap, VecDeque};

use crate::Pos;

use super::contraption::{BlockSnapshot, MAX_CONTRAPTION_BLOCKS};

/// Read a block state. None means that the position is outside loaded world
/// data; Some(air_state_id) represents a loaded air block.
pub trait CaptureWorld {
    fn get_block(&self, position: Pos) -> Result<Option<u32>, String>;
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum CaptureError {
    SeedNotMovable,
    UnloadedBoundary { position: Pos },
    TooManyBlocks,
    CoordinateOverflow,
    ReadFailed { position: Pos, reason: String },
}

/// Capture the six-connected movable component containing seed.
///
/// The host predicate should be conservative and reject blocks whose state,
/// block entity or behavior cannot safely be transported. The capture is
/// bounded to MAX_CONTRAPTION_BLOCKS and fails if any frontier neighbor is
/// unloaded. No world mutation occurs.
pub fn capture_connected(
    world: &impl CaptureWorld,
    seed: Pos,
    air_state_id: u32,
    mut can_move: impl FnMut(u32) -> bool,
) -> Result<Vec<BlockSnapshot>, CaptureError> {
    let seed_state = read(world, seed)?;
    if seed_state == air_state_id || !can_move(seed_state) {
        return Err(CaptureError::SeedNotMovable);
    }

    let mut captured = BTreeMap::new();
    let mut queue = VecDeque::from([seed]);
    captured.insert(seed, seed_state);

    while let Some(position) = queue.pop_front() {
        for direction in [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]] {
            let neighbor = [
                position[0].checked_add(direction[0]).ok_or(CaptureError::CoordinateOverflow)?,
                position[1].checked_add(direction[1]).ok_or(CaptureError::CoordinateOverflow)?,
                position[2].checked_add(direction[2]).ok_or(CaptureError::CoordinateOverflow)?,
            ];
            if captured.contains_key(&neighbor) {
                continue;
            }
            let state = read(world, neighbor)?;
            if state == air_state_id || !can_move(state) {
                continue;
            }
            captured.insert(neighbor, state);
            if captured.len() > MAX_CONTRAPTION_BLOCKS {
                return Err(CaptureError::TooManyBlocks);
            }
            queue.push_back(neighbor);
        }
    }

    Ok(captured
        .into_iter()
        .map(|(position, state_id)| BlockSnapshot { position, state_id })
        .collect())
}

fn read(world: &impl CaptureWorld, position: Pos) -> Result<u32, CaptureError> {
    world
        .get_block(position)
        .map_err(|reason| CaptureError::ReadFailed { position, reason })?
        .ok_or(CaptureError::UnloadedBoundary { position })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{BTreeMap, BTreeSet};

    #[derive(Default)]
    struct FakeWorld {
        blocks: BTreeMap<Pos, u32>,
        unloaded: BTreeSet<Pos>,
    }

    impl CaptureWorld for FakeWorld {
        fn get_block(&self, position: Pos) -> Result<Option<u32>, String> {
            if self.unloaded.contains(&position) {
                return Ok(None);
            }
            Ok(Some(*self.blocks.get(&position).unwrap_or(&0)))
        }
    }

    #[test]
    fn captures_only_the_connected_movable_component_in_stable_order() {
        let mut world = FakeWorld::default();
        world.blocks.insert([0, 0, 0], 10);
        world.blocks.insert([1, 0, 0], 11);
        world.blocks.insert([2, 0, 0], 12);
        world.blocks.insert([5, 0, 0], 13);
        let result = capture_connected(&world, [1, 0, 0], 0, |state| state < 13).unwrap();
        assert_eq!(
            result.iter().map(|b| (b.position, b.state_id)).collect::<Vec<_>>(),
            vec![([0, 0, 0], 10), ([1, 0, 0], 11), ([2, 0, 0], 12)]
        );
    }

    #[test]
    fn rejects_air_or_fixed_seed() {
        let world = FakeWorld::default();
        assert_eq!(capture_connected(&world, [0, 0, 0], 0, |_| true), Err(CaptureError::SeedNotMovable));
        let mut world = FakeWorld::default();
        world.blocks.insert([0, 0, 0], 99);
        assert_eq!(capture_connected(&world, [0, 0, 0], 0, |_| false), Err(CaptureError::SeedNotMovable));
    }

    #[test]
    fn fails_closed_at_unloaded_frontier() {
        let mut world = FakeWorld::default();
        world.blocks.insert([0, 0, 0], 1);
        world.unloaded.insert([1, 0, 0]);
        assert_eq!(
            capture_connected(&world, [0, 0, 0], 0, |_| true),
            Err(CaptureError::UnloadedBoundary { position: [1, 0, 0] })
        );
    }

    #[test]
    fn rejects_components_larger_than_the_mobile_safe_limit() {
        let mut world = FakeWorld::default();
        for x in 0..=(MAX_CONTRAPTION_BLOCKS as i32) {
            world.blocks.insert([x, 0, 0], 1);
        }
        assert_eq!(
            capture_connected(&world, [0, 0, 0], 0, |_| true),
            Err(CaptureError::TooManyBlocks)
        );
    }

    #[test]
    fn reports_coordinate_overflow_instead_of_wrapping() {
        let mut world = FakeWorld::default();
        world.blocks.insert([i32::MAX, 0, 0], 1);
        assert_eq!(
            capture_connected(&world, [i32::MAX, 0, 0], 0, |_| true),
            Err(CaptureError::CoordinateOverflow)
        );
    }
}
