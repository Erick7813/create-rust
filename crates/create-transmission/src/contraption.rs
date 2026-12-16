//! Deterministic geometry primitives for moving Create-style contraptions.
//!
//! This module deliberately does not read or mutate a Horizon world. The native
//! adapter is responsible for collecting block snapshots and applying a
//! successful plan atomically. Keeping the transform planner host-independent
//! makes coordinate, collision and size rules testable without a running game.

use std::collections::BTreeSet;

use crate::{Axis, Pos};

/// Hard upper bound for one assembled structure. This prevents accidental
/// unbounded scans and keeps plans predictable on mobile devices.
pub const MAX_CONTRAPTION_BLOCKS: usize = 4096;

/// A block captured from the stationary world.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct BlockSnapshot {
    /// World position before assembly.
    pub position: Pos,
    /// Host registry state identifier. The native adapter owns its meaning.
    pub state_id: u32,
}

/// Integer quarter-turns around a pivot. Positive turns follow the right-hand
/// rule around the selected positive axis.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Transform {
    pub pivot: Pos,
    pub translation: Pos,
    pub axis: Axis,
    pub quarter_turns: i8,
}

/// A planned destination for a captured block.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct PlannedBlock {
    pub source: Pos,
    pub destination: Pos,
    pub state_id: u32,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum PlanError {
    Empty,
    TooManyBlocks,
    DuplicateSource,
    CoordinateOverflow,
    DestinationOverlap,
    Obstructed,
    StateTransformFailed,
}

/// Build a complete destination plan without mutating the world.
///
/// occupied is the set of positions currently occupied by blocks that are
/// not part of this moving structure. The caller must exclude the captured
/// source positions from this set. A failed plan has no side effects.
pub fn plan(
    blocks: &[BlockSnapshot],
    transform: Transform,
    occupied: &BTreeSet<Pos>,
) -> Result<Vec<PlannedBlock>, PlanError> {
    plan_with_state_transform(blocks, transform, occupied, |state_id, _, _| Some(state_id))
}

/// Build a plan while letting the host rotate each block's state properties.
///
/// Geometry stays independent from Horizon's registry. The callback receives
/// the original state ID, rotation axis and normalized quarter-turn count and
/// returns the host's rotated state ID. Return None when a state cannot be
/// represented after rotation; the whole plan is rejected before mutation.
pub fn plan_with_state_transform(
    blocks: &[BlockSnapshot],
    transform: Transform,
    occupied: &BTreeSet<Pos>,
    mut rotate_state: impl FnMut(u32, Axis, i8) -> Option<u32>,
) -> Result<Vec<PlannedBlock>, PlanError> {
    if blocks.is_empty() {
        return Err(PlanError::Empty);
    }
    if blocks.len() > MAX_CONTRAPTION_BLOCKS {
        return Err(PlanError::TooManyBlocks);
    }

    let mut sources = BTreeSet::new();
    for block in blocks {
        if !sources.insert(block.position) {
            return Err(PlanError::DuplicateSource);
        }
    }

    let turns = transform.quarter_turns.rem_euclid(4);
    let mut destinations = BTreeSet::new();
    let mut result = Vec::with_capacity(blocks.len());

    for block in blocks {
        let relative = [
            block.position[0]
                .checked_sub(transform.pivot[0])
                .ok_or(PlanError::CoordinateOverflow)?,
            block.position[1]
                .checked_sub(transform.pivot[1])
                .ok_or(PlanError::CoordinateOverflow)?,
            block.position[2]
                .checked_sub(transform.pivot[2])
                .ok_or(PlanError::CoordinateOverflow)?,
        ];
        let rotated = rotate(relative, transform.axis, turns)
            .ok_or(PlanError::CoordinateOverflow)?;
        let destination = [
            transform.pivot[0]
                .checked_add(rotated[0])
                .and_then(|v| v.checked_add(transform.translation[0]))
                .ok_or(PlanError::CoordinateOverflow)?,
            transform.pivot[1]
                .checked_add(rotated[1])
                .and_then(|v| v.checked_add(transform.translation[1]))
                .ok_or(PlanError::CoordinateOverflow)?,
            transform.pivot[2]
                .checked_add(rotated[2])
                .and_then(|v| v.checked_add(transform.translation[2]))
                .ok_or(PlanError::CoordinateOverflow)?,
        ];

        if !destinations.insert(destination) {
            return Err(PlanError::DestinationOverlap);
        }
        if occupied.contains(&destination) && !sources.contains(&destination) {
            return Err(PlanError::Obstructed);
        }
        let state_id = rotate_state(block.state_id, transform.axis, turns)
            .ok_or(PlanError::StateTransformFailed)?;
        result.push(PlannedBlock {
            source: block.position,
            destination,
            state_id,
        });
    }

    result.sort_by_key(|block| block.source);
    Ok(result)
}

fn rotate(mut p: Pos, axis: Axis, turns: i8) -> Option<Pos> {
    for _ in 0..turns {
        p = match axis {
            Axis::X => [p[0], p[2].checked_neg()?, p[1]],
            Axis::Y => [p[2], p[1], p[0].checked_neg()?],
            Axis::Z => [p[1].checked_neg()?, p[0], p[2]],
        };
    }
    Some(p)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn block(position: Pos, state_id: u32) -> BlockSnapshot {
        BlockSnapshot { position, state_id }
    }

    fn transform(axis: Axis, quarter_turns: i8) -> Transform {
        Transform {
            pivot: [0, 0, 0],
            translation: [0, 0, 0],
            axis,
            quarter_turns,
        }
    }

    #[test]
    fn host_state_transform_runs_before_a_plan_can_be_committed() {
        let blocks = [block([1, 0, 0], 17)];
        let result = plan_with_state_transform(
            &blocks,
            transform(Axis::Y, 1),
            &BTreeSet::new(),
            |state, axis, turns| {
                assert_eq!(axis, Axis::Y);
                assert_eq!(turns, 1);
                Some(state + 100)
            },
        ).unwrap();
        assert_eq!(result[0].state_id, 117);
    }

    #[test]
    fn unrepresentable_rotated_state_rejects_the_whole_plan() {
        let blocks = [block([1, 0, 0], 17)];
        let result = plan_with_state_transform(
            &blocks,
            transform(Axis::Y, 1),
            &BTreeSet::new(),
            |_, _, _| None,
        );
        assert_eq!(result, Err(PlanError::StateTransformFailed));
    }

    #[test]
    fn translation_preserves_state_and_source_mapping() {
        let blocks = [block([1, 2, 3], 17), block([2, 2, 3], 18)];
        let plan = plan(
            &blocks,
            Transform {
                translation: [5, -1, 4],
                ..transform(Axis::Y, 0)
            },
            &BTreeSet::new(),
        )
        .unwrap();
        assert_eq!(plan[0].destination, [6, 1, 7]);
        assert_eq!(plan[0].state_id, 17);
        assert_eq!(plan[1].destination, [7, 1, 7]);
        assert_eq!(plan[1].state_id, 18);
    }

    #[test]
    fn quarter_turns_rotate_around_each_axis() {
        let blocks = [block([1, 0, 0], 1)];
        assert_eq!(
            plan(&blocks, transform(Axis::Y, 1), &BTreeSet::new()).unwrap()[0].destination,
            [0, 0, -1]
        );
        assert_eq!(
            plan(&blocks, transform(Axis::Z, 1), &BTreeSet::new()).unwrap()[0].destination,
            [0, 1, 0]
        );
        assert_eq!(
            plan(&blocks, transform(Axis::X, 1), &BTreeSet::new()).unwrap()[0].destination,
            [1, 0, 0]
        );
    }

    #[test]
    fn four_turns_are_identity_and_negative_turns_are_normalized() {
        let blocks = [block([2, 3, 4], 1)];
        let identity = plan(&blocks, transform(Axis::Y, 4), &BTreeSet::new()).unwrap();
        let negative = plan(&blocks, transform(Axis::Y, -1), &BTreeSet::new()).unwrap();
        let positive = plan(&blocks, transform(Axis::Y, 3), &BTreeSet::new()).unwrap();
        assert_eq!(identity[0].destination, [2, 3, 4]);
        assert_eq!(negative, positive);
    }

    #[test]
    fn pivot_is_fixed_during_rotation() {
        let blocks = [block([4, 5, 6], 1), block([5, 5, 6], 2)];
        let result = plan(
            &blocks,
            Transform {
                pivot: [4, 5, 6],
                ..transform(Axis::Y, 1)
            },
            &BTreeSet::new(),
        )
        .unwrap();
        assert_eq!(result[0].destination, [4, 5, 6]);
        assert_eq!(result[1].destination, [4, 5, 5]);
    }

    #[test]
    fn occupied_destination_rejects_the_entire_plan() {
        let blocks = [block([0, 0, 0], 1), block([1, 0, 0], 2)];
        let occupied = BTreeSet::from([[5, 0, 0]]);
        let result = plan(
            &blocks,
            Transform {
                translation: [5, 0, 0],
                ..transform(Axis::Y, 0)
            },
            &occupied,
        );
        assert_eq!(result, Err(PlanError::Obstructed));
    }

    #[test]
    fn captured_source_positions_can_be_reused() {
        let blocks = [block([0, 0, 0], 1), block([1, 0, 0], 2)];
        let occupied = BTreeSet::from([[0, 0, 0], [1, 0, 0]]);
        assert!(plan(&blocks, transform(Axis::Y, 0), &occupied).is_ok());
    }

    #[test]
    fn duplicate_sources_are_rejected() {
        let blocks = [block([0, 0, 0], 1), block([0, 0, 0], 2)];
        assert_eq!(
            plan(&blocks, transform(Axis::Y, 0), &BTreeSet::new()),
            Err(PlanError::DuplicateSource)
        );
    }

    #[test]
    fn empty_and_oversized_structures_are_rejected() {
        assert_eq!(
            plan(&[], transform(Axis::Y, 0), &BTreeSet::new()),
            Err(PlanError::Empty)
        );
        let blocks = vec![block([0, 0, 0], 1); MAX_CONTRAPTION_BLOCKS + 1];
        assert_eq!(
            plan(&blocks, transform(Axis::Y, 0), &BTreeSet::new()),
            Err(PlanError::TooManyBlocks)
        );
    }

    #[test]
    fn coordinate_overflow_is_reported() {
        let blocks = [block([i32::MAX, 0, 0], 1)];
        let result = plan(
            &blocks,
            Transform {
                translation: [1, 0, 0],
                ..transform(Axis::Y, 0)
            },
            &BTreeSet::new(),
        );
        assert_eq!(result, Err(PlanError::CoordinateOverflow));
    }

    #[test]
    fn rotation_overflow_is_reported_instead_of_panicking() {
        let blocks = [block([i32::MIN, 0, 0], 1)];
        let result = plan(&blocks, transform(Axis::Y, 1), &BTreeSet::new());
        assert_eq!(result, Err(PlanError::CoordinateOverflow));
    }

    #[test]
    fn output_order_is_deterministic() {
        let blocks = [block([2, 0, 0], 2), block([0, 0, 0], 1)];
        let result = plan(&blocks, transform(Axis::Y, 0), &BTreeSet::new()).unwrap();
        assert_eq!(
            result.iter().map(|b| b.source).collect::<Vec<_>>(),
            vec![[0, 0, 0], [2, 0, 0]]
        );
    }
}
