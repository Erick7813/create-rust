# Moving contraptions: implementation foundation

This branch adds the first two engine-independent layers needed for Create-style
moving structures. It does **not** yet make a bearing, piston, or elevator move
blocks in a running Horizon world.

## Current code

- `create_kinetics::contraption` describes a captured set of block-state IDs
  and computes deterministic integer translations and quarter-turn rotations.
- The planner rejects empty or oversized structures, duplicate source cells,
  duplicate destinations, coordinate overflow, and destinations occupied by
  blocks outside the captured structure.
- `create_runtime::contraptions` exposes a `BlockWorld` adapter contract and
  applies a plan in two phases: snapshot/preflight, then clear sources and write
  destinations. It attempts to restore the complete pre-operation snapshot if
  a write fails.
- The default structure bound is 4,096 blocks. This is intentionally modest for
  a mobile target and prevents an unbounded world scan.

## Required native adapter

The Horizon integration must still implement the following steps:

1. Find a bearing/piston assembly using a bounded scan over loaded chunks only.
   Reject unloaded chunk boundaries rather than loading chunks as a side effect.
2. Capture each block's registry state and all relevant block-entity data.
   Reject unsupported block entities instead of silently deleting inventories.
3. Compute the complete destination plan and validate world border/build height,
   collision shapes, fluids, replaceability, and external obstructions.
4. Reserve entity and block-entity updates, then apply the block plan on the
   authoritative server tick while preventing concurrent world edits.
5. Restore block entities at transformed positions, update neighbor shapes and
   scheduled ticks, and synchronize the resulting structure to clients.
6. Move supported item entities and eventually players/entities according to
   explicit collision and transport rules.

The current `BlockWorld` interface only relocates numeric block states. It does
not move inventories, block entities, scheduled ticks, entities, sounds, or
particles. The rollback path is best-effort: if the host refuses a restoration
write, the returned error includes every rollback failure for the adapter to
handle. A native adapter must not report success when rollback is incomplete.

## Validation

Unit tests cover translation, rotation around all three axes, pivot handling,
source-footprint reuse, stale source detection, destination obstruction,
duplicate positions, coordinate overflow, and rollback after a simulated write
failure. These tests validate the engine-independent layer only; they are not a
substitute for compiling the Horizon native module or testing a world save.
