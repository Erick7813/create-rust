# Moving contraptions: implementation foundation

This branch now includes a deliberately limited, server-side Mechanical Bearing implementation: a rising redstone edge captures a connected allowlisted structure, validates a 90-degree state/position plan, and commits the block-state move through Horizon's level API. It is not a full Create contraption implementation: pistons, continuous rotation, entity transport, arbitrary blocks and block-entity-bearing structures remain unsupported.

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

The broader Horizon integration still needs the following steps:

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


## Host block-state rotation

The geometry planner now exposes `plan_with_state_transform`. It calls a host
callback for every captured state with the original state ID, rotation axis and
normalized quarter-turn count. The callback must return the registry state ID
whose orientation properties match the new facing, or reject the entire plan.
The plain `plan` entry point remains an identity-state convenience for
translation and geometry-only tests.

This separation is intentional: a numeric state ID has no universal rotation
meaning. The Horizon adapter must resolve the ID through the pinned block
registry, rotate supported properties (at minimum `axis`, `facing`,
`rotation`, `hinge`, and directional connection properties where present),
and resolve the resulting property map back to a valid state. Unknown or
unsupported orientation combinations must fail preflight rather than silently
placing sideways blocks.

The pinned Horizon source exposes the server-side mutation path through the
game's level operations; its lower-level `horizon_world::level::Behaviours`
API documents that raw state writes also require the caller to maintain
heightmaps, lighting, block entities and render data. The existing native
runtime already uses `game.world.block`, `game.pack.assets.registry.state`,
`game.with_props`, and `game.level_set` for ordinary placement and wrench
rotation. A real contraption adapter should reuse those exact host-owned
facilities on the authoritative server tick, not invent a separate world
store or write chunk palettes directly.

The native runtime now performs discrete state-only bearing moves in the server tick for the explicit allowlist. The bearing remains stationary; one rising redstone edge rotates the captured structure by 90 degrees. Every source and destination is checked for block entities, build height and loaded chunks, and external destinations must be air. The commit uses Horizon's level mutation path. This is not continuous Create animation and does not move players, mobs or dropped items. Block-entity structures, pistons, scheduled-tick migration and full collision/neighbor parity remain outside this first safe implementation.


## Bounded structure capture

The transmission crate now provides `capture::capture_connected`. It performs a
six-neighbor flood fill from an explicit seed, asks the host to approve each
state through a conservative `can_move` predicate, and returns snapshots in
deterministic coordinate order. The capture is capped at 4096 blocks and
rejects coordinate overflow, read failures, and any frontier position outside
loaded world data.

The unloaded-frontier rule is deliberately conservative. It prevents a
bearing near a chunk boundary from silently assembling only the portion that
happens to be loaded. The host predicate must exclude the bearing itself,
block entities that are not yet serializable, protected/immovable blocks,
fluids and any state whose orientation or behavior cannot be preserved. The
native preview now uses an explicit allowlist (`is_supported_bearing_block`)
for a small set of Create shafts, cogwheels and casings. Vanilla terrain,
unknown Create blocks, inventories and processing machines are rejected.
This intentionally limits the first preview to avoid sweeping an entire
connected wall or terrain mass into a contraption.

The machine layer now provides `BearingMount`, `bearing_mount`, and
`capture_bearing`. The native runtime can resolve a
`create:mechanical_bearing` state and its six-way `facing` property into a
stationary pivot, a first candidate block position, and the corresponding
rotation axis. The assumption that the registry `facing` points toward
the structure is provisional and must be checked against the pinned Create
behavior in-game before activation. Capture starts one block in that facing
direction; the host predicate must reject the bearing itself and all unsupported
states. The machine layer also exposes `plan_bearing_rotation`, which combines the captured
snapshots with the bearing pivot and axis, then delegates all destination and
state validation to the transmission planner.

This is still a preparation layer, not an active bearing controller. It does
not check redstone/engagement, determine the complete Create assembly boundary
or anchor rules, preserve block entities, animate the structure, or schedule
disassembly. It deliberately does not call `commit` from the tick hook. Those
steps still require a verified assembly boundary, a conservative movable-state whitelist, a safe block-entity migration path, and server-tick integration. A read-only Horizon adapter now checks `game.world.chunks` before reading `game.world.block`; it reports absent chunks as unavailable rather than treating them as air. `capture_bearing_preview` wires this adapter to `capture_bearing` but deliberately performs no world writes. Its host predicate is now the explicit state-name allowlist, and it additionally rejects states that cannot be resolved after a test rotation around the vertical axis. This remains a deliberately small preview whitelist, not Create's complete movable-block rules. `plan_bearing_preview` now feeds the captured snapshots through the bearing-pivot planner and resolves every rotated state against the Horizon registry using the bearing's actual axis. The preview now checks every destination outside the captured source footprint: its chunk must be loaded and the destination must be air, otherwise the preview fails closed. No block writes occur.


## Generic orientation transform

The core crate now exposes `rotate_block_properties` for the property maps
resolved from a registry state. It rotates `axis`, six-way `facing`, the
16-step horizontal `rotation` value, preserves validated left/right `hinge`
handedness, and rotates cardinal connection keys using the same right-handed quarter-turn convention as the
geometry planner.

The helper returns `None` for malformed values and for the unsupported
multi-axis `orientation` property. It also rejects rotating the 16-step
horizontal rotation or hinge around X/Z, where this generic mapping is not
sufficient. The native runtime now has `rotate_state_id` in `runtime_body.rs`. It applies
this helper to a registry state descriptor and resolves the complete property
map through `BlockRegistry::resolve`; it never mutates the world. The bearing
adapter should pass it as the callback to `plan_with_state_transform` and
reject the whole operation if it returns `None`.

This is deliberately not a universal Minecraft state rotator. Block-specific
properties such as stair shape, rail shape, door halves, wall connections,
redstone shapes, and modded directional properties still need explicit
handlers before those blocks can be admitted by the movable-state predicate.
