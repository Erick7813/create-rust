# Advanced contraption primitives

This module adds host-independent building blocks for the next contraption layer. It is not a claim of complete in-game Create parity: the Horizon adapter must still supply live block/entity serialization, collision checks, movement callbacks, chunk locking, and client synchronization.

## Transfer data

- `BlockEntitySnapshot` carries the host's opaque canonical payload. The payload must preserve inventories, item components, fluids, and machine-specific fields without interpreting or rebuilding them.
- `FullContraptionWorld` defines the host operations required to read/write block entities and entities.
- `commit_full` snapshots block states, block entities, and entities before mutation; checks that captured data has not changed; applies block relocation; clears all block-entity sources before writing destinations (so overlapping moves are safe); then applies entity snapshots.
- If a later phase fails, it restores the captured block states, block entities, and entity snapshots. A rollback failure is reported separately.

The payload is bounded to 1 MiB per block entity/entity in this first implementation. The host must serialize the entire block entity, not just visible inventory slots. It must also hold the authoritative world mutation lock while calling the transaction. The current Horizon bearing adapter does not implement this trait yet and continues to reject block entities.

## Horizon block-entity integration path

Horizon already has a piston-oriented ownership transfer API: `BlockEntities::carry`
and `BlockEntities::land` move a live payload without cloning it or triggering
normal removal drops, and preserve its attachment map. Its game adapter also carries
position-owned metadata such as custom names, saved source data, pending loot and
hopper cooldowns (`crates/horizon-client/src/game/blocks/piston_carry.rs` and
`piston_carry_state.rs`). The native contraption adapter should reuse that ownership
path rather than serialize inventories into a second live copy. It still needs to
coordinate all sources/destinations in one contraption transaction and integrate
the engine's position-change cleanup. The current HNMod bearing controller has not
been connected to these APIs.

## Entity motion

`transform_entity` rotates entity position and velocity around the contraption pivot and applies translation. `ContinuousMotion` provides an interpolated angular pose from elapsed server time. These are deterministic math primitives; the native runtime still needs to discover entities intersecting the contraption bounds, preserve passengers/vehicle relationships, apply collision handling, and synchronize movement to clients.

## Assembly and attachment rules

`GlueVolume` models a Super Glue cuboid and produces edges only between adjacent blocks whose centers lie inside that cuboid. `create_attachment_edges` combines those edges with host-reported directional attachment faces and mutual stickiness checks. The host callbacks must use the pinned Create movement APIs for brittleness, piston push reaction, block stickiness, and supportive faces.

`assemble_connected` traverses this graph with a hard size bound. Movement-anchor positions terminate traversal and remain stationary rather than causing the whole assembly to fail. Chassis ranges, chassis-to-chassis grouping, stickers, bearings, seats, belts, pulley ropes, bogeys, and modded attachment hooks still need to be translated by the native adapter into attachment edges and special traversal actions. Therefore this is a framework for the rules, not yet a complete adapter for every Create block.

## Pistons

`plan_piston` builds a bounded push/pull plan for an ordered line, rejects invalid directions, duplicate positions, immovable blocks, and excessive push length, and orders extension writes from farthest to nearest; sticky retraction is limited to the nearest block. The Create Mechanical Piston additionally has extension poles, head/pole capture, sticky retraction, chassis-range traversal, collision checks, movement limits, and moving/disassembly state. Those controller and animation rules remain to be connected to Horizon.

## Validation status

Unit tests cover entity transforms, continuous interpolation, glue-volume adjacency, explicit attachment/stickiness rules, movement-anchor boundaries, piston ordering, complete payload transfer, and rollback after a block-entity write failure. These tests exercise the host-independent module only. They do not establish that Horizon exposes the required block-entity/entity APIs or that the implementation runs in a game world.
