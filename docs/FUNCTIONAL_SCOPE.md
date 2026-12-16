# Functional scope: native 0.12.0

These are implemented code paths, not claims of in-game validation or exact Java parity.

| Blocks/system | Implemented behavior | Remaining gaps |
| --- | --- | --- |
| Creative motor, hand crank | Configurable 0–256 RPM; reversal; timed crank | No original speed GUI; crank animation |
| Small/large water wheel | Flow-vector torque, 8/4 RPM, synchronized rotating meshes | Full structure/clearance checks and original water rules |
| Shaft, small/large cogs | Ports, ratios, speed inversion, animated meshes | Exact tooth geometry/phase and all original connection cases |
| Gearbox, encased chain drive | In-plane drive transmission | Original chain range rules and casing interactions |
| Clutch, gearshift | Manual and redstone disengage/reversal | Original GUIs/animated internals |
| All drive networks | Stress capacity/load, source conflicts, stalled RPM | Exact original stress configuration; unloaded network parity |
| Mechanical press | Bulk depot/belt pressing; compacting over basin; moving head/shaft | Moving collision, sounds/particles and exact original timing |
| Mechanical mixer | Mixing at supported RPM/heat in basin below; moving whisk/pole/gear | Exact whisk stroke/collision, original speed/timing rules |
| Millstone, crushing wheel | Container milling/crushing; inward horizontal wheel pairs crush loose stacks in bulk | Full original crushing-controller structure and collision |
| Mechanical crafter | Powered complete rectangle up to 9x9; Horizon crafting/remainders; reserved multi-inventory commits; 5x5 crushing-wheel recipe | Original arrow routing, input covers, lid/cog/transport animations, arbitrary nonrectangular networks and world-dependent special recipes |
| Precision assembly | Fifteen ordered deployer operations; per-item saved progress; weighted results; component-safe transfers and output reservations | Other sequences/step types, original metadata/animation and loop routing, arbitrary data-pack loading |
| Mechanical saw | Container/top-facing loose-stack cutting; output selector; bounded horizontal tree felling | Entity damage, moving contraptions and complete original tree detection |
| Mechanical drill | Breaks a breakable non-Create block ahead with ordinary drops | Original hardness timing, machine mining, moving contraption use |
| Encased fan | Inventory, depot and loose-stack processing; bounded item airflow through appropriate media | Parallel exposure tracking, players/mobs and original fan visuals |
| Deployer | Container and belt/depot applications; coupled input/output reservations; per-pass output guards; retained catalysts preserve damage/components; powered placement of plain supported building cubes, with redstone pause | Original tool wear, full player-like use/attack, directional/device placement, crops, contraptions and arm animation |
| Basin, depot | Persistent 27-slot storage; visible depot stack, dropped-item capture and direct depot interactions | Exact original depot capacity, basin geometry/fluid display |
| Blaze burner | Coal/charcoal/blaze-rod heat; blaze-cake superheat | Capturing blazes, original heat transitions and visuals |
| Fluid tank | Shared complete 1x1/2x2/3x3 square tanks up to 32 layers; 8,000 mB per block; any-member bucket/pump access; legacy contents retained | Original tank model states, fluid rendering, connectivity rules and remote bucket controls |
| Fluid pipe, mechanical pump | Signed RPM routes across loaded branches, 16 steps/256 nodes, one shared budget; renewable-water intakes | Original arm geometry, pressure, valves, finite-fluid extraction, pump-series propagation |
| Spout, item drain | Spout inventory/depot/belt filling, proper water bottles, five generic bucket types; inventory/top-surface draining | Arbitrary potion conversion and original fluid rendering |
| Flat belt | Real dropped-item movement; straight shaft coupling; reversal/stalls; connector placement | Slopes, junctions, covers, entity transport and belt-surface animation |
| Moving contraptions | Bounded connected-component capture, transform planner, registry-backed state rotation resolver, transactional block-state relocation API, mechanical-bearing facing resolver, bearing-directed capture seed, loaded-chunk adapter, conservative Create block allowlist, registry-backed rotation preview, server-tick rising-redstone controller and transactional state-only quarter-turn commits through Horizon level writes | Active bearing/redstone controller, active Horizon server-tick integration, verified Create boundary/anchor/glue rules, piston assembly, Create boundary/anchor rules, block entities/inventories, neighbor updates, entity movement, collision and client synchronization |
| Andesite/brass funnel | Import/export, redstone pause, amounts, brass item-ID filter, machine slot rules | Smart filter lists, NBT matching, full original model states and side rules |
| Chute | Vertical inventory transfers, falling-stack capture and one-item discharge into air/water/flat belts; component-safe snapshots | Original smart chutes, filters and entity rendering through chute |
| Hoppers | Machine top-row insertion/middle-row extraction | Original side-specific automation rules |
| Zinc/deepslate zinc ores | Fresh overworld generation, raw zinc drops, smelt/blast zinc | Exact distribution, fortune/silk rules; no retro-generation |
| Casings, alloy/brass/zinc blocks | Placeable material blocks and recipes | Interactive encasing of drives |
| Standalone materials/foods/wrench | Registered art, recipes, wrench rotation; explicit food values, tea Haste and XP-nugget use | Exact original effects/food balance; remote XP-nugget use |
| Creative inventory | 79 entries on page 2 with search | Running-game layout/input verification |
| Persistence/network | Chunk metadata for machines; ordinary block-entity item storage; server snapshots | Real save/rejoin/multiplayer verification |

Ordinary recipe simulation includes 415 active entries (338 imported recipes plus 11 generic container operations and 66 authored wood-cutting recipes). The adapter only considers recipes whose item outputs exist in the host registry, so uninstalled decorative outputs cannot consume inputs or block supported recipes. The tag matcher, work durations, chances and machine inventories are prototype rules rather than exact Create behavior. Content crafting/smelting uses the engine data pack path.

Sloped/branched belts, tunnels, other sequenced assembly recipes/step types, schematics, in-world moving contraptions, bearings, pistons, elevators, trains and most of Create's decorative/content catalogue are not implemented. The contraption code is currently a tested-by-design foundation, not a working in-game feature. They require substantial further work.

Precision assembly is a separate ordered recipe path, outside the 415 ordinary entries. See SEQUENCED_ASSEMBLY.md.
