# Roadmap

What may come next. It gives no dates and makes no promises. Each item with a number is an issue, where you can comment or help.

## Planned

| What | Why | Issue |
| --- | --- | --- |
| The K10+ seats itself on its station and charges | With its original programs it can catch in its turn at the station | [#11](https://github.com/IoT-Liberator/SweeperSim/issues/11) |
| A dust bin that fills, and a K10+ station that empties it | A long cleaning of a real robot goes through this. Comes after #11 | [#3](https://github.com/IoT-Liberator/SweeperSim/issues/3) |
| Rugs that slide, fold and are pulled into the roller | So that firmware can be tested against getting caught | [#7](https://github.com/IoT-Liberator/SweeperSim/issues/7) |
| Phone cables and hair clips that jam the main brush | So that firmware can be tested against a jam | [#8](https://github.com/IoT-Liberator/SweeperSim/issues/8) |

## Open questions being studied

Nothing is decided here; each needs figures first.

| Question | Issue |
| --- | --- |
| Would an ARM Cortex-A engine based on Dynarmic emulate the S50's Linux processor faster than Unicorn does? | [#10](https://github.com/IoT-Liberator/SweeperSim/issues/10) |
| Can one 3D renderer based on wgpu draw for all three apps? | [#12](https://github.com/IoT-Liberator/SweeperSim/issues/12) |

## For later

- Each chip keeps its own time in the engine's processor interface, in place of [one common tick](architecture.md#how-a-robot-is-put-together), for a more exact simulation.

## Other open work

Each entry of the [known limits](known-limits.md) is a place to start. [Contributing](../CONTRIBUTING.md) says how, and an idea of your own is welcome in [Discussions](https://github.com/IoT-Liberator/SweeperSim/discussions).
