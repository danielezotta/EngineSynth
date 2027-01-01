# Adding a car

Copy the preset closest to the car and change its name, `rsfCarIds`, firing angles, pipes, turbo and anti-lag settings and
gear teeth, then tune it in the [tester](tester.md). [Preset keys](preset-keys.md) lists the optional settings.
`src/core/Preset.h` has every key with its unit.

- **`[physical]`** takes real engine data: bore, stroke, conrod, compression ratio, spark advance, burn duration, valve
  diameters, lift and timing, and boost.
- **`[network.exhaust]` and `[network.intake]`** describe the pipes, one row each: `pipe = <from> <to> <length m> <bore mm>`.
  `port1`, `port2`... are the cylinders in the order of `firingAngles`. The other rows are explained at the top of
  `src/synth/Network.h`.
- **`burnEfficiency`** and `frictionMep`: adjust them until `--dyno` gives the real car's torque curve. They set how hard
  each cylinder fires, so the pulse strength follows the real engine. Check again after changing the pipes.
- **`[space]`** places the sources in metres from the driver's head (x forward, y left; a left-hand-drive driver sits at
  y = +0.38). A rear engine has a negative `engineX`. `bodyLength`, `bodyWidth` and
  `bodyHeight` give the car's body, which screens every source by direction; a car much shorter or longer than 4 m also
  needs its `wheelbase`. For a cab-over truck set `truckBody = 1`,
  `wheelbase`, `headHeight` and `engineZ`: its front is 1.10 m ahead of the driver's head and the front axle 1.41 m behind
  that, so the engine has a negative `engineX`.

## Matching the car in each sim
- Richard Burns Rally: `rsfCarIds` in the preset. The plugin reloads a preset about a second after you save it.
- Assetto Corsa: add the car's folder name to `CARS` in `src/sims/assetto-corsa/EngineSynthAC.py` and to `cars` in
  `src/sims/assetto-corsa/csp/EngineSynthBridge.lua`.

`SynthTest --only LoadEveryPreset` checks that every preset loads.
