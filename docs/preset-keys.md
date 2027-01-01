# Preset keys: cameras, turbo, throttle and brakes

The optional keys of the synth in `src/synth/`. Every key has a default, so a preset only sets what its car needs. `src/core/Preset.h` has all keys with their comments; the pipe network's rows (`plate`, `absorb`,
`steepen`, `axis`, `loss` and the rest) are described at the top of `src/synth/Network.h`.

Positions are `x y z` in metres: x forward of the driver's head, y left of the car's centre line, z up from the road.
Levels in dB change what the car has as built, so 0 leaves it alone unless the table says otherwise.

## In the car

| Key | Default | What it does |
|---|---|---|
| `firewallEntry`, `floorEntry`, `tunnelEntry` | from the cabin's size | where outside sound comes in: engine and intake, exhaust and road, gearbox |
| `cabinEarlyShare` | 0.3 | share of the cabin's reverberation carried by the six first reflections |
| `cabinExhaustDb` | 0 | exhaust level in the cabin |
| `cabinEq` | empty | `Hz:dB` pairs on the whole cabin sound; the highest band is a high shelf |
| `cabinFullScaleDb` | 130 | sound pressure at the driver's head that maps to 0 dBFS: lower is louder |
| `backseatMic` | -0.9 0 1.1 | the back seat camera |

## On the bodywork

| Key | Default | What it does |
|---|---|---|
| `bonnetMic`, `bumperMic` | 1.6 0 1.15, 2.4 0 0.45 | the bonnet and bumper cameras |
| `mountWindDb` | -12 | wind on the camera's microphone |
| `bonnetVibration`, `bumperVibration` | 0 | body vibration picked up through the mount |

## Outside

| Key | Default | What it does |
|---|---|---|
| `fullScaleDb` | 120 | sound pressure at the outside listener that maps to 0 dBFS: lower is louder |
| `intakeRadiationDb`, `turboRadiationDb`, `blockRadiationDb` | 0 | level of the intake mouth, turbo housing and block (its valve and idle knocks) outside only; the cabin keeps them as built |
| `outsideRoadDb` | 0 | road noise outside only |
| `bodyLength`, `bodyWidth`, `bodyHeight` | 4.1, 1.8, 1.4 | the car's body in metres. A wave simulation round it works out how each source is heard from every side, and at the bonnet and bumper cameras |
| `truckBody` | 0 | 1 = a cab-over truck instead of a car: a tall cab over the engine, open chassis rails, a fuel tank, twin rear tyres. The sound simulation and the app's picture use the same blocks |
| `wheelbase` | 0 | distance between the axles in metres; 0 = 3.75 for a truck, 2.55 for a car |
| `tankSide` | 1 | a truck's fuel tank: 1 on the left, -1 on the right |
| `engineZ`, `headHeight` | 0.5, 1.0 | height of the engine block's middle and of the driver's head above the road, in metres |

If a camera is too quiet, raise its own key before the master level.

## Engine and throttle

| Key | Default | What it does |
|---|---|---|
| `throttleAcoustic` | 1 | how much the throttle plates resist sound; 0 makes them transparent |
| `dieselIdleFuel` | 0 | above 0 the engine is a diesel: no throttle plate, the pedal meters the fuel. The value is the idle fuel as a share of full load |
| `physicalVariation` | 0 | cycle-to-cycle scatter that follows residual gas, load and rpm |
| `crankInertia` | 0 | kg m²; above 0 the crank's speed ripple comes from the torque, not from `crankRipple` |
| `gearTorque` | 1 | gear whine follows the transmitted torque; 0 follows the pedal |
| `ancillaryPa` | 0.5 | level of fans and pumps |

## Vibrating masses

The gas pressure rings the engine's castings, and the pistons shake the whole engine. Both are heard outside, mostly from the
front, and follow from masses: set them from the real engine's data.

| Key | Default | What it does |
|---|---|---|
| `engineMass` | 0 | kg without the gearbox: a lighter engine rings louder; 0 is 50 kg plus 45 per litre |
| `pistonMass` | 0 | kg of one piston with pin, rings and the rod's small end; 0 works it out from the bore |
| `bankAngle` | 0 | degrees between the banks of a V; the first half of `firingAngles` is one bank |
| `blockAttenuationDb` | 95 | what the castings keep in around 2 kHz, between the cylinders' pressure and 1 m away: higher is quieter |

## Idle

Heard with the foot off the throttle near `idleRpm`, gone some 700 rpm above it.

| Key | Default | What it does |
|---|---|---|
| `idleWander` | 0.022 | how much the crank speed wanders, as a share of the revs |
| `idleUneven` | 0.35 | how different the cylinders are from one another |
| `idlePartialBurn` | 0.15 | share of the cycles that burn late and weakly |
| `idleBlockPa` | 0.35 | the block's chatter: valves, injectors and piston slap |
| `idleValveNoise` | 0.1 | roughness of the gas at each exhaust valve as it opens: the burble. A silencer takes most of it |
| `rattleGain` | 0.03 | gear rattle in neutral |

## Turbo

| Key | Default | What it does |
|---|---|---|
| `turboModel` | `auto` | `map` follows the spool settings; `shaft` needs `[turbo.compressorMap]` and `[turbo.turbineMap]`; `auto` picks by what the preset has |
| `turboX`, `turboY`, `turboZ` | 1.1, -0.3, 0.5 | the housing's position |
| `turboHousingPa` | 0 | spool whine |
| `wastegatePa` | 0 | the open wastegate's jet, flat out at high rpm |
| `bypassPa` | 0 | blow-off valve on a lift |
| `surgePa` | 0 | compressor flutter on a sharp lift from boost |
| `surgeHz` | 0 | the flutter as short chirps at this pitch from the intake mouth, outside only; 0 keeps chuffs of noise |
| `alsSurge` | 0 | the flutter's level with anti-lag armed, as a share of `surgePa` |
| `turboInertia`, `turboBlades`, `turboMechEff`, `turboMaxRpm` | 0, 0, 0.95, 250000 | shaft model only: inertia (required), blade count, bearing efficiency, overspeed limit |

## Bangs

| Key | Default | What it does |
|---|---|---|
| `afterfire` | `legacy` | `inventory` limits each bang to the fuel and air that reached it |
| `afterfireOutletShare` | 0 | share of each bang let go at the tailpipe instead of ringing the whole pipe |
| `afterfireOutletDb` | 0 | level of that share |
| `afterfireDurationScale` | 1 | stretches the bang |
| `afterfireCrack` | 0 | noise on the bang, so it is rough and not one clean tick |
| `afterfireCrackHz`, `afterfireCrackMs` | 500, 15 | the noise's pitch and how fast it fades |

Real bangs on turbo rally cars are strongest between 125 and 1000 Hz and stand 4-12 dB over the engine. Tune a new car against that.

## Brakes

| Key | Default | What it does |
|---|---|---|
| `brakePa`, `brakeCabinPa` | 1, 0.3 | pad grind outside and in the cabin |
| `brakeBias` | 0.65 | the front axle's share of the braking |
| `brakeGrooves`, `brakeWhirr` | 12, 1 | slots per disc face and the level of their whirr; 0 slots is a plain disc |
| `brakeSquealPa`, `brakeSquealHz`, `brakeSquealProb` | 2.5, 3700, 0.3 | a squeal's level and pitch, and the share of applications that squeal on fresh brakes |
| `brakeWearKm`, `brakeWear` | 20, 0 | stage kilometres until the brakes are worn in, and where they start (0 fresh, 1 worn) |

## Drawn pipes

`[geometry.exhaust]` and `[geometry.intake]` hold the shape of the pipes, for the tester's 3D view and, with `shape = 1`, for the sound:

- `node = <name> x y z`: where a node of the network sits.
- `path = <from> <to> | x y z d r | ...`: the points a pipe runs through, with its inner diameter `d` in mm and the bend radius `r` in m.
- `body = <from> <to> | <kind> <at> <length> <width> <height> [roll]`: a `silencer`, `resonator`, `catalyst`, `intercooler` or
  `filter` around the pipe, centred at the fraction `at` of its length. Drawing only.

| Key | Default | What it does |
|---|---|---|
| `shape` | 0 | 1 uses the drawn bends, changing bores, junction angles and outlet directions in the sound |
| `bendLoss` | 0 | 1 adds the flow loss of the `bend` rows in the network |
| `exhaustMaterial` | none | the pipes' metal: `steel`, `stainless`, `titanium`, `inconel` or `castiron`; without one the walls are silent |
| `exhaustWallMm` | 1.5 | the wall's thickness, mm |
| `manifoldMaterial`, `manifoldWallMm` | as the exhaust | the same for the part ahead of the turbine, or of the first junction without a turbo |
| `exhaustWallDb` | 0 | trim on the walls' sound, dB; 0 is what the tube's physics gives |

The walls need a drawn exhaust, with `shape` on or off. The waves inside shake every bend and press every section that is not
quite round. The tube answers at its own frequencies, set by its metal, bore, thickness and temperature, and radiates
from where it is on the car. A thin or light wall is louder than a thick or heavy one. On an open race exhaust the
walls stay well under the outlet, so the metal is a detail there and not a change of voice.

Pipes without a drawing use their `[network.*]` settings.
