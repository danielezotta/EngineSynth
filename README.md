# Engine Synth

Rally engine sound for Richard Burns Rally and Assetto Corsa, generated live. No recordings are played back: the cylinders,
intake and exhaust pipes, turbo and gearbox are simulated, so the sound follows the throttle, the load and the camera.

## Cars

| Vehicle | Engine | Richard Burns Rally | Assetto Corsa | [Standalone app](docs/tester.md) |
|---|---|:---:|:---:|:---:|
| Skoda Fabia RS Rally2 | 1.6 turbo inline-4 | ✓ | ✓ | ✓ |
| Toyota GR Yaris Rally2 | 1.6 turbo inline-3 | ✓ | ✓ | ✓ |
| Ford Escort RS Cosworth Group A | 2.0 turbo inline-4 | ✓ | ✓ | ✓ |
| Lancia Stratos HF Group 4 | 2.4 V6 | ✓ | ✓ | ✓ |
| Lancia Rally 037 | 2.1 supercharged inline-4 | — | ✓ | ✓ |
| Audi R8 V10 plus | 5.2 V10, mid-engine | — | ✓ | ✓ |
| Fiat Abarth 595 SS | 0.6 parallel twin, rear engine | — | ✓ | ✓ |
| Scania 770 S truck | 16.4 turbo-diesel V8 | — | — | ✓ |
| Iveco TurboStar 190.48 truck | 17.2 twin-turbo diesel V8 | — | — | ✓ |

Every other car keeps the game's own sound. You can [add one](docs/adding-a-car.md).

## Simulators

| | Needs | How it runs |
|---|---|---|
| [Richard Burns Rally](docs/sims/rbr.md) | the RallySimFans version | a plugin, live and in replays |
| [Assetto Corsa](docs/sims/assetto-corsa.md) | a supported car, listed in the guide | an in-game app (experimental); replays and moving cameras need CSP |

The [app](docs/tester.md) plays every car without a simulator, with sliders, the keyboard or a controller, and shows the
sound as it travels: through the pipes, out of the tailpipe and round the car, in real time or with sound and picture
slowed down together.

## Install
Windows only. There is no release to download yet: [build it](docs/building.md), close the game, then run this in PowerShell
from the project folder:

```powershell
.\install.ps1
```

It installs into every supported game it finds. If it misses yours, add `-RbrDir "C:\Richard Burns Rally"` or
`-AcDir "C:\Program Files (x86)\Steam\steamapps\common\assettocorsa"`.

- **Update**: run it again. Your settings and the presets you have tuned are kept.
- **Uninstall**: add `-Uninstall`. The cars get their own sound back.

## Use
- **Richard Burns Rally**: **Options → Plugins → Engine Synth**, or **Ctrl+F10** for the control window.
- **Assetto Corsa**: enable **EngineSynthAC** in the Python app settings. It starts by itself with a supported car, and
  **Engine Synth** in the app sidebar stops it.

## Development

| Folder | Contents | Guide |
|---|---|---|
| `src/synth/` | the engine model | |
| `src/core/` | presets, audio output, cameras and replays | |
| `src/sims/` | one folder per simulator | [Adding a simulator](docs/adding-a-sim.md) |
| `src/tester/`, `src/test/` | the app and the tests | [App](docs/tester.md), [Building](docs/building.md) |
| `presets/` | one `.ini` per car | [Adding a car](docs/adding-a-car.md), [Preset keys](docs/preset-keys.md) |
| `installer/` | the Setup program and the install steps for each simulator | [Building](docs/building.md) |

## Support Engine Synth

[![Sponsor Daniele on GitHub](https://img.shields.io/badge/GitHub_Sponsors-24292f?style=for-the-badge&logo=githubsponsors&logoColor=ea4aaa)](https://github.com/sponsors/danielezotta)
[![Support Engine Synth on Ko-fi](https://img.shields.io/badge/Ko--fi-ff5e5b?style=for-the-badge&logo=kofi&logoColor=white)](https://ko-fi.com/danielezotta)

## Licence and credits
Copyright © 2026 Daniele Zotta.

Engine Synth, including its simulator integrations, standalone app, presets, documentation and build tools,
is licensed under the [GNU General Public License, version 3 only](LICENSE) (`GPL-3.0-only`). It comes without warranty.
The simulators and separately supplied third-party SDKs retain their own licences.

The telemetry layout for Richard Burns Rally follows Guenter Schlupf's NGP SDK (RallySimFans), and the
replay memory offsets come from [NGPCarMenu](https://github.com/mika-n/NGPCarMenu).

This project is not affiliated with the makers of the simulators or the cars.
