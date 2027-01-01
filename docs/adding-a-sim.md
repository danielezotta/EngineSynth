# Adding a sim

The synth knows nothing about the game it plays in. A sim is an adapter that reads the game's telemetry and feeds it in,
plus a file that installs it. `src/sims/assetto-corsa/` (a separate process) and `src/sims/rbr/` (a plugin DLL) are the
two examples; the first is the shorter one to start from.

## The adapter: `src/sims/<sim>/`
1. Load a preset with `es::LoadPreset` and give it to a `syn::Engine` (`src/synth/Engine.h`).
2. Start `es::AudioOut` with a callback that calls `synth.render(out, frames)`.
3. On every telemetry update, fill an `es::EngineInput` (`src/core/EngineTypes.h`) and call `synth.setInput`:
   - required: `rpm`, `throttle` (0..1), `gear` (0 reverse, 1 neutral, 2 = 1st), `speedKph`, and `active`, false when
     paused, in menus or when telemetry stops;
   - `clutch`, `handbrake`, `brake`, `coolantC`, `discC`, `surface` if the game gives them. Set `clutchConf`,
     `handbrakeConf` or `brakeConf` to 0 for those it doesn't, so nothing is triggered by a guess;
   - `captureTime`, when the reading was taken on a monotonic clock: rpm then glides between readings.
4. Camera: either `synth.setInteriorMix` (1 cabin, 0 outside), or an `es::CameraFrame` with the car's and the
   microphone's pose (`src/core/Camera.h`, Z up, right-handed, metres), which brings distance, Doppler and direction.
   `ReplayEstimator` there fills in pedals a replay doesn't record.
5. Mute the game's own engine sound, and give it back on exit.

## The rest
- `build.ps1`: a `Build-<Sim>` function that writes `dist\<Sim>\`, laid out as in the game folder, and its id in `-Sim`.
- `installer/sims/<sim>.ps1`: how to find the game, install and uninstall. Use `Install-Presets` so that presets the user
  has tuned survive an update, and `Backup` before changing a game file.
- `install.ps1`: the folder parameter and the id. `installer/EngineSynth.iss`: a line in `ListSims`. `release.ps1`: the
  files of the package.
- `src/test/InstallTest.ps1`: install and uninstall in a throwaway folder.
- `docs/sims/<sim>.md`, and a row in the README.

Matching presets to cars is up to the adapter: RBR uses `rsfCarIds` in the preset, the Assetto Corsa app has a list of car folders.
