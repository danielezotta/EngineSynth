# The app

`dist\Tester\EngineSoundTester.exe`

One window with the running engine, heard and seen at once.

## What you see

The car stands in the middle with its engine, its real pipe routes and every part that makes a sound. All of it is the
engine you hear, at the moment you hear it.

- **In the pipes** the light is the pressure of the gas: orange above the mean, blue below, and the gas swells with it.
  Pulses leave the valves, bounce at junctions and ends, and run out of the tailpipe. The metal round the gas is lit by its
  own ringing. Each pipe has its own colour scale, so the weak wave after the silencer shows as well as the strong one at
  the valves.
- **In the air** a wave simulation carries what every part sends out across the road and round the car's body. It is the
  same simulation, with the same body, that the engine uses to work out how the exhaust, intake, walls and engine are
  heard from every side, so a quiet spot in the picture is a quiet spot in the sound.
- **On the body** the colour is the pressure on its surface.
- **The parts** move as the engine does and take the colour of the sound they make: pistons, rods, valves and the gas in
  the cylinders, the block, turbo or supercharger, gearbox, fans, fuel pumps, brakes, wheels and tyres, with the silencers,
  coolers, filters and chambers on the pipes.

## Real time and slow motion

The speeds under the scene slow down the engine, its sound and the picture together, from real time to 1/1000. Half the
speed is an octave lower, like a tape played slower. Below 28 Hz nothing is left to hear, so what sinks under it is taken
out and the rest is raised: from about 1/50 on, the picture tells more than the sound.

- **Down to 1/20 and slower** you see the single waves run.
- **Faster than that**, up to real time, waves pass too quickly for the eye, and the colours show how loud each place is,
  from quiet to loud. **Strobe** shows the waves there too: each picture catches the engine a little later in its cycle, so
  they seem to crawl while the sound stays as it is.
- **Pause** stops the engine, and **Step** moves it on by a tenth of a millisecond.

The row below picks which part sends waves into the air. The graph under it has two forms:

- **By source**: the pressure each part sends out, and what the microphone gets. In slow motion it scrolls; faster, it shows
  one engine cycle by crank angle.
- **Along the pipes**: the pressure from the intake's mouth, through the valves, to the tailpipe. The bright line is the
  cylinder whose exhaust valve is open.

Drag to turn, right-drag to move, wheel to zoom, double-click to reset. The buttons at the top pick a view (**Engine** goes
close) and switch the body, the waves on the road, an upright slice through the middle of the car, the parts and the names.

The simulated air reaches about 4 m to each side and is accurate to about 700 Hz in slow motion, 350 Hz in real time. Above
that the engine deepens the shadow by rule. This limits the picture, not the sound. A car needs drawn pipes to be shown.

## What you drive

- **Sliders**: engine speed, throttle, gear, road speed and coolant.
- **Keys or pad**: W throttle, S brake, E / Q gear up / down, Space clutch. An Xbox-compatible controller: triggers, Y / B
  gears, A clutch, X next camera.
- **Engine load**, in all three: how hard the engine pulls for the same revs and the same foot. 100 % is a heavy car or a
  climb, 0 % an engine that only turns itself over. It changes the sound, not how fast the car of **Keys or pad** gains
  speed. With the foot off there is no load to change. The line under **Anti-lag** shows how full the cylinders are (a
  diesel: of fuel), against full throttle at the same revs.
- **Game**: plays from the game's UDP telemetry (port 6777, `--port` for another). This is an alternative to the plugin;
  don't run both on the same port.

## What you hear

- **Listen from** any game camera, a **microphone**, or **this view**: your ears are where the scene's camera is. Drag the
  microphone in the scene; hold Shift to lift it. **C** steps through the cameras.
- **Roadside** lets the car drive past you again and again: the pitch is higher as it comes and lower as it goes, by its
  real speed against the speed of sound.
- **Outside to in-car** blends the two listeners by hand.
- **Sources** shows how loud each part of the engine is before it travels. Click one to mute it.
- **Exhaust metal** and **Wall thickness** try another material on the pipe walls. **Own** is the preset's.
- **Pipe shape drives the sound** compares the drawn pipes with plain ones of the same length.
- **Exhaust rasp**, **Junction noise** and the harmonic trims change the preset for this session only. A harmonic trim
  shows when the preset has that order between 6000 and 8000 rpm.

Save the preset's `.ini` in an editor and it reloads at once; the trims go back to the file's values.

**Record** saves a WAV and **F12** a picture, both in `recordings` beside the program.

Press **P** to pause or resume in any mode. In **Keys or pad** mode, hold **Space** to disengage the clutch.
In other modes, **Space** also pauses or resumes playback. Press `.` to step, `,` to switch graphs and **F5** to reload
the presets. Tab and the arrow keys work every control.

The window takes `--presets <folder>`, `--follow` (switch to any preset that is saved), `--volume` and `--loudness`.

## Without the window

- Offline render of a scripted drive (idle, blips, launch, pull through the gears, ALS braking,
  limiter, coast):
  `EngineSoundTester.exe --render presets\skoda_fabia_rs_rally2.ini out.wav`
- Full-throttle rpm sweep, 2000 rpm (a slow engine: 0.4 of its limiter) to the limiter in 4th. Use it to hear or measure exhaust
  resonances:
  `EngineSoundTester.exe --sweep presets\skoda_fabia_rs_rally2.ini sweep.wav`
- Replay a drive trace (CSV `t,rpm,throttle,gear,speedKph,clutch[,interior[,handbrake,coolantC]]`), e.g. one estimated from
  a real recording:
  `EngineSoundTester.exe --trace presets\lancia_stratos_hf.ini drive.csv out.wav`
- Add `--in` or `--out` to `--render`, `--sweep`, `--hold` or `--trace` to render only the in-car or
  the outside listener (instead of the preset's `interiorMix`, or the trace's `interior` column):
  `EngineSoundTester.exe --render presets\skoda_fabia_rs_rally2.ini out_inside.wav --in`
- Fixed rpm and throttle for 4 s, for spectra without sweep smearing. It also prints the mean exhaust flow
  Mach number (fastest runner, collector outlet, tailpipe):
  `EngineSoundTester.exe --hold presets\skoda_fabia_rs_rally2.ini hold.wav 6000 1`
- The scene as numbered `.bmp` pictures, 30 a second, with its sound beside them as a WAV: a fixed rpm and throttle, the
  seconds, then the speeds of time that follow one another. Optionally one source (`all`, `exhaust`, `intake`, `walls`,
  `block`, `turbo`, `gearbox`, `fans`, `brakes`, `tyres`) and `strobe`; `engine` as the last word looks at the engine close up. With 0 seconds it writes one picture:
  `EngineSoundTester.exe --sound-view presets\skoda_fabia_rs_rally2.ini wave.bmp 5500 1 12 1,0.2,0.05,0.005 all`
- Pass-by from the roadside: flat out at a constant speed (default 120 km/h), from 150 m before to 150 m after
  a listener standing a given distance from the car's line (default 8 m), facing the road:
  `EngineSoundTester.exe --flyby presets\skoda_fabia_rs_rally2.ini flyby.wav 140 6`
- `--trace` with a camera: `--camera-track <track.csv>` (header `audio_s,sim_s,role,car_x,car_y,car_z,car_qx,car_qy,car_qz,car_qw,mic_x,mic_y,mic_z,mic_qx,mic_qy,mic_qz,mic_qw,cut_id,seek_id`,
  metres, quaternions x y z w into a Z-up world; roles `driver`, `backseat`, `bonnet`, `bumper`, `exterior`, `unknown`;
  optional `ground_z` for a road plane). Poses interpolate between rows, never across a cut (`cut_id`) or a seek
  (`seek_id`). A recorded `paused` flag controls pause and resume. Older tracks infer a pause after 0.25 s
  of stationary `sim_s`.
  `EngineSoundTester.exe --trace presets\skoda_fabia_rs_rally2.ini drive.csv out.wav --camera-track camera.csv`
- Render a replay again without the game: with `RecordReplays=1` in `EngineSynth.ini` the plugin saves each replay to
  `Plugins\EngineSynth\replays\replay_<date>_<time>_trace.csv` and `_camera.csv`. The third comment line of either file
  holds the arguments that reproduce the plugin's settings at the start of the replay (`--volume`, `--loudness`, `--set`
  and `--mix`, the level sliders as fractions: `--mix exhaust=1.5,highcut=0.75`):
  `EngineSoundTester.exe --trace presets\skoda_fabia_rs_rally2.ini replay_trace.csv out.wav --camera-track replay_camera.csv --volume 1 --loudness 95 --mix exhaust=1.5,highcut=0.75`.
  The camera file also has the camera id and the raw replay values beside the estimator's (the tester ignores those columns).
  Sliders moved during a replay are not recorded. `--nearer` is the share of a path past 5 m that the outside mics hear:
  the control window's **Replay distance** slider (`ReplayDistance` in `EngineSynth.ini`, 25-100%, replays only).
  A car preset can multiply the plugin's replay distance setting with `replayDistanceScale` (default 1).
  The recorded `--nearer` value includes that multiplier.
- Control timing (`ControlGlide` in `EngineSynth.ini`, default 1): the plugin reads rpm and throttle ~174 times a
  second and the audio renders 5 ms blocks. Taken at each block, the rpm stepped by 0, 1 or 2 readings per block in a
  ~26 Hz pattern. Now each reading carries its read time (`EngineInput::captureTime`). The engine places it on the
  audio clock a fixed lead behind: 12 ms live, and in replays the camera poses' 40 ms, so sound and picture agree. It
  interpolates between readings at every sample. A replay's recorded pedal moves only every ~17 ms in RSF and is
  interpolated between its moves. `ControlGlide=0` restores the old stepping. `SynthTest --only ControlGlide` measures
  both. The tester's `--poll 174` feeds a trace as the plugin does (timestamped readings); `--poll-step 174` feeds it
  the old way. Without either, the tester interpolates the trace per block as before.
  In a replay the readings and the car and camera poses are stamped by the replay clock (`es::ReplayFrameClock`): with VSync the game gives 60 frames a second, read ~180 times, and stamping by the read made each frame
  a hold and a ramp, heard as uneven high revs. `CameraTest` checks it ("replay frames").
- `--rate <hz>` (offline commands): renders and writes the wav at that rate instead of 48000 (what the game plays).
  For checking what depends on the sample rate: at 96000 the Fabia's exhaust source is within 0.6 dB of the 48000
  one in every third octave to 16 kHz, so its highs are not aliasing.
- `--trace` prints the output limiter's work: the share of the time it holds the level more than 0.5 dB
  down, its mean reduction while it does, and its deepest (`EngineStatus::limiterMinGain` / `limiterShare`).
- `--stems <dir>` (with `--trace`): the diagnostic stems as 32-bit float WAVs with `stems.json` (units and
  scaling): exhaust, intake (with the turbo whistle), block, turbo housing, gearbox, ancillaries at their source; the
  exterior receiver's direct, ground and late returns; the cabin's airborne, structure-borne and late parts. Taken
  before volume, loudness and the limiter; writing them changes no output sample.
- Add `--set key=value` (repeatable) to any of these to override preset keys without editing the file:
  `EngineSoundTester.exe --sweep presets\lancia_stratos_hf.ini a.wav --set wallLoss=8 --set jetNoise=0.001`
- `--sweep` takes an optional throttle after the file name (default 1). Every render also writes
  `<out.wav>.telemetry.csv`: rpm, throttle, boost, manifold and exhaust pressure, gas sound speed, cylinder
  exit temperature, IMEP, peak pressure and exhaust Mach per 5 ms, aligned with the audio.
- Add `--volume v` (0-1.5, default 1) and `--loudness dB` (the plugin's **Loudness**; off on the command line,
  95 in the window) to hear the loudness compensation offline:
  `EngineSoundTester.exe --hold presets\lancia_stratos_hf.ini h.wav 6000 1 --in --volume 0.8 --loudness 95`
- `--hold` and `--dyno` print the cycle-to-cycle scatter of the IMEP (COV, %): real engines run ~1-3% at full
  load and more at idle.
- Engine dyno: `EngineSoundTester.exe --dyno presets\skoda_fabia_rs_rally2.ini` holds full
  throttle at each rpm. It prints manifold pressure, peak cylinder pressure and indicated mean pressure
  (IMEP) from the cylinder model, then brake torque and power after Chen-Flynn friction. With a peak
  torque in Nm it also lists that peak x the preset's torque curve, to compare against.
