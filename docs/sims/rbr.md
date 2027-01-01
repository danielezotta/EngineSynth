# Richard Burns Rally

A 32-bit plugin for the [RallySimFans](https://www.rallysimfans.hu) (RSF) version of the game with its NGP physics. It
plays every RSF car that has a preset (`rsfCarIds` in `presets\*.ini`), live and in replays.

## Install
Use Setup, or from a checkout or the release zip, with the game closed:

```powershell
.\install.ps1 -RbrDir "C:\Richard Burns Rally"
```

What it changes in the game folder:
1. `Plugins\EngineSynth.dll` and `Plugins\EngineSynth\` (settings and presets) are added. On an update your
   `EngineSynth.ini` stays, and so does a preset you have tuned: the new version is put next to it as `.ini.new`.
2. `RichardBurnsRally.ini`: `udpTelemetry=1`, and `127.0.0.1:<port>` is added to `udpTelemetryEndpoints`. `6776` stays for
   SimHub and similar tools.
3. `rallysimfans_personal.ini`: `fmod_mastervolume=0` for each car that has a preset, which mutes the stock FMOD sound
   of those cars only.

The port is 6777, or another one with `-Port`; a reinstall without `-Port` keeps the one the plugin has. Backups are
saved as `*.enginesynth.bak` by the first install. If the RSF launcher turns UDP telemetry back off, enable it in the
launcher's Advanced → Telemetry tab.

`.\install.ps1 -RbrDir ... -Uninstall` removes the plugin and our presets, takes the endpoint out and gives each car its
stock volume back from the backup. Your settings and tuned presets stay in `Plugins\EngineSynth`.

To compare one car with its stock sound, close the game and switch it:
`.\install.ps1 -RbrDir ... -CarId 106 -StockAudio Original` (or `Muted`).

## Input
Input comes from the official **NGP UDP telemetry**: RPM, throttle, clutch, gear and speed, 144 Hz.
It does not patch game memory.

**Replays**: NGP sends no telemetry while a replay plays, so in RBR's replay mode the plugin reads RPM, speed,
gear and water temperature from RBR's own car info (read-only, layout from NGPCarMenu's `RBRAPI.h`), and the
car slot of the running replay. If RBR's pedal values move during the replay, the recorded throttle and clutch
are used; otherwise throttle is estimated from how the car and the engine accelerate (on when the car pulls
harder than it would coasting, the revs climb or are held above idle standing still, or the limiter is hit). Pausing the replay fades the sound like a paused stage. The log
says `engine input: RBR replay (game memory)` when this takes over.

## In-game settings
Open **Options → Plugins → Engine Synth**. Left/Right changes the selected item, and Enter resets a level.

- **Ctrl+F10** shows or hides the control window while RBR has focus. You can also select **Control window**
  on the Engine Synth menu page. The desktop window opens without taking focus and groups the controls
  into **Driving**, **Live mix**, and **Acoustics**.
- In **Live mix**, drag each source's gain below or above 100% to turn it down or up relative to the preset.
  **Reset** returns that source to 100%. The bars show each measured source's share of the source activity
  before camera acoustics, and the master meter shows the final stereo RMS in dBFS. The Road meter uses
  the tyre signal.
- **Live mix → Tune preset** shows the active car's parameters by section. Drag numeric sliders or enter
  an exact value. Switches, text, lists, and network entries have their own fields. **Unset parameters**
  exposes supported keys absent from the file. Changes preview after a short pause. **Save preset** keeps
  the changes for that car, and **Reload saved** restores the file on disk. Preset changes rebuild the synth.
- **Ctrl+F11** opens the **Developer** view during a stage or replay. Use **Show** to switch between driving
  inputs, camera and replay state, engine and audio diagnostics, engine motion, and plugin settings. Driving
  inputs show what was sent to the synth. Engine and audio shows what the synth reports while rendering.
- Run RBR windowed or borderless and tick **Keep above game** to watch the readings while you drive.
  Exclusive fullscreen can cover the desktop window. The window remembers its position and visibility.

- **Enabled**, **Volume**, **Perspective**, **Anti-lag**.
- **Loudness** (default 95, 0 = off): the dB SPL your speakers or headphones play a full-scale signal at with
  Volume 100%. The synth's full scale stands for the real car (130 dB SPL in the cabin, 120-124 outside); played
  quieter, the ear loses the low end first, so the bass is lifted to keep the car's balance. Bass boomy: raise it; thin: lower it.
- **Perspective**: *Auto* plays the camera's own receiver: cockpit = the driver's ears (the ear center follows the camera position and the head turns with its orientation), backseat = a stereo mic behind the seats, bonnet and bumper = mics on the car (with the wind on them),
  every other camera (chase, roadside, replay trackside) = an exterior receiver where the camera is. *Always in-car* =
  the driver's ears; *Always outside* = the live exterior or car-mounted view, the preset's chase mount when the game
  view is inside.
- **ReplayAcoustics** (`EngineSynth.ini` only, `[Settings]`): 1 (a fresh install) = replays heard physically, every
  camera at its true distance with the ordinary outdoor field; 0 (an `EngineSynth.ini` from before the key) = the
  earlier replay profile described under Positioning.
- **Positioning** (on by default): outside cameras hear the car from where the camera really is, read from
  RBR's car and camera matrices (read-only). Roadside replay cameras get distance, Doppler, air absorption,
  the tailpipe's direction and the body shadow: a camera ahead hears the engine sources over the exhaust, one
  behind hears the exhaust over them. A camera cut jumps to the new place instead of sweeping the pitch. Off, every
  outside camera sounds like the preset's fixed chase camera. In-car cameras are not affected. The status
  shows how far the camera is from the car. With `ReplayAcoustics=0`, every path past 5 m is heard as if 0.15 as long
  past that: a car 40 m away as from 10 m, 100 m as from 19 m; with 1 the distance is true. The travel time, so the
  Doppler, stays true either way, for a camera that stands and for one that moves. Chase, bumper and bonnet cameras (within 5 m) sound as when driving. It goes by
  distance, not camera type: in replays type 1 ("chase") is a fixed trackside camera (the log has it standing still
  while the car passes 35 m to -43 m from it), and the type list missed it. The car and camera poses are a 3x3
  rotation plus a position (car movement `*0x008EF660` +0x110/+0x140, camera info +0xCC/+0xF0), measured in a replay.
- **Level** per source (exhaust, intake, turbo, mechanical incl. body rumble, gearbox, ancillaries, brakes), 0-200%
  of the preset. Applied live. The control window's status shows the front brakes' wear (100% = worn in) and disc
  temperature.
- **Stereo width** (overrides the preset's `stereoWidth`), **Cabin reverb** (% of `cabinReflections`) and **Outside reverb**
  (% of the outdoor field's level; 0 = dry; replays play it at half that). These rebuild the synth, so the sound restarts.
- **High cut**: the outside listener's high cut in % of the preset's `outsideLowpassHz` (25-200%; the
  status shows the corner in kHz). Lower is darker; 200% is an octave brighter than the fitted value. Applied live.
- **Outside brightness** (`OutsideBrightness` in `[Mix]`, 0-300%): the exhaust's own highs outside
  (`outsideExhaustBrightDb` / `outsideExhaustRasp`) in % of the preset. More is brighter from the chase camera and the
  roadside without the hiss a higher High cut lets through; 0 is the dull note of before. The cabin is not affected;
  presets without the keys ignore it. Applied live.
- **Reset levels to preset**, **Reload presets** (picks up new preset files).

The settings are global, not per car, and are saved in `EngineSynth.ini` (`[Settings]`, `[Mix]`, `[Window]`).
Changes made in the window and on the page stay in step.

The current car's preset reloads by itself about a second after its `.ini` is saved, so you can tune it in a
text editor while RBR runs. The plugin page shows the time of the last reload. If the file fails to load,
the old preset stays and the error goes to `EngineSynth.log`.

## Limits
- Speed is read in km/h. If RSF is set to mph, only the final-drive whine's pitch is affected.
- If a replay stays silent, `EngineSynth.log` shows which replay input was used.
