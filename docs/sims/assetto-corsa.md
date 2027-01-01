# Assetto Corsa

## In-game app

The original Assetto Corsa loads Engine Synth as a Python app. The app controls a Windows audio
process that generates the engine sound live from the player's telemetry. It uses the game's stock
Python interface. CSP and FMOD Studio are unnecessary.

| Sound | Folder in `content\cars` | Preset |
|---|---|---|
| Audi R8 V10 plus (2012-15) | `ks_audi_r8_plus` | `audi_r8_v10_plus.ini` |
| Fiat Abarth 595 SS, all three versions (the 65 bhp Step 2 has the 32 hp engine's sound) | `ks_abarth_595ss`, `ks_abarth_595ss_s1`, `ks_abarth_595ss_s2` | `fiat_abarth_595_ss.ini` |
| Ford Escort RS Cosworth Group A (the same Cosworth YB engine) | `ford_escort_wrc_by_jlr` | `ford_escort_rs_cosworth_grpa.ini` |
| Lancia 037 Rally | `grb_lancia_037` | `lancia_037.ini` |
| Lancia Stratos HF | `actk_lancia_stratos_gr4` | `lancia_stratos_hf.ini` |
| Skoda Fabia RS Rally2 | `lf_skoda_fabia_rs_rally2` | `skoda_fabia_rs_rally2.ini` |
| Toyota GR Yaris Rally2 | `toyota_yaris_gr_rally 2` | `toyota_gr_yaris_rally2.ini` |

Another car needs its folder in `CARS` (`EngineSynthAC.py`) and in `cars` (`EngineSynthBridge.lua`), both in lower case.
The rev limiter comes from the game, not from the preset: mods often rev higher or lower than the preset's car.

1. Install with Setup, or from a checkout or the release zip with `.\install.ps1 -Sim assetto-corsa` (add
   `-AcDir "C:\Program Files (x86)\Steam\steamapps\common\assettocorsa"` if the game isn't found in a Steam library). It adds the Python app
   (`apps\python\EngineSynthAC`) and the optional CSP Lua bridge (`apps\lua\EngineSynthBridge`). It changes no
   game file; `-Uninstall` takes both out.
2. Enable **EngineSynthAC** in the game's Python app settings. Start an offline Practice session
   with one of the cars above.
3. The synth starts by itself with the session and stops when the game exits. To stop it or start it again, open
   **Engine Synth** from the in-game app sidebar.

The app starts at 180% synth volume (5 dB over the RBR plugin's 100%) and 140% exhaust, with the 95 dB
loudness-compensation setting, high fidelity, and camera gain compensation. With CSP, the equalizer below changes them. The Windows mixer still controls playback volume.

### Camera, replay, and stock engine audio with CSP

With CSP 0.2.11 and Lua apps enabled, **Engine Synth Bridge** sends the active camera and car poses
to the synth. Cockpit, dash, bonnet, bumper, chase, and trackside views follow the camera. The app
uses the recorded replay frame clock and the same pedal estimator and camera-cut handler as the RBR
plugin. It plays the player's car and pauses or resets its playback state on replay pause or seek.

The bridge mutes the car's stock engine channel while the synth's audio device is ready and the
bridge is receiving confirmations. It restores the previous car volume when the synth stops,
the audio device drops, or the bridge unloads. The separate Windows output volume is unaffected.

### Equalizer

Open **Engine Synth Equalizer** in the CSP app sidebar. It has the RBR plugin's mixing controls: a level for the
exhaust, intake, turbo, mechanical, gearbox, ancillaries, brakes and road, each with its live share of the sound,
plus the volume and the outside high cut and brightness. Changes are heard at once, apply to every car, and are kept
between sessions. **Reset** puts one back to its default, **Reset all** all of them. Without CSP the defaults play.

Without a running CSP bridge, **Fallback** selects the fixed cockpit or exterior mix
while the synth is stopped. The stock game controls its own engine volume in that mode.

## Standalone companion

This experimental Windows app reads the original Assetto Corsa's live player-car telemetry. It
feeds RPM, throttle, brake, speed, and gear to the same procedural synth as the Richard Burns Rally
plugin. It plays through the default audio device alongside the game. Use the game's audio controls
to reduce the stock engine mix when evaluating the synth.

From the repository root, build and run with a preset suited to the car you're driving.

```powershell
.\build.ps1 -Sim assetto-corsa
.\dist\AssettoCorsa\apps\python\EngineSynthAC\EngineSynthAC.exe .\presets\lancia_stratos_hf.ini
```

Enter a live driving session. The app defaults to the cabin mix. Add `--out` for the preset's fixed
exterior mix. Playback fades when the game pauses or telemetry stops arriving. Press Ctrl+C to exit.

Choose the preset manually each time. Both modes model tarmac, play the player car during live
driving, and send stereo output to the Windows default audio device.

The telemetry layout follows the [original Assetto Corsa shared-memory reference](https://assettocorsamods.net/threads/doc-shared-memory-reference.58/).
