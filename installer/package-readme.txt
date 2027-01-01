Engine Synth: car engine sound generated live from the simulator's physics.

Setup.exe does all of this for you. From the zip, open PowerShell in this folder and run:

  powershell -ExecutionPolicy Bypass -File install.ps1                        every supported simulator found
  powershell -ExecutionPolicy Bypass -File install.ps1 -RbrDir "C:\Richard Burns Rally"  Richard Burns Rally in that folder
  powershell -ExecutionPolicy Bypass -File install.ps1 -AcDir "C:\Program Files (x86)\Steam\steamapps\common\assettocorsa"  Assetto Corsa in that folder

Add -Uninstall to take it out again. The files in installer\sims say what is changed in each game.
dist\Tester\EngineSoundTester.exe plays the presets without a simulator.

Copyright (c) 2026 Daniele Zotta.
Engine Synth is free software under the GNU General Public License, version 3 only
(GPL-3.0-only). It comes without warranty. See LICENSE for the full terms.

For the matching source code, select the Source code (zip) download for the same
release version at https://github.com/danielezotta/EngineSynth/releases.
Build instructions are in docs/building.md in the source archive.
