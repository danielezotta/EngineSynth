# Building

Needs Windows, and Visual Studio 2019 or later (or the Build Tools) with *Desktop development with C++*, which brings
the x86/x64 compiler and a Windows 10/11 SDK. Then:

```powershell
.\build.ps1                       # tester, every sim's package, tests
.\build.ps1 -Sim assetto-corsa    # one sim's package only
.\install.ps1 -Sim assetto-corsa  # copy it into the game
```

| Output | What |
|---|---|
| `dist\Tester\` | `EngineSoundTester.exe` and the presets |
| `dist\RBR\` | the plugin (32-bit, like the game), laid out as in the game folder |
| `dist\AssettoCorsa\` | the app, its 64-bit audio process and the CSP bridge, laid out as in the game folder |
| `dist\Test\` | the unit tests |

It only does what a change needs: a target compiles if a file in its source folders (or `build.ps1`) is newer than its
output, and the tests run if their exes changed or the last run didn't pass, so a preset change just copies files.
`SynthTest` runs its tests in parallel, each in its own process (`--serial` for one process, `--only <test>` for one).
`.\build.ps1 -NoTests` compiles without running them. `.\build.ps1 -Full` rebuilds everything and runs the stress tests
at full length (200 preset swaps while rendering, 40 otherwise): use it before a commit, and after deleting a source
file, which the newer-than check can't see.

## The RBR plugin's SDK headers
The plugin interface of Richard Burns Rally is not ours to redistribute. Put your copies of `IPlugin.h` and
`IRBRGame.h`, from Warthog's RBR plugin interface sample
([release notes](https://www.drivingitalia.net/home-page/addons/rbr-plugin-interface-r5092/)), in `ext\rbrsdk\`. Without
them `build.ps1` skips the RBR plugin and builds the rest.

## Releases
The version is in `installer\product.psd1`. `.\release.ps1` rebuilds everything, runs the tests and writes the Setup
program (needs [Inno Setup](https://jrsoftware.org/isinfo.php) 6.4 or later), the zip and their checksums to
`dist\Release`, then prints the command that publishes them. `src\test\SetupTest.ps1` runs that Setup against throwaway
game folders. Installed copies find the new version through *Check for updates* (`update.ps1`), which reads the
repository's latest GitHub release, so its tag must be `v<version>` and carry all three files.

Build from the exact commit you tag. Before distributing binaries, verify that recipients can download the
matching source archive from the same release at no extra charge. Check that it includes the corresponding
source and build scripts for every distributed component. The RBR SDK headers are excluded from this repository.
Review their distribution terms and GPLv3 compatibility before shipping the plugin.
