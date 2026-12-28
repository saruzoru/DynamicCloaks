# Dynamic Cloaks

SKSE plugin by Saruzoru. Dynamic cloth physics for worn cloaks and capes.
The default **Move only** keeps the original fit. All other features are experimental.

## Requirements

- SKSE for the installed game and Address Library for SKSE Plugins.
- A cape or cloak. The plugin adds no items.
- Optional SKSE Menu Framework for in-game settings. The INI works without it.

Skyrim VR: built in, never run. Use SKSEVR and VR Address Library for SKSEVR. Please report whether capes move in VR.

## Build

Use Visual Studio 2022 with the C++ desktop workload, CMake 3.25 or newer, Ninja and vcpkg.
Install spdlog, fmt, directxtk, directxmath and rapidcsv for the x64-windows-static-md triplet.
Clone [CommonLibSSE-NG](https://github.com/alandtse/CommonLibSSE-NG) 16.7.0 or newer with submodules, including OpenVR, into `extern/CommonLibSSE-NG`.
Set VCPKG_ROOT and run the following from a Visual Studio x64 PowerShell prompt.

```powershell
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release "-DCMAKE_TOOLCHAIN_FILE=$env:VCPKG_ROOT/scripts/buildsystems/vcpkg.cmake" -DVCPKG_TARGET_TRIPLET=x64-windows-static-md
cmake --build build --target DynamicCloaks -j 1
```

Place `build/DynamicCloaks.dll` and `DynamicCloaks.ini` in `SKSE/Plugins` under the Data directory.

## First person

Open **F1 > Dynamic Cloaks > NPCs & performance > Pause physics in first person**.
**My cape** starts checked. **NPC capes** starts unchecked. Physics resumes when you return to third person.

The same settings are in `DynamicCloaks.ini`. Use `1` to pause and `0` to keep moving.

```ini
[General]
bPausePlayerFirstPerson = 1
bPauseNPCFirstPerson = 0
```

## Cape Studio

Press F1 and choose **Dynamic Cloaks > Cape Studio > Open Cape Studio**.
Closing the F1 menu closes the studio. Reopen it to continue editing.
At 1280 × 720, scroll inside the settings panel to reach the lower controls.

Select a cape and armour. Turn off **Force global** to use individual fits.
Choose **Open fitting**. Select **Over armour** or **Tuck under**.

- **Whole cloak** changes height and position. Raise **Cape start** to make the collar smaller.
- **Collar** controls the collar or hood. Turn off **Show collar** to hide it. Adjust the inner edge, outer edge or both.
- **Cape** controls the hanging cloth. **Upper section** sets where the width and curve change from top to bottom.

An asterisk marks differences from Global. When editing Global, it marks changes from the defaults.
Reset a value, a section or the whole fit. **Reset all** includes shoulder placement. **My fittings** leaves placement unchanged.
Choose **Save** with **for this combo** to keep the fit and placement.

**Hide collar clipping** hides only the cloth that crosses the armour. Enable **Follow the shape of the armour** for clipping.

### Fit with points

Select a cape and armour, then choose **Fit with points**. Turn off **Force global** when prompted.
While you place points the cape is see-through and follows each point you add or drag.

- **Inner collar**. Click around the neck opening.
- **Outer collar**. Click around the shoulders, outside the neck opening.
- **Cape edge**. Click across the back. The top edge of the cape is pinned to the armour there.

**Staple to back** sets five cape edge points along the top of the cape, with the collar shown or hidden.
Any order works. One point is enough to move the cape. Each line holds up to 16 points.
The collar is drawn up to the inner points, even with **Hide the cape inside neck and head** turned on.
Turn off **Show collar** to use only the cape edge. Turn off **Show cape** to use only the collar.
Choose **Preview fit** to see the finished cape, then **Save** for this combo.
Turn off **Use points** to return to the sliders without losing your points.

### Curves

The top and bottom curves are experimental. Positive values bring the edges forward. Negative values bend them back.

## License

Copyright (C) 2026 Saruzoru. [GPL-3.0-or-later](LICENSE). The DLL links CommonLibSSE-NG.
The software comes without warranty.
