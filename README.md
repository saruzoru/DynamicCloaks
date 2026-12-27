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

## Cape Studio

Press F1 and choose **Dynamic Cloaks > Cape Studio > Open Cape Studio**.
Closing the F1 menu closes the studio. Reopen it to continue editing.

Select a cape and armour. Turn off **Force global** to use individual fits.
Choose **Open fitting**. Select **Over armour** or **Tuck under**.

- **Whole cloak** changes height and position. Raise **Cape start** to make the collar smaller.
- **Collar** controls the collar or hood. Turn off **Show collar** to hide it. Adjust the inner edge, outer edge or both.
- **Cape** controls the hanging cloth. **Upper section** sets where the width and curve change from top to bottom.

An asterisk marks differences from Global. When editing Global, it marks changes from the defaults.
Reset a value, a section or the whole fit. **Reset all** includes shoulder placement. **My fittings** leaves placement unchanged.
Choose **Save** with **for this combo** to keep the fit and placement.

**Hide collar clipping** hides only the cloth that crosses the armour. Enable **Follow the shape of the armour** for clipping.

**Wrap around** and the top and bottom curves are experimental. Positive curves bring the edges forward.
The wrap bends the moving cloth around the sides. Arms and weapons can pass through the front edges.

## License

Copyright (C) 2026 Saruzoru. [GPL-3.0-or-later](LICENSE). The DLL links CommonLibSSE-NG.
The software comes without warranty.
