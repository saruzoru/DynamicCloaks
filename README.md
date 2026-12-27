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
Choose **Move and fit > Adjust fitting**. Under **Collar position**, set **Collar start** to the lower edge of the collar.
Raise it to affect less cloth. X moves the collar sideways, Y moves it forward or back and Z moves it up or down.
**Neckline height** adjusts the inner edge.

**Hide collar clipping** hides collar cloth that passes through armour. It works independently of **Hide cape**.
Enable **Follow the shape of the armour** for clipping. Choose **Save** with **for this combo** to keep the fit.

## License

Copyright (C) 2026 Saruzoru. [GPL-3.0-or-later](LICENSE). The DLL links CommonLibSSE-NG.
The software comes without warranty.
