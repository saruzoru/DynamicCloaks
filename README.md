# Dynamic Cloaks

SKSE plugin for Skyrim SE/AE (Skyrim VR built in, never run). Cloth simulation for cloaks and capes: the plugin moves a guide sheet with its own
solver and deforms the cape mesh per vertex. The cape lies between the back and back gear (bow, quiver, shield,
backpack), is pushed by arms and legs, kept out of the worn armour, and reacts to wind, rain and water. No ESP, no
mesh edits. Settings in `SKSE/Plugins/DynamicCloaks.ini` or, with SKSE Menu Framework, in game (F1).

Skyrim VR: the build includes it (`ENABLE_SKYRIM_VR=ON`) but it has never been run. It needs VR Address Library
for SKSEVR. In VR the plugin uses a swap-chain Present flush point only; without one it leaves the cloaks to the game.

## Build

Requirements: Visual Studio 2022 (C++ desktop workload), CMake 3.25+, Ninja, vcpkg packages for the
`x64-windows-static-md` triplet: `spdlog`, `fmt`, `directxtk`, `directxmath`, `rapidcsv`.

1. Clone with submodules (OpenVR, for the Skyrim VR part) [CommonLibSSE-NG](https://github.com/alandtse/CommonLibSSE-NG) v16.7.0 into `extern/CommonLibSSE-NG`
   (or pass `-DDC_COMMONLIB_DIR=<path>`).
2. From a VS x64 developer prompt:

```
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_TOOLCHAIN_FILE=<vcpkg>/scripts/buildsystems/vcpkg.cmake -DVCPKG_TARGET_TRIPLET=x64-windows-static-md
cmake --build build --target DynamicCloaks cloak_offline
```

Output: `build/DynamicCloaks.dll`. Install layout:

```
SKSE/Plugins/DynamicCloaks.dll
SKSE/Plugins/DynamicCloaks.ini        (from DynamicCloaks.ini)
```

## Offline bench

`cloak_offline` runs the solver without the game. It needs cape meshes in the `.dcmesh` format read by
`LoadDcMesh` in `tests/offline.cpp`; none are included.

```
cloak_offline <folder with .dcmesh files>                 pass/fail suite
cloak_offline <folder> dump <out folder>                  records a 65 s play-through per cape (.dcv)
python tools/view_motion.py <file.dcv> stats|plot|strip   reads a recording
```

Environment switches for the recording: `DC_GEAR`, `DC_BIGBOW`, `DC_FPS`, `DC_UNEVEN`, `DC_WET`.

## Source layout

- `src/rig_sim.*`: guide sheet solver (fixed 120 Hz, body frame).
- `src/sheet_sim.*`: per-vertex deformation, back gear, armour and limb pushes.
- `src/torso_shell.*`, `src/shell_game.*`: collision shell baked from worn armour; back gear boxes.
- `src/vb_bridge.*`, `src/render_hook.*`: writes the cape's vertex buffer; wet darkening.
- `src/world.*`: wind, rain, water, wetness.
- `src/menu.*`, `src/config.*`: settings.

## License

Copyright (C) 2026 Saruzoru

GPL-3.0-or-later. See [LICENSE](LICENSE). This program is distributed without any warranty.
Statically links CommonLibSSE-NG (GPL-3.0-or-later).
