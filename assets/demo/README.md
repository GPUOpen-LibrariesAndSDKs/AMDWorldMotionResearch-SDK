<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# Builder outputs and procedural demos

All seven Visual Studio projects use the package root as their working directory.
Build the executables, then run the matching builder before starting a viewer:

- `TetCageBuilder` uses root-level `frame0.obj` through `frame4.obj` as one
  sequence on a `7 x 7 x 7` grid. Both keyframe viewer defaults use its matching
  fragments and all five cage frames under `generated/keyframe/`.
- `SkinnedTetCageBuilder` uses root-level `scene.glb` on a uniform `7 x 7 x 7`
  grid. Both skinned viewers and the hybrid viewer use its matching cage and
  fragments under `generated/skinned/`, with `scene.glb` as the animation source.

The native project defaults, CMake Visual Studio defaults and `RunDemo.cmd`
share these arguments through `launch.json`. CMake enables them with
`TETCAGE_CONFIGURE_DEMO_DEBUGGER=ON` by default at the top level. Select the
matching builder as the startup project, run it once, then select the viewer
and press F5. Re-run the builder after changing its inputs or output settings.
The archive contains sources; building a project does not itself generate cages.

From the package root, after running the skinned builder, the launcher defaults
to skinned DXR:

```bat
RunDemo.cmd
RunDemo.cmd -Viewer HybridRasterDXRTetCageSample
RunDemo.cmd -Viewer SkinnedTetCageVulkanRTSample -BinDirectory build/bin/Release
```

After running the keyframe builder:

```bat
RunDemo.cmd -Viewer TetCageDxrSample
RunDemo.cmd -Viewer TetCageVulkanRTSample -BinDirectory build/bin/Release
```

Use `-BinDirectory` for custom build locations. GPU/SDK and shader/DXC deployment
requirements still apply. The builder READMEs show exact generation commands
and a tested skeleton-adaptive example for root-level `character.glb`.

Small procedural sources and prebuilt cages remain here as alternate inputs.
They use four matching cage keyframes or a two-joint box, with separate LBS and
DQS cages, a uniform `4 x 4 x 4` cage and 32 original-motion samples. To use them,
replace the viewer's arguments with the corresponding paths under
`assets/demo/keyframes/`, or `assets/demo/lbs/` and `assets/demo/dqs/`, and use
`assets/demo/hybrid_fixture.gltf` for skeletal animation. Hybrid tet playback
requires LBS. Keep each cage, fragment file and animation together.

The procedural demo files use the package's zlib license. `LICENSES.json` also
inventories the seven mandatory root inputs; root-level `character.glb` has the
separate CC0 attribution in the top-level README. Builder outputs are generated
locally and are not bundled in the source archive. These examples demonstrate
loading and playback; sampled quality does not certify continuous motion.
