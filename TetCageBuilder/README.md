<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# TetCageBuilder

`TetCageBuilder` builds cages for static surfaces and matching-topology OBJ
keyframes. It can use a uniform grid or one containing tet, refine animation
error, fit cage keyframes, and export per-tet clipped mini-meshes.

> **GPU acceleration is highly experimental.** Validate results and measure performance on your hardware. GPU paths may be slower or less stable than CPU paths; CPU construction and optimization remain available.

## Overview

The supplied Visual Studio project reads the five root-level `frame0.obj`
through `frame4.obj` files and builds a `7 x 7 x 7` grid under
`generated/keyframe/`, including matching clipped fragments. Run from the
package root. The keyframe DXR and Vulkan viewer defaults consume these outputs,
including all five cage frames; run this builder before starting a viewer.
See [demo usage](../assets/demo/README.md).

`TetCageBuilder` demonstrates the static and matching-topology keyframe surface
of `TetCageAPI.h`. OBJ is used only as sample I/O; the API consumes arrays and
is not tied to a file format.

Without an explicit `--cells` setting the CLI builds a uniform `16 x 16 x 16`
cage; the supplied debugger command explicitly selects `7 x 7 x 7`. Adaptive splitting,
keyframe optimization, compaction, and region separation are opt-in.

## Run examples

Use `frame0.obj` for the rest surface; add matching-topology animation OBJs.
The measured Adam examples below use `frame1.obj` through `frame4.obj`. Replace these filenames with your assets.
Commands assume the built executable is on `PATH`; output files are placed under the selected `--out` folder.

Missing output directories are created automatically before writing cage,
fragment, material and diagnostic files, including separately selected report
paths. Directory-creation failures are reported with their filesystem path.

### Bundled five-frame default and viewer playback

```bat
TetCageBuilder.exe frame0.obj frame1.obj frame2.obj frame3.obj frame4.obj --out generated/keyframe --cells 7 7 7 --threads 4 --write-clipped-tets-combined --write-animated-tet-quality-stats
TetCageDxrSample.exe --mini-mesh generated/keyframe/frame0_clipped_tets_combined.obj --rest-cage generated/keyframe/frame0_tet_cage.obj --cage generated/keyframe/frame0_tet_cage.obj --cage generated/keyframe/frame1_deformed_tet_cage.obj --cage generated/keyframe/frame2_deformed_tet_cage.obj --cage generated/keyframe/frame3_deformed_tet_cage.obj --cage generated/keyframe/frame4_deformed_tet_cage.obj --fps 2 --loop-mode pingpong
TetCageVulkanRTSample.exe --mini-mesh generated/keyframe/frame0_clipped_tets_combined.obj --rest-cage generated/keyframe/frame0_tet_cage.obj --cage generated/keyframe/frame0_tet_cage.obj --cage generated/keyframe/frame1_deformed_tet_cage.obj --cage generated/keyframe/frame2_deformed_tet_cage.obj --cage generated/keyframe/frame3_deformed_tet_cage.obj --cage generated/keyframe/frame4_deformed_tet_cage.obj --fps 2 --loop-mode pingpong
```

Both viewers use the same rest cage, matching rest fragments and all five cage
frames. The debugger defaults match the builder command above. `--cells` sets
the grid resolution; the API keeps tetrahedra intersecting the source surface.

### Uniform static cage

```bat
TetCageBuilder.exe frame0.obj --out generated/static --cells 12 18 12 --write-combined-clipped-tet-obj
```

### One containing tetrahedron

```bat
TetCageBuilder.exe frame0.obj --out generated/single --single-tet-cage --single-tet-method optimize --write-combined-clipped-tet-obj
```

### Keyframes with triangle-frame binding

```bat
TetCageBuilder.exe frame0.obj frame1.obj frame2.obj --out generated/keyframe --binding-mode triangle --write-combined-clipped-tet-obj
```

### Keyframes with PCA binding

```bat
TetCageBuilder.exe frame0.obj frame1.obj frame2.obj --out generated/pca --binding-mode pca --pca-neighbor-count 10 --write-combined-clipped-tet-obj
```

### Adaptive keyframe cage

```bat
TetCageBuilder.exe frame0.obj frame1.obj frame2.obj --out generated/adaptive --adaptive-refine-passes 3 --write-combined-clipped-tet-obj --write-reconstruction-distance-stats
```

### CPU Adam on a fixed topology

This CPU run uses 200 full-batch updates per target frame. See the measured
results and limitations below.

```bat
TetCageBuilder.exe frame0.obj frame1.obj frame2.obj frame3.obj frame4.obj --out generated/optimized --cells 4 4 4 --binding-mode triangle --refine-cage-keyframes --optimizer adam --optimizer-backend cpu --opt-iterations 200 --opt-batch-size 0 --opt-learning-rate 0.001 --opt-random-seed 1337 --write-starting-cages --write-combined-clipped-tet-obj --write-reconstruction-distance-stats --write-animated-tet-quality-stats --threads 4
```

No adaptive refinement or retry loop is enabled. `--opt-batch-size 0` means a
full batch, not zero samples; larger surfaces can make each update expensive.

### GPU Adam with the same fitting settings

```bat
TetCageBuilder.exe frame0.obj frame1.obj frame2.obj frame3.obj frame4.obj --out generated/optimized_gpu --cells 4 4 4 --binding-mode triangle --refine-cage-keyframes --optimizer adam --optimizer-backend d3d12 --gpu-batch-size 0 --opt-iterations 200 --opt-batch-size 0 --opt-learning-rate 0.001 --opt-random-seed 1337 --write-starting-cages --write-combined-clipped-tet-obj --write-reconstruction-distance-stats --write-animated-tet-quality-stats --threads 4
```

This uses the CPU example's inputs, grid, bindings, 200 updates, relative learning
rate 0.001, seed, regularization, best-cage settings and four host threads.
`--gpu-batch-size 0` explicitly requests the same full-data batch on D3D12;
`--opt-batch-size 0` alone controls the CPU batch size. Output files go to a
separate directory for comparison. No adaptive refinement or retries are enabled.

GPU acceleration is highly experimental and requires a D3D12-enabled Windows
build. These settings transfer the measured CPU recipe; GPU error reduction and
performance have not been measured. Floating-point arithmetic and backend
execution differ, so equal settings do not promise equal results. Compare the
reconstruction and animated-tet-quality CSVs; lower RMS can still increase
maximum distance, as shown in the CPU measurements below.

### Separate independently moving regions

```bat
TetCageBuilder.exe frame0.obj frame1.obj frame2.obj --out generated/separated --separate-deforming-regions --write-combined-clipped-tet-obj
```

Use `TetCageBuilder.exe --help` for the complete option list. The output prefix
comes from the first input filename: the static command above writes
`generated/static/frame0_tet_cage.obj` and
`generated/static/frame0_clipped_tets_combined.obj`.

## Major modes

| Goal | Main options | Notes |
|---|---|---|
| Uniform regular cage | `--cells NX NY NZ`, `--padding F` | Default path; empty tets are culled |
| One bounding tet | `--single-tet-cage`, `--single-tet-method` | Bypasses grid, culling, and compaction |
| Keyframe deformation | Add one or more matching-topology OBJ frames | Uses triangle bindings by default; PCA is optional |
| Adaptive keyframe cage | `--adaptive-refine-passes N` | Splits high-error tets and rebuilds bindings |
| Optimize cage keyframes | `--refine-cage-keyframes` | Fixed topology; CPU or optional D3D12 backend |
| Compact rest cage | `--compact-cage`, `--cage-compaction-mode MODE` | Runs after culling and before final bindings |
| Separate moving regions | `--separate-deforming-regions` | Requires keyframes; preserves intentional split copies |
| Exclude caller-owned patch | `--exclude-triangles` or `--exclude-vertices` | Emits ownership/border records when requested |

## Keyframe binding and optimization

Supplying later OBJ files enables bindings. All files must have matching vertex
and triangle topology.

- `--binding-mode triangle` stores a local triangle frame per cage vertex.
- `--binding-mode pca --pca-neighbor-count N` uses a local PCA frame and falls
  back to the triangle path when a neighborhood is degenerate.
- `--deform-parallelism vertices|keyframes` chooses the CPU scheduling axis.
- `--refine-cage-keyframes` enables fixed-topology cage-position optimization.
- `--optimizer adamw|adam|sgd-momentum` and `--optimizer-backend cpu|d3d12`
  select the optimizer. D3D12 is available only in an enabled Windows build.

Use `--write-starting-cages` to retain the binding result next to an optimized
result. Use the reconstruction CSV to compare the starting and final cages.

### Measured CPU Adam example

For a separate binding-only baseline with the same topology and settings, run:

```bat
TetCageBuilder.exe frame0.obj frame1.obj frame2.obj frame3.obj frame4.obj --out generated/baseline --cells 4 4 4 --binding-mode triangle --write-reconstruction-distance-stats --write-animated-tet-quality-stats --threads 4
```

The CPU Adam example above was tested directly on the original `frame0.obj`
through `frame4.obj` files from the supplied asset archive. Their `cyclic_wind`
animation times are 0, 0.625, 1.25, 1.875 and 2.5 seconds. `frame0.obj` is the
source surface and each later OBJ is fitted independently. All files must have
matching vertex order and triangle topology. The builder does not load GLB.
The uniform 4 x 4 x 4 grid retains 183 tets for these inputs.

| Target OBJ | Time (seconds) | Binding RMS | CPU Adam RMS | RMS reduction |
|---|---|---|---|---|
| frame1.obj | 0.625 | 0.0344152 | 0.0279054 | 18.92% |
| frame2.obj | 1.250 | 0.0545616 | 0.0430499 | 21.10% |
| frame3.obj | 1.875 | 0.0611446 | 0.0475836 | 22.18% |
| frame4.obj | 2.500 | 0.0543192 | 0.0441649 | 18.69% |

RMS values are in object units, measured over all 1,225,530 embedded clipped
surface samples for each target frame. This report is sample-count weighted,
not surface-area weighted. Independent binding-only runs reproduced the starting
RMS values; optimization changes cage positions while preserving the rest cage
and tet connectivity. Compare `binding_initial` and `optimized` rows in
`generated/optimized/reconstruction_distance_stats.csv`, or compare the separate
baseline CSV's `deformed` rows against the optimized rows. The `source` row is
the rest-surface self-reconstruction check, not an animated fitting result.

Lower RMS does not guarantee lower worst-case error or valid tetrahedra. For
these files, maximum distance increases in every target frame: frame1
0.1262741 to 0.1404975; frame2 0.1642227 to 0.1841854; frame3 0.1934218 to
0.2090871; frame4 0.2072614 to 0.2519019. Use this recipe when reducing overall
RMS is the goal; it is not a maximum-distance minimizer. Neither the baseline
nor the Adam result has inverted or degenerate tets at the five reported poses.
Inspect `animated_tet_quality_stats.csv` before using a result. Check the full
animation and interpolated poses for your application; these measurements cover
only the supplied OBJ poses and do not guarantee valid tets on other assets.

The default regularization weights and best-cage checks are retained. The run
does not use least-squares initialization, adaptive splitting, or retries, so
the reductions here come from Adam fitting on the fixed topology. These are
measured starting settings, not guaranteed improvements for every asset.

## Adaptive refinement

`--adaptive-refine-passes N` enables error-driven splitting. The builder
measures keyframe reconstruction error, splits selected high-error tets, and
rebuilds bindings. Stop conditions can be set with
`--target-reconstruction-rms` and `--target-reconstruction-max`; the split set
can be bounded with `--adaptive-refine-top-fraction` and
`--adaptive-refine-max-tets`.

The loop is implemented by `TetCageAPI::refineCageForKeyframes` in
`TetCageAPI_Keyframe.h`, selected through the `TetCageAPI.h` entry point. The sample only loads OBJ frames, maps CLI settings and prints progress.
It does not carry a second refinement controller or numerical scoring path.

For engine arrays, supply a `KeyframeMeshSequence`; its frame count excludes the
reference mesh. Each callback returns a borrowed `const TriangleMesh&`, valid
until the next frame request. An in-memory sequence can return its existing
meshes directly; a streaming loader may reuse one scratch mesh. The synchronous
call retains neither callback nor frame references.

`maxPasses` defaults to zero. `splitTopFraction` defaults to 0.10; both zero and
one select all eligible tets before the optional `maxSplitTetsPerPass` cap. The
CLI's `--adaptive-refine-max-tets` maps to that per-pass parent-tet cap, not a
final cage-size limit. RMS and maximum targets use object units; all positive
targets must be met before stopping. Optional `normalWeight` uses the existing
orientation-insensitive normal discrepancy for ranking, not a validity proof.

Each selected parent is split one-to-four and bindings are rebuilt using the
supplied build policy's triangle/PCA mode, normal convention and thread count.
Rebinding does not rerun compaction. Original culling/compaction statistics and
the optional pre-compaction snapshot are preserved. Single-tet mode, no later
frames or zero passes return the input cage unchanged.

Progress callbacks report Started, Evaluated, SplitSelected and Refined events.
Returned pass errors describe the field **before** that pass's split. Reaching
the pass limit adds no extra final-field measurement and does not mean the error
target was met. Use the existing diagnostics on the final cage if required.
Frame exceptions and topology mismatches propagate; no partially refined result
is returned. Source meshes/animation are unchanged. Final clipping and optional
fixed-topology CPU/D3D12 position optimization remain subsequent stages.


```cpp
TetCageAPI::CageBuildOptions buildOptions;
buildOptions.buildBindings = true;
auto initial = TetCageAPI::buildCage(referenceMesh, buildOptions);
TetCageAPI::KeyframeMeshSequence sequence;
sequence.frameCount = laterFrames.size();
sequence.frame = [&](std::size_t i) -> const TetCageAPI::TriangleMesh& { return laterFrames.at(i); };
TetCageAPI::AdaptiveKeyframeRefinementOptions refinement;
refinement.maxPasses = 3;
auto result = TetCageAPI::refineCageForKeyframes(referenceMesh, std::move(initial), sequence, buildOptions, refinement);
// result.build owns the final cage/bindings; result.passes and result.stop explain the work.
```

## Rest-cage compaction

`--compact-cage` moves eligible cage vertices after empty-tet culling. Candidate
modes are `conservative-contact`, `boundary`, `boundary-split`, and
`boundary-vertex-edge-split`. The pass rejects moves that violate containment,
introduce clipped area, invert or collapse affected tets, or fail the configured
shape/volume thresholds.

Use `--write-pre-compaction-cage` to retain the geometry-only input to this
pass. Single-tet construction does not run compaction.

## Separating independently deforming regions

`--separate-deforming-regions` separates nearby surface patches with incompatible
motion while preserving real source continuations. It runs before final binding
and clipping. Preserve the exported split copies and ownership metadata; never
weld cage vertices by position. See the implementation reference for motion
classification, cut guards and local clipping domains.

## Caller-owned patches

Triangle and vertex selectors operate in the original source domain. A triangle
selected by vertices is excluded only when all three corners are selected.
Optional reports preserve masks, active-domain maps, vertex roles, and border
edges. Render the excluded subset through the caller's full deformation path;
the remaining source is represented by the tet fragments.

## Outputs

| Output | Purpose |
|---|---|
| `<stem>_tet_cage.obj` | Final source cage |
| `<key>_deformed_tet_cage.obj` | Binding-evaluated keyframe cage |
| `<key>_optimized_tet_cage.obj` | Optimized keyframe cage |
| `<key>_starting_tet_cage.obj` | Optional pre-optimization cage |
| `cage_bindings.txt` | Sample serialization of final bindings |
| `reconstruction_distance_stats.csv` | Optional global reconstruction report |
| `<stem>_clipped_tets/` | Optional one-OBJ-per-tet fragments |
| `<stem>_clipped_tets_combined.obj/.mtl` | Optional combined fragment asset |
| Triangle-exclusion report and ownership OBJs | Optional caller/tet ownership handoff |

The custom OBJ records are sample conventions. Engine integrations should
serialize the corresponding API arrays directly.

## Renderer handoff checklist

- Preserve cage vertex order and groups of four tet indices.
- Preserve fragment `tetIndex`, source-triangle provenance, and vertex
  attributes.
- Preserve split copies and separation metadata without positional welding.
- Apply the same cage topology to every keyframe.
- Require animated signed volume/shape and reconstruction error over the
  application's complete animation set.

## Optional original-triangle barycentrics

The API can return source-triangle 2D coordinates per clipped vertex; sample OBJ
writers do not serialize them. See the
[API correspondence contract](../include/ARCHITECTURE.md#optional-source-correspondence-and-omms).

## Implementation reference

The [PDF guide](TetCageBuilder_User_Guide.pdf) includes these launch instructions plus
[architecture and algorithms](ARCHITECTURE.md): data ownership, processing
stages, numerical methods and runtime limitations.

Keep the complete six-header API include directory when copying this sample.
Continue including `TetCageAPI.h`; existing feature/backend switches select the
keyframe or skinned workflow and optional GPU/OMM companions automatically.

## Build requirements

The supplied Visual Studio project uses platform toolset `v145` in every
configuration; build the solution with Visual Studio 2026 and its C++ tools.

CMake supports x64 VS2022 with `vs2022-cpu` (CMake 3.21+) and
VS2026 with `vs2026-cpu` (CMake 4.2+). Use the matching
`-debug` or `-release` build preset. The [CMake guide](../BUILDING_WITH_CMAKE.md#presets)
explains generated projects, native toolsets and separate build directories.

## Clipped vertex sharing

Clipping reuses exact complete vertex payloads inside each tet, preserving all
attribute and bone-weight seams and triangle provenance. Per-vertex source-relative
barycentric output retains triangle domains. Vertex counts and local indices may
change while every triangle corner remains identical; always use exported indices.

## License

This project is distributed under the zlib License
(`SPDX-License-Identifier: Zlib`). See `../LICENSE.txt`.
