<!-- Copyright (c) 2026 Advanced Micro Devices, Inc. -->
<!-- SPDX-License-Identifier: Zlib -->

# SkinnedTetCageBuilder

Build tetrahedral cages and per-tet clipped fragments from a skinned
GLB/glTF asset. Use skeleton-driven construction for articulated models or a
grid/bounding tet for general approximations.

> **GPU acceleration is highly experimental.** Validate results and measure performance on your hardware. GPU paths may be slower or less stable than CPU paths; CPU construction and optimization remain available.

## Overview

The Visual Studio default builds root-level `scene.glb` on a uniform
`7 x 7 x 7` grid, writing matching cage/fragments under `generated/skinned/`.
Run it from the package root before launching the skinned DXR, Vulkan or hybrid
viewer; their defaults use these files and `scene.glb`.
See [demo usage](../assets/demo/README.md).

The sample adapts GLB/glTF to the header-only `SkinnedTetCageAPI`. Uniform,
Adaptive and SingleTetrahedron modes construct from source geometry;
SkeletonAdaptive uses the resting skeleton. Its aware preset adds explicit
coverage, joint-continuity and sampled-quality requirements. All modes support
LBS, proper-rigid DQS and positive-uniform-scale DQS; input and output influence counts are configurable.

Use [automatic mode](#automatic-configuration) (`--auto-build`) to search and
validate cage settings while preserving the original animation.

Textures are optional for construction, fitting and clipping. Missing images
produce warnings; material references are retained for rendering. Geometry,
skin buffers and material metadata must be valid. Viewers retain their own
texture requirements.

## Run examples

Examples use `input.glb` as a placeholder for your skinned glTF/GLB asset.
Choose the construction and playback model to match your application.
Commands assume the built executable is on `PATH`. Each command writes a cage and its matching fragment OBJ;
keep that pair together when opening a viewer.

Missing output directories are created automatically before writing cage,
fragment, material and diagnostic files, including separately selected report
paths. Directory-creation failures are reported with their filesystem path.

### Bundled scene default and viewer playback

```bat
SkinnedTetCageBuilder.exe scene.glb generated/skinned/scene_uniform_7_tet_cage.obj --uniform-cage --cells 7 7 7 --threads 4 --write-clipped-tet-surfaces generated/skinned/scene_uniform_7_fragments.obj
SkinnedTetCageDXRSample.exe --cage generated/skinned/scene_uniform_7_tet_cage.obj --fragments generated/skinned/scene_uniform_7_fragments.obj --gltf scene.glb --animation-index 0
SkinnedTetCageVulkanRTSample.exe --cage generated/skinned/scene_uniform_7_tet_cage.obj --fragments generated/skinned/scene_uniform_7_fragments.obj --gltf scene.glb --animation-index 0
```

The debugger defaults match the builder command above. Keep its cage and
fragment pair together; both viewers read the original bundled animation.

### Bundled character with SkeletonAdaptive

The bundled character uses a 25-joint rig.

This example uses the included `character.glb`. Automatic configuration selects
construction/repair settings and original feedback poses for the adaptive
skeleton preset while retaining strict normal-quality checks. The extra 32/125
pose banks are shared validation grids, and the independent holdout remains
enabled. The command writes diagnostics as well as a matching viewer pair.

```bat
SkinnedTetCageBuilder.exe character.glb generated/character/cage.obj --skeleton-preset adaptive --auto-build --auto-required-samples 32 --auto-required-samples 125 --pose-quality-policy normal --threads 4 --write-clipped-tet-surfaces generated/character/fragments.obj --auto-report generated/character/search.json --write-pose-quality generated/character/pose_quality.json --write-skeleton-quality generated/character/quality.json
```

Open these outputs in either skinned viewer using `--cage
generated/character/cage.obj --fragments generated/character/fragments.obj
--gltf character.glb --animation-index 0`. The animation is not modified.
See the package's top-level License section for this model's CC0 attribution.

### Bundled character: high quality within 1,500 tets

Run these commands from the repository root with the current builder on `PATH`.
They use the exact tested automatic-search and validation settings for the
bundled 25-joint `character.glb`; only input/output paths have been relocated.
LBS and DQS write separate cage/fragment pairs and diagnostic reports.

**LBS:**

```bat
SkinnedTetCageBuilder.exe character.glb generated/character_lbs1500/cage.obj --skeleton-preset adaptive --write-skeleton-quality generated/character_lbs1500/quality.json --auto-build --auto-max-influences 8 --auto-selection-samples 32769 --auto-holdout-samples 65537 --auto-required-samples 32 --auto-required-samples 125 --auto-report generated/character_lbs1500/search.json --threads 4 --skinning-model lbs --pose-quality-policy normal --pose-min-volume-ratio 1e-6 --pose-min-shape 1e-8 --write-pose-quality generated/character_lbs1500/pose_quality.json --auto-objective error --auto-max-tets 1500 --auto-max-attempts 10 --auto-time-limit 1800 --auto-initial-samples 129 --auto-preferred-influences 8 --write-clipped-tet-surfaces generated/character_lbs1500/fragments.obj
```

**DQS:**

```bat
SkinnedTetCageBuilder.exe character.glb generated/character_dqs1500/cage.obj --skeleton-preset adaptive --write-skeleton-quality generated/character_dqs1500/quality.json --auto-build --auto-max-influences 8 --auto-selection-samples 32769 --auto-holdout-samples 65537 --auto-required-samples 32 --auto-required-samples 125 --auto-report generated/character_dqs1500/search.json --threads 4 --skinning-model auto-dqs --pose-quality-policy normal --pose-min-volume-ratio 1e-6 --pose-min-shape 1e-8 --write-pose-quality generated/character_dqs1500/pose_quality.json --auto-objective error --auto-max-tets 1500 --auto-max-attempts 10 --auto-time-limit 1800 --auto-initial-samples 129 --auto-preferred-influences 8 --write-clipped-tet-surfaces generated/character_dqs1500/fragments.obj
```

Both commands prioritize animation approximation error and prefer up to eight
bone influences per cage vertex. `--auto-max-tets 1500` is a hard limit on the
exported cage, separate from the internal construction budget. The repeated
`--auto-required-samples` options intentionally add both validation grids.
The original animation, normal-quality policy, volume/shape floors, dense
selection validation and independent final holdout checks are retained.
`auto-dqs` selects rigid or positive-uniform-scale DQS from the input transforms;
it selected rigid DQS here and never substitutes LBS.

| Skinning | Exported tets in the tested run | Maximum positive influences | Dense selection / fresh holdout |
|---|---:|---:|---|
| LBS | 1,413 | 8 | Passed / passed |
| DQS | 1,422 | 8 | Passed / passed |

Each search is limited to ten attempts and 1,800 seconds. It returns the best
accepted result found within those limits, which can use fewer than 1,500 tets;
these measured results are not a guarantee of globally optimal quality.
The LBS and DQS searches select their own cages, so their results are not a
fixed-cage comparison. Keep each cage with its matching fragments and use the
same skinning family in the skinned DXR or Vulkan viewer.

### Uniform cage

```bat
SkinnedTetCageBuilder.exe input.glb generated/uniform_cage.obj --uniform-cage --cells 12 12 12 --write-clipped-tet-surfaces generated/uniform_fragments.obj --threads 0
```

### Adaptive grid cage

```bat
SkinnedTetCageBuilder.exe input.glb generated/adaptive_cage.obj --adaptive-cage --cells 8 8 8 --levels 3 --write-clipped-tet-surfaces generated/adaptive_fragments.obj --threads 0
```

### One containing tetrahedron

```bat
SkinnedTetCageBuilder.exe input.glb generated/single_cage.obj --single-tet-cage --single-tet-method optimize --write-clipped-tet-surfaces generated/single_fragments.obj --threads 0
```

### SkeletonAdaptive with permissive policies

```bat
SkinnedTetCageBuilder.exe input.glb generated/skeleton_cage.obj --skeleton-preset adaptive --skeleton-control-cells 16 --write-clipped-tet-surfaces generated/skeleton_fragments.obj --threads 0
```

### SkeletonAdaptive with aware guarantees

```bat
SkinnedTetCageBuilder.exe input.glb generated/articulated_cage.obj --skeleton-preset aware --skeleton-control-cells 16 --skeleton-root-cells 4 --skeleton-max-depth 18 --skeleton-max-tets 150000 --skeleton-quality-policy normal --runtime-animation-substeps 4 --threads 4 --write-clipped-tet-surfaces generated/articulated_fragments.obj --write-skeleton-quality generated/articulated_quality.json
```

The aware preset requires distinct bone coverage, joint continuity, face
connectivity and sampled runtime quality; infeasible requirements are reported.

### Articulated builds for affine playback

The aware command above is an affine LBS starting configuration. Its normal
policy checks transport as well as volume/shape floors. The actual sample count
from `--runtime-animation-substeps` depends on the input's authored keys; inspect
the report and qualify independent playback times for your asset. Open the
matching cage and fragments with the [skinned Vulkan](../SkinnedTetCageVulkanRTSample/README.md#run-examples)
or [skinned DXR viewer](../SkinnedTetCageDXRSample/README.md#run-examples).
The input path denotes your own model.

### Dual-quaternion skinning

```bat
SkinnedTetCageBuilder.exe input.glb generated/dqs_cage.obj --skeleton-preset adaptive --skinning-model dual-quaternion --write-clipped-tet-surfaces generated/dqs_fragments.obj --threads 0
```

Rigid DQS requires proper-rigid bone matrices; uniform-scale DQS retains positive isotropic scale. The DXR viewer reads the exported model
and hemisphere metadata from the cage/fragment pair.

### Coarser cage articulation with retained fragment detail

```bat
SkinnedTetCageBuilder.exe input.glb generated/lod_cage.obj --skeleton-preset adaptive --cage-lod major-bones --write-clipped-tet-surfaces generated/lod_fragments.obj --threads 0
```

### CPU Adam on an articulated model with aware guarantees

```bat
SkinnedTetCageBuilder.exe input.glb generated/optimized_cpu_articulated_cage.obj --skeleton-preset aware --skeleton-control-cells 16 --skeleton-root-cells 4 --skeleton-max-depth 18 --skeleton-quality-policy normal --runtime-animation-substeps 4 --optimize-tet-bone-weights --skin-opt-iterations 200 --skin-opt-learning-rate 0.001 --skin-opt-init-noise 0 --skin-opt-batch-frames 4 --skin-opt-batch-fragments 4096 --skin-opt-budget-check-interval 50 --skin-opt-seed 1 --write-clipped-tet-surfaces generated/optimized_cpu_articulated_fragments.obj --write-reconstruction-error generated/optimized_cpu_articulated_error.txt --write-skeleton-quality generated/optimized_cpu_articulated_quality.json --report-reconstruction-error --threads 4
```

This measured CPU recipe keeps the aware construction guarantees and normal
quality policy. It performs 200 Adam updates at learning rate 0.001 without
initialization noise. The returned sparse field is checked every 50 updates;
all four updated checkpoints were accepted on the articulated demonstration workload. The
quality report required no direct-skinning fallback at the 161 sampled poses.
Native GPU playback was not part of this CPU measurement.

### CPU Adam on a uniform scene cage

```bat
SkinnedTetCageBuilder.exe input.glb generated/optimized_cpu_scene_cage.obj --uniform-cage --cells 4 4 4 --runtime-animation-substeps 1 --optimize-tet-bone-weights --skin-opt-iterations 200 --skin-opt-learning-rate 0.002 --skin-opt-init-noise 0 --skin-opt-weight-decay 0 --skin-opt-batch-frames 4 --skin-opt-batch-fragments 4096 --skin-opt-seed 1 --write-clipped-tet-surfaces generated/optimized_cpu_scene_fragments.obj --write-reconstruction-error generated/optimized_cpu_scene_error.txt --report-reconstruction-error --threads 4
```

This measured example uses a deliberately coarse uniform cage for the supplied
scene, fitting all 100 authored pose samples. It uses learning rate 0.002,
no initialization noise and no weight-decay penalty. The full scene geometry
remains included. A finer grid changes the starting cage and needs a new
measurement; the coarse-grid result does not predict a finer-grid improvement.

Both CPU commands run one optimization attempt with no error-budget early stop
and no post-optimizer refinement retries. These features stay off because their
enabling switches are omitted. Construction fitting and mandatory quality repair
can still run. To compare a matching seed without Adam, remove
`--optimize-tet-bone-weights` from the corresponding command and choose different
output filenames.

Illustrative measured CPU workloads are summarized below by construction class.
The figures describe those workloads; the sample counts and improvements for
your `input.glb` must be measured separately:

| Asset and construction | Tets / sampled poses | RMS before / after (% of rest diagonal) | RMS reduction |
|---|---|---|---|
| Articulated workload, aware + normal | 1467 / 161 | 0.310781 / 0.296663 | 4.54% |
| Grid workload, uniform 4 x 4 x 4 | 177 / 100 | 0.657035 / 0.607998 | 7.46% |

These are area-weighted clipped-polygon-vertex reconstruction measurements of
the returned sparse cage over all supplied poses, not minibatch training loss.
Independent no-Adam builds matched the starting errors; rest vertices and tet
indices stayed identical. Maximum distance also decreased in both runs.
Read `intermediate_rms_distance` and `final_rms_distance` in the error report;
the optimizer's clipped-centroid objective is a different measurement.

Neither measured run reached a 0.25% RMS target. Other assets, compiler builds
and settings can behave differently. Four threads were used for these checks;
`--threads 0` selects the available hardware thread count when desired.

The permissive `--skeleton-preset adaptive` run with default fitting can retain
its initial cage even after many Adam updates: updated sparse candidates may
introduce a new sampled quality failure and be rejected. On the articulated
demonstration workload, the default-style 200-update run rejected all four updated
checkpoints and returned unchanged error; lower learning rate and more updates
alone also failed to improve it. Inspect `cpuSparseCheckpointCount` and
`cpuRejectedSparseCheckpointCount` in the quality JSON. The aware recipe above
is the measured improving articulated-workload example; more iterations alone do not
establish improvement.

### GPU Adam with the articulated CPU settings

```bat
SkinnedTetCageBuilder.exe input.glb generated/optimized_gpu_articulated_cage.obj --skeleton-preset aware --skeleton-control-cells 16 --skeleton-root-cells 4 --skeleton-max-depth 18 --skeleton-quality-policy normal --runtime-animation-substeps 4 --gpu-optimize-tet-bone-weights --gpu-opt-updates-per-submit 8 --skin-opt-iterations 200 --skin-opt-learning-rate 0.001 --skin-opt-init-noise 0 --skin-opt-batch-frames 4 --skin-opt-batch-fragments 4096 --skin-opt-budget-check-interval 50 --skin-opt-seed 1 --write-clipped-tet-surfaces generated/optimized_gpu_articulated_fragments.obj --write-reconstruction-error generated/optimized_gpu_articulated_error.txt --write-skeleton-quality generated/optimized_gpu_articulated_quality.json --report-reconstruction-error --threads 4
```

This matches the measured articulated CPU example: aware construction, normal
quality, 161 sampled poses on the supplied asset, 200 updates, learning rate
0.001, zero initialization noise, batches of four frames and 4,096 samples,
seed 1, checkpoint interval 50 and four host threads. Reports and outputs use
separate filenames for comparison.

### GPU Adam with the scene CPU settings

```bat
SkinnedTetCageBuilder.exe input.glb generated/optimized_gpu_scene_cage.obj --uniform-cage --cells 4 4 4 --runtime-animation-substeps 1 --gpu-optimize-tet-bone-weights --gpu-opt-updates-per-submit 8 --skin-opt-iterations 200 --skin-opt-learning-rate 0.002 --skin-opt-init-noise 0 --skin-opt-weight-decay 0 --skin-opt-batch-frames 4 --skin-opt-batch-fragments 4096 --skin-opt-seed 1 --write-clipped-tet-surfaces generated/optimized_gpu_scene_fragments.obj --write-reconstruction-error generated/optimized_gpu_scene_error.txt --report-reconstruction-error --threads 4
```

This matches the measured scene CPU recipe: uniform 4 x 4 x 4, authored poses,
200 updates, learning rate 0.002, zero initialization noise and weight decay,
batches of four frames and 4,096 samples, seed 1 and four host threads.

Both GPU commands make one optimization attempt with no budget early stopping
or post-optimizer refinement retries. Mandatory construction fitting and quality
repair can still run. GPU acceleration is highly experimental: these recipes
copy CPU settings, and their GPU error reduction and performance have not been
measured. GPU floating-point arithmetic, sampling and sparse acceptance can
differ from CPU results. Compare the returned-cage reconstruction reports and
sampled-quality reports; the CPU reductions above are not GPU measurements.

The startup log reports effective batch sizes after frame, sample, shader-work
and memory limits are applied. Smaller matching CPU batches may leave a GPU
underutilized; this is a controlled starting point for comparing error, not a
claim of maximum throughput. The optimizer batches up to eight updates per
submission using reusable GPU inputs and immutable upload slots. With at least
two host threads, CPU checkpoint scoring/repair can overlap later GPU updates.
Repair remains CPU work and can still limit throughput. Optional budget
stopping is described below; if enabled and a checkpoint reaches its target,
that exact sparse field is installed and later lookahead work is discarded.

For a conservative comparison, append `--gpu-opt-updates-per-submit 1 --gpu-opt-no-overlap-checkpoints` on one line. The first control accepts 1..8;
the adapter memory budget may reduce the effective submission size. One host
thread is reserved for submission during overlap; `--threads 1` disables overlap.
The error report distinguishes logical checkpoint iterations from
`optimizer_gpu_updates_submitted` and `optimizer_gpu_lookahead_updates_discarded`.

The GPU commands require a D3D12-enabled builder and a suitable Windows adapter.
Run `SkinnedTetCageBuilder.exe --help` for all controls and defaults.


## DQS with bind scale and automatic original-pose feedback

Three explicit deformation models are supported: LBS (`linear-blend`), rigid
DQS (`dual-quaternion`) and positive-uniform-scale DQS
(`dual-quaternion-uniform-scale`). The last model factors each bone as
`R * s + t`, blends unsigned scale as `sum(w*s)/sum(w)`, rotates the scaled
rest point with the normalized hemisphere-aligned DQ, then adds translation.
Its weight Jacobian includes scale derivatives. Nonuniform scale, shear,
reflection, non-affine and non-finite transforms remain rejected. Rigid DQS
keeps its original strict checks. Switching LBS to DQS changes the blending
model even when the original animation curves are identical.

`--normalize-bind-space` explicitly moves a common static uniform factor into
source rest geometry and bind pivots, and removes bones with no positive source
weights from the API palette. Bone-based surface-exclusion selectors are remapped
to that palette as well, preserving their selected source vertices. It validates every supplied matrix first and
rejects animated scale. Apply it before cage LOD. Original hierarchy evaluation
and animation curves stay unchanged; runtime matrices are compacted and their
linear parts divided by the saved factor afterwards. Non-unit normalization
requires weighted source vertices; static/unweighted rows are rejected before
any input changes because scaling their rest positions would move them.

Normalization preserves posed source positions (up to float rounding), while
scaling the rest diagonal and rest basis. Therefore default percentages of the
rest diagonal, signed-volume ratios and singular-value references change;
do not compare those default reports directly across normalization. Use a common
posed/world-space reference and explicitly convert reports and budgets for an
apples-to-apples experiment. `BuildOptions` budgets are not rescaled automatically.
This change of bind coordinates is separate from choosing DQS instead of LBS.

`--pose-feedback` opts the skeleton builder into bounded automatic pose
selection. The sample validates a uniform time grid plus original authored key
times in every supported node-animation clip. It prioritizes the worst failed
pose per tet, then uses spare pose slots for other already detected failures.
Selected neighborhoods include distinct authored keys before and after the
target; an exact key is not its own neighbor. It rebuilds and checks the complete
field after CPU or native GPU
optimization, including volume, shape, the selected normal-quality policy and
published direct-fallback reasons. It never changes existing keys, transforms,
source rest geometry or source weights. After selecting poses, it first tries
weight repair on the previous fixed skeleton cage with every newly appended
frame. Successful refits retain geometry, source ownership, fragments and the
influence cap; a rejected refit falls back to full construction. CPU Adam and
post-optimizer refinement requests retain fresh construction. Native GPU Adam
still executes on every complete transaction, including a successful refit.
A full rebuild can change the generated cage topology; use a fixed cage for an
algorithm-only repair comparison. Feedback workflow comparisons must also record
which refits/rebuilds were used and the actual selected fitting poses.
Exhausted limits or lack of progress fail
strictly. This flag searches poses within one configuration. Use `--auto-build`
for the bounded configuration search described below.
For a repeatable configuration process, see
[Finding a build configuration](#finding-a-build-configuration).

Defaults are 1,025 validation samples per clip (plus key times), three rebuilds,
128 added construction poses total and 32 per round, with a 65,536-pose
validation-pool limit. Configure these with `--pose-feedback-validation-samples`,
`--pose-feedback-max-rebuilds`, `--pose-feedback-max-added-poses`,
`--pose-feedback-add-per-round` and `--pose-feedback-max-validation-poses`.
The quality JSON records every round and added clip/time. Construction-pose
quality and feedback-pool quality have separate coverage. Passing a finite
pool does not certify all continuous-time motion.

For independent post-fit validation, add `--pose-holdout-samples 2049
--write-pose-quality generated/pose_quality.json`. The adapter removes all
construction and feedback-pool times from this new grid and evaluates the frozen
final CPU/GPU field through the same API validator with zero rebuild/addition
budgets. A failed holdout rejects the build before export. The separate JSON
retains both feedback and holdout coverage, minima and convergence; holdout
failures never feed back into fitting. Use a fresh holdout if an earlier failed
time bank is deliberately promoted to fitting in a subsequent investigation.

Feedback and independent holdout validation also support Uniform/Adaptive grid
cages. `--pose-quality-policy normal`, `--pose-min-volume-ratio 1e-6` and
`--pose-min-shape 1e-8` select explicit strict pose validation while preserving
the requested cage mode. The pose volume/shape floors are transaction validation
controls; they do not retune construction. The complete post-optimizer field,
including all fitting poses, feedback times and the frozen holdout, must meet
the maximum of these floors and the existing constructor floors before export.
Stronger aware or explicit skeleton floors cannot be lowered this way. Use
`--skeleton-runtime-min-volume-ratio` / `--skeleton-runtime-min-shape` when the
construction policy itself should change.
Skeleton-specific
`--skeleton-quality-policy` retains its existing skeleton-selection behavior.
Dense validation is separate from the initial fitting count. Difficult
articulation can need a different initialization followed by selected original
poses, even when final validation is much denser. Preserve all required
validation times and use a fresh holdout if an earlier bank becomes feedback.
See [Finding a build configuration](#finding-a-build-configuration) for the
generic process, diagnostic branches and complete starting command.

Use static bind normalization only for a compatible common bind-unit scale.
For authored animated positive isotropic scale, choose uniform-scale DQS to
retain that scale. Morph targets remain outside the skeletal adapter's scope.
The adapter skips morph-only clips; if no supported node animation remains it
evaluates one default pose. Mixed clips retain their node animation and original
aggregate key times. Skeletal-only results do not qualify morph deformation.
Keep model, input sampling and preprocessing matched for algorithm comparisons.

## Major modes at a glance

| Mode | Use when | Main selector |
|---|---|---|
| Uniform | Detail should be distributed evenly | `--uniform-cage --cells NX NY NZ` |
| Adaptive | Animation error should determine local detail | `--adaptive-cage` |
| SingleTetrahedron | One coarse affine region is sufficient | `--single-tet-cage` |
| SkeletonAdaptive | Construction should follow articulated parts | `--skeleton-preset adaptive` |
| SkeletonAdaptive with aware policies | Bone coverage, joint connections and sampled quality are required | `--skeleton-preset aware` |

## Current defaults

The CLI starts with a uniform 16 x 16 x 16 grid, padding 0.05, topology cleanup
and `lbs-barycentric-average` influence initialization. Adaptive refinement,
compaction, region separation, cage LOD, Adam and post-optimizer retries are
opt-in. The API's general topology default differs from this sample CLI;
set the mode explicitly in integrations. Use `--help` for numeric defaults and
all supported policy/solver controls.

## Workflow order

Load rest geometry and resolve exclusions; sample animation; construct and
optionally refine/separate/compact; initialize or fit weights; perform required
quality checks; optionally run Adam and topology retries; report and export.
Optional stages only run when enabled and compatible with the selected mode.
Missing output directories are created before files are opened.

## Uniform cage mode

A regular grid is culled against the surface. Optional uniform refinement adds
bounded conforming splits before optimization. Increasing grid density changes
the seed cage and can change whether optimization helps.

## Adaptive cage mode

Adaptive grid refinement uses the maximum over frames of area-weighted RMS position error.
Absolute or bounding-box-relative thresholds and tet/depth limits bound the work.
This grid-based mode is distinct from skeleton-driven construction.

<a id="unified-skeleton-selectors-and-presets"></a>
<a id="common-skeleton-engine-contract"></a>

## Skeleton construction policy contract

Both skeleton presets use SkeletonAdaptive. Apply the preset before configuring
`BuildOptions::skeletonAdaptive`; explicit CLI policies override preset defaults.
The aware preset requires surface-supported dominant-bone coverage,
source-continuation collars, face connectivity and sampled runtime acceptance.
The adaptive preset uses more permissive defaults. A successful build verifies
the supplied samples, not every possible animation time.

<a id="adaptive-quality-transport-and-dxr-playback"></a>

## SkeletonAdaptive rest-space construction

The engine builds skeleton-confined control/root lattices, refines conformingly,
and fits/repairs weights while preserving its selected domain and continuity
policies. Quality policies can require safe affine playback or retain explicit
direct-skinning reasons. Tet/depth budgets can prevent a requested quality from
being attainable. Increase detail or adjust policies only after inspecting the
quality report; extra Adam iterations do not guarantee acceptance.

The cage and fragment OBJs carry matching `saq_version`, `saq` and `saf` records.
Nonzero reasons require direct skinning in the skinned DXR viewer. Vulkan and
the hybrid raster/DXR sample use affine-only tet paths and reject such assets.
For affine articulated playback, use the normal-quality example above and retain
its matching original GLB. Complete positive cage weights are also required.

## Rest-space construction inputs

All construction uses source rest positions. Runtime matrices provide motion,
quality and fitting targets; no animation pose is selected as construction
geometry. The single-skin GLB adapter obtains bind joint positions from inverse
bind matrices; the default node hierarchy need not be the bind pose. Skinned
positions retain their authored bind coordinates and use the original joint
matrices. Rigid meshes are baked into those bind coordinates and receive one
positive weight of 1.0. Fixed attachments reuse an ancestor joint; independently
animated or unattached nodes receive appended helper bones. Their node motion,
normals and tangents are preserved. Missing texture images do not block builds.
Singular binding transforms and invalid positive joint references are rejected.
Preserve `skinningBoneCount`, original source-triangle IDs and source attributes
when adapting your own arrays. Helper bones can increase total skeleton size;
rigid vertices still use only one influence each.

Runtime integrations must retain and sample the complete imported matrix table,
including appended helper bones. Existing sample viewers that rebuild matrices
from only the original glTF skin cannot play exports that use those helpers.
Constant rigid attachments can reuse existing joints without adding helpers.
Morph-target deformation is not imported by this adapter. Assets with animated
morph weights produce a warning; sampled cage quality covers skeletal/node
motion only, not the complete deformation of those assets.

## Skeleton-aware rest-space cage

`--skeleton-preset aware` enables the stricter policies in the same engine.
Use skeleton control/root/depth/tet limits for its construction; independent
region separation and free-vertex compaction do not apply to either skeleton
preset. LBS and DQS use their corresponding runtime quality checks. Rigid DQS requires
proper-rigid bone matrices and persisted hemisphere/cancellation metadata.

### Choosing a construction mode for each asset

Skinned assets differ in skeleton layout, joint spacing, geometry, skin weights
and motion. One preset or budget will not suit every model. Uniform and adaptive
grid cages provide geometry-driven alternatives; the skeleton adaptive preset
uses the skeleton with permissive policies. The aware preset additionally
requires bone coverage, joint continuity, connectivity and sampled runtime
quality. These requirements may not all be achievable for a particular asset
within the selected construction and repair budgets.

An asset can therefore produce a usable, zero-fold adaptive cage and still be
rejected by aware mode. Each preset needs its own qualification; an aware
rejection alone does not invalidate an adaptive result. Inspect the reported
reason, select the mode that matches the intended
playback requirements, and validate that result on the intended animation poses.
More construction detail or cage-weight repair can help, but neither guarantees
that aware mode will succeed. The builder retains the selected quality guards.

## Finding a build configuration

Use `--auto-build` to search suitable settings with one generic command. The
search preserves the original animation and requested construction/playback
contract, and accepts only a fully validated field. The following numbered
process also explains how to diagnose failures or control the portfolio manually.

### Automatic configuration

```powershell
SkinnedTetCageBuilder.exe input.glb generated/auto/cage.obj --auto-build --skinning-model lbs --write-clipped-tet-surfaces generated/auto/fragments.obj
```

For DQS, replace `lbs` with `auto-dqs`. This explicitly permits proper-rigid or
positive-uniform-scale DQS, selected by validating the source matrices. Explicit
`dual-quaternion` stays rigid and strict; no search silently substitutes LBS.
The automatic input preparation recognizes a compatible common static bind-unit
scale and uses the existing exact normalization; animated scale is preserved.
The original glTF hierarchy/curves are untouched. Exported binding metadata must
reach the runtime. `--auto-normalize-bind off` forbids that coordinate change.
Quality references and relative error units use the prepared bind coordinates;
retain the existing common-world-space comparison rules when normalizing.

Without an explicit mode, automatic construction uses the aware preset. An
explicit adaptive, Uniform or Adaptive-grid request is retained; aware coverage
or connectivity guarantees are never silently disabled. Skeleton defaults use
control/root 16/4 for aware and 8/2 for adaptive, star sweeps/iterations 2/16 and a
512-iteration constrained final-pass allowance. Explicit work limits are retained.

The deterministic portfolio starts from initial pose banks 129 and 65, a preferred
influence capacity inferred from the input's actual positive unique influences,
and a hard cap of eight. It can try a broader permitted capacity, control-grid
resolutions and padding when a candidate fails. Source motion remains fixed.
The default CLI returns the first fully qualified configuration in this order;
it does not claim minimum possible bone count, best fidelity or global optimality.

Defaults are 12 configuration attempts, 12 feedback rebuilds / 384 additions with
32 additions per round, 32,769 selection samples per clip plus original required
times/authored keys, and a 65,537-sample independent holdout grid. New holdout
times exclude fitting/selection times, with at least half a grid's times for
each animated clip; the grid grows if exclusions require it. Static inputs are
identified explicitly and do not claim independent animation-time coverage.
All fitting/selection/final holdout fields require zero folds, invalid tets and
uncovered fallback reasons, volume>=1e-6, shape>=1e-8 and sigma>=0.001, or stronger
caller floors. Construction/optimizer policy remains separate from final checks.

If a holdout fails, the candidate remains rejected. Within the bounded default
two validation epochs, its times can become selection constraints only after
reserving a new finer disjoint holdout. No failed holdout is relabeled as a pass.
Unsupported input, unexpected errors and backend failures stop the search;
typed construction/structural/feedback failures allow another configuration.

| Control | Meaning |
|---|---|
| `--auto-max-attempts N` | Hard configuration-attempt limit. |
| `--auto-objective first-valid\|influences\|error` | First valid by default; alternatively search for fewer influences or lower measured error. |
| `--auto-error-samples N` | Common scoring poses per clip in error mode; default 125. These are also retained in selection validation. |
| `--auto-max-influences N` | Hard influence cap; it is never silently raised. |
| `--auto-preferred-influences N` | Starting preference; 0 infers actual input influences. |
| `--auto-initial-samples N` | Repeat to replace the initial-bank portfolio. |
| `--auto-control-cells N`, `--auto-padding X` | Repeat to supply bounded geometry portfolios. |
| `--auto-max-tets N` | Hard maximum exported tetrahedra; zero leaves output unlimited. |
| `--auto-search-profile root,mean,maxDist,sweeps,steps,adam` | Repeat to supply coupled refinement/fitting alternatives; distance is in model units. |
| `--auto-search-profile-percent root,mean,maxDistPercent,sweeps,steps,adam` | Same profile with distance as a percentage of the active source diagonal. |
| `--auto-budget-refinements N` | Maximum distance bisections between selection-valid and oversized settings; default four. |
| `--auto-required-samples N` | Add a common validation grid retained across all initializations. |
| `--auto-selection-samples N`, `--auto-holdout-samples N` | Shared selection and initial independent holdout grids. |
| `--auto-validation-epochs N` | Bound recovery with newly reserved holdouts. |
| `--auto-time-limit S` | Cooperative CPU/transaction deadline, including final validation; 0 is unlimited. |
| `--auto-report path` | Complete attempt/selected-configuration JSON. |

The ordinary feedback work/pool-limit flags also constrain automatic feedback.
Use `--pose-feedback-max-validation-poses` to bound the total per-clip/key pool.
Once a selection-valid best-so-far exists, the API reserves the final 20% of
a positive time limit for independent validation. If the first feasible field
arrives later, it goes straight to validation under the same hard deadline.
First-valid mode always validates as soon as a field qualifies.

An initial failed validation starts a measured allowance for attempts that have
never improved their invalid, uncovered or folded-tet counts. The allowance
covers at least a refit plus cold rebuild at the measured initial-field cost,
with a generic share of the search budget as its minimum. Count improvement
removes that automatic time cap. Three consecutive validated feedback rounds without further
meaningful quality improvement can still move to another configuration. Two
short non-improving rounds are allowed so nonlinear repair can recover.
First-valid search tries the preferred/input influence capacity across its
configured initial-pose banks before expanding capacity for the current cage
settings. Error-ranked search interleaves capacities to diversify support sooner;
explicit influence-priority ordering stays capacity-first.

CPU repair and optimizer stages check time at safe boundaries. External/GPU
transactions must finish safely; deadlines never interrupt submitted GPU work.
Expiration before or during final validation rejects the build. A retained
best-so-far can publish only after complete independent validation passes;
search incompleteness remains explicit. A bounded search may find no acceptable
field.

Advanced API callers can set `finalValidationReserveFraction` (default `0.20`),
`maximumStalledFeedbackRounds` (default `3`; `0` disables both automatic progress
stops), and `maximumAttemptSeconds` (default `0`, using measured progress;
a positive value adds an explicit per-attempt time cap). These are fields of
`BuildConfigurationSearchOptions`. The hard overall deadline, influence cap
and all acceptance floors remain unchanged.

The default reports beside the cage are `<stem>_search.json` and
`<stem>_poses.json`. The search report records failed attempts, selected settings,
actual fitting times, selection/holdout coverage, requested/positive influence
counts, backend transaction counts, quality floors and elapsed work. The pose
report contains final feedback and independent holdout minima/counts. Retain the
matching cage/fragment pair, reports and original asset for reproduction.

### Searching for quality within an exported tet budget

```powershell
SkinnedTetCageBuilder.exe input.glb generated/quality/cage.obj --auto-build --skeleton-preset adaptive --skinning-model lbs --auto-objective error --auto-max-tets 1500 --auto-max-attempts 16 --auto-time-limit 3600 --write-clipped-tet-surfaces generated/quality/fragments.obj
```

The API owns this search. With an error objective, a positive output budget and
no explicit profiles, it explores generic alternatives for root resolution,
refinement mean error, scale-relative maximum sample distance and star-fitting
effort, alongside its pose, influence, control-resolution and padding portfolios.
It starts with smaller control resolutions when no control portfolio was supplied.
The builder gives this quality search a default root resolution of four, depth
allowance of eighteen and full-volume working limit of 150,000; explicit caller
limits are retained. The API does not identify models by name or alter animation.

`--auto-max-tets` constrains the actual returned field, including every feedback
rebuild. An oversized completed construction is recorded and rejected before
further feedback, dense validation or error scoring. This is separate from
`--skeleton-max-tets`, which limits internal full-volume construction work and
does not predict the number of exported tets. A bounded distance search can
explore between an accepted coarser setting and an oversized finer setting.
Tet counts need not vary monotonically: each proposal is rebuilt, checked and
ranked independently. Final export still requires the unchanged strict selection
and independent holdout checks. No feasible result within the budget means a
failed build, never an oversized or lower-quality substitute.

Explicit profiles replace the default refinement/fitting portfolio. Their six
fields are root cells, mean error percent, maximum sample distance, star sweeps,
star iterations and Adam iterations. Root and star-iteration zero inherit; negative one
inherits for mean error, distance, sweeps and Adam. Adam zero disables that
optional optimizer; a positive count enables it. Other Adam controls (learning
rate, batches, seed and noise) inherit the normal builder options. GPU requests
retain the native backend and cannot use a profile that disables their optimizer.
For example, `--auto-search-profile-percent 4,0.5,2,8,80,0` explores a two-percent
distance threshold with eight star sweeps and no Adam. This profile changes
refinement/fitting targets; volume, shape and normal-conditioning floors stay fixed.
For maximum fidelity within an allowed influence cap, choose an appropriate
`--auto-preferred-influences`; the default still starts from the input preference.

In the API, use `BuildConfigurationSearchOptions::maximumExportedTets`,
`profiles` (`BuildConfigurationSearchProfile`) and `maximumBudgetRefinements`.
The error objective continues to require a comparable `measureError` callback
over a common original-pose bank. Search reports retain each resolved root,
refinement threshold, fitting/Adam iteration budget, actual tet count and budget
rejection or refinement. Time and attempt limits bound exploration; a returned
best-so-far is not a proof of globally optimal fidelity.

For native D3D12 Adam, append `--gpu-optimize-tet-bone-weights` and explicit
optimizer settings. The complete native transaction executes after every
construction/refit, and its final stored field passes the same checks. A backend
failure cannot trigger silent CPU substitution. Qualify playback in the intended
DXR/Vulkan consumer as well.

The header entry point is `buildTetCageAutomatically(input, options, poses,
search)`. `poses` supplies the original immutable evaluator and clip bounds/key
times. The API generates the grids itself, retains original supplied matrices
as authoritative at their times, isolates candidate frame banks and restores
the prepared entry bank on failure. New static bind preparation may update the
input representation once while preserving posed source points. If normalization
is newly applied inside this call, the original sampler is remapped automatically;
for already-prepared inputs, retain `sampleInOriginalBindSpace` semantics.

External/GPU callbacks receive the source, selected construction options,
strict validation options, clipping offset and previous cage by move. Reuse
`tryRepairPoseFeedbackCage` for weight refits; complete the requested external
optimizer after either route. The default CPU transaction uses the same helpers.
The CLI defaults to `--auto-objective first-valid`: try the preferred/input
influence capacity across initial pose banks and validate the first acceptable
field. Use `--auto-objective influences` to rank valid fields by actual positive
influence counts, or `--auto-objective error` to allow more influences when they
reduce the measured reconstruction error. Search remains bounded by the same
attempt/time limits and hard influence cap; global optimality is not promised.

For example, to prioritize lower error while allowing up to eight influences:

```powershell
SkinnedTetCageBuilder.exe input.glb cage.obj --auto-build --auto-objective error --auto-max-influences 8 --auto-time-limit 3600
```

Error mode compares the API's area-weighted clipped-surface RMS reconstruction
distance as a percentage of the active source bind-space diagonal. Every
candidate uses the same deterministic 125-pose-per-clip scoring bank, independent
of its fitting bank; `--auto-error-samples N` changes that scoring density. The
actual scoring times, metric and each candidate's `errorScore` are retained in
the search JSON. The scoring poses are added to the common selection pool;
dense fold/normal validation and fresh independent holdout requirements remain
unchanged. The score is a search diagnostic: different cage geometries use their
own clipped-surface quadrature, so this is not a fixed-cage paper reproduction
comparison. Lower error is preferred only among fields that pass all quality
requirements. More capacity alone does not guarantee a better field.

Scoring reuses the existing CPU public diagnostic for CPU or native-GPU-built
candidates. It does not replace required GPU construction/optimizer work. Each
diagnostic is synchronous, with controller time checks before and after; a late
score cannot publish without complete independent validation. Building may take
longer in error or influence-ranked modes than in first-valid mode.

Advanced API callers retain `BuildConfigurationObjective::InfluenceCount` or
`MeanError` and can supply their own comparable common-pose measurement/acceptance
callback. Fitting losses on differing pose banks are not used as a common error
score.

### Manual diagnosis and controlled configuration comparisons

### 1. Fix the playback contract and acceptance criteria

Choose LBS, rigid DQS or positive-uniform-scale DQS to match the consuming
application. Keep that model, the supported clip scope, original animation
curves, interpolation and source skin weights fixed throughout the search.
Rigid DQS requires proper-rigid matrices. A common static bind-unit scale may
be handled with `--normalize-bind-space`; animated positive isotropic scale
requires the explicit uniform-scale DQS model. Normalization must preserve
posed source positions and its binding metadata must reach the runtime.
Nonuniform scale, shear or reflection rejected by DQS requires a supported
representation; removing those transforms would change the requested motion.
Morph-target motion is outside this sample's skeletal importer. Do not count
skeletal-only validation as qualification of an asset's full morph animation.

Decide whether aware coverage/connectivity guarantees are required. Keep aware
mode if they are. An adaptive or grid result can be an alternative only when
the application permits that construction contract; it is a separate result.
Set an explicit maximum influence count, tet/memory/work limits and any error
limits before testing. The example below allows eight influences. Use your own
hard cap if it differs; increasing that cap requires an explicit budget decision.

For the dense validity target, require zero folded, invalid and uncovered
fallback tets, volume ratio at least `1e-6`, shape at least `1e-8`, and normal
transport sigma at least `0.001`. Retain any stronger application floors.
Affine-only playback also needs no remaining direct-skinning requirements;
a hybrid consumer must implement each permitted fallback. Valid tets alone do
not establish reconstruction accuracy or good local motion. Check application
mean/peak error, joint regions, stretch and temporal behavior separately.

### 2. Start with an explicit, reproducible CPU candidate

This PowerShell example is a starting candidate, not a promise for every asset.
Replace `input.glb` and put the built executable on `PATH`. Use a fresh output
directory for every trial and preserve its complete command and log.

```powershell
$tcBuild = @(
  'input.glb', 'generated/trial01/cage.obj',
  '--skinning-model', 'linear-blend',
  '--skeleton-preset', 'aware',
  '--skeleton-control-cells', '16',
  '--skeleton-root-cells', '4',
  '--skeleton-max-depth', '18',
  '--skeleton-max-tets', '150000',
  '--skeleton-padding', '0.05',
  '--skeleton-cage-influences', '8',
  '--skeleton-star-sweeps', '2',
  '--skeleton-star-iterations', '16',
  '--skeleton-repair-final-pass-iterations', '512',
  '--runtime-uniform-samples', '129',
  '--pose-feedback',
  '--pose-feedback-validation-samples', '1025',
  '--pose-feedback-max-rebuilds', '4',
  '--pose-feedback-max-added-poses', '128',
  '--pose-feedback-add-per-round', '32',
  '--pose-quality-policy', 'normal',
  '--pose-min-volume-ratio', '1e-6',
  '--pose-min-shape', '1e-8',
  '--pose-holdout-samples', '2049',
  '--write-pose-quality', 'generated/trial01/poses.json',
  '--write-skeleton-quality', 'generated/trial01/quality.json',
  '--write-clipped-tet-surfaces', 'generated/trial01/fragments.obj',
  '--threads', '4'
)
& SkinnedTetCageBuilder.exe @tcBuild
if ($LASTEXITCODE -ne 0) { throw 'Candidate rejected; inspect its log.' }
```

Choose `dual-quaternion` or `dual-quaternion-uniform-scale` instead of
`linear-blend` when that is the fixed playback model. Add
`--normalize-bind-space` only for a compatible bind representation. These are
input/playback choices, not quality-threshold adjustments. The CPU start
isolates construction and feedback; qualify the requested GPU pipeline too
before using it. Larger validation banks cost additional time.

### 3. Diagnose the failing stage before changing settings

| Failure or report | Next bounded experiment |
|---|---|
| Missing geometry/skin buffers, invalid bind data or unsupported DQS transforms | Correct the input adapter/representation while preserving the requested world motion. More repair iterations cannot fix an invalid input contract. |
| Lattice exceeds the tet budget, missing coverage or disconnected joint regions | Check control/root resolution, depth, tet budget and padding. Change one construction setting per trial; preserve required aware policies. |
| Strict construction fails before feedback round 0 | Try a different initial fitting bank, such as 65 instead of 129, with the same dense feedback bank and final floors. Feedback cannot repair a cage that construction never returned. |
| Construction passes but feedback reports failures | Inspect pose additions and fixed-cage refit/rebuild messages. Increase the bounded feedback/repair budget or test another cage configuration. |
| Feedback cannot progress or exhausts its limits | Additional identical retries are not evidence of progress. Try another initialization, cage support/placement or an explicitly permitted influence budget. |
| Independent holdout fails | Reject the candidate. A further investigation needs fresh unseen holdout times if the failed bank is promoted into fitting or selection. |
| Validity passes but error, stretching or wobble is unacceptable | Keep the valid checkpoint and compare fidelity on common poses and source samples; test more detail or guarded optimization. Revalidate the final field. |

`poses.json` records `poseFeedback` and `independentHoldout`, their convergence,
pose counts, rounds, minima and added clip/time pairs. `quality.json` describes
construction-frame quality and repair diagnostics; it is not a holdout report.
A missing report, timeout or nonzero exit is not a pass. Pre-existing files in
an output directory must never be mistaken for the current candidate's output.

### 4. Search a small configuration portfolio with common validation

Write down a finite trial count and time/memory allowance. For example, compare
initial banks 129 and 65 at fixed influence capacity, cage geometry settings,
quality policy and feedback limits before trying a new cage. Both initial
grids are nested in a 1,025-sample uniform feedback grid; retain the original
129 times in validation even when construction starts from 65. A smaller
initialization can lead repair to a different feasible field. It does not
justify a smaller acceptance bank. Preserve authored key times and every
previously required validation time as well.

If initialization does not suffice, test bounded repair final-pass budgets
such as 128 then 512, or feedback limits four rebuilds/128 additions then eight
rebuilds/256 additions, keeping 32 additions per round. Replace existing option
values rather than appending duplicate options. These are work allowances;
they never lower an acceptance floor. Record the actual fitting poses selected
for each candidate. More iterations or poses are not guaranteed to help.

Then test cage construction choices allowed by the playback contract: control
resolution, padding and available depth/tet budgets. For example, padding
`0.05` versus `0.10` changes lattice placement and may change ownership/support.
A finer control lattice can also be infeasible: a complete cube contains
`6 * controlCells^3` tets, so control 32 already needs 196,608 tets before
further refinement. Keep a consistent budget or deliberately record its change.
Use the constructor's actual diagnostic for the final required allocation.
Increasing resolution alone is not a general cure for difficult articulation.

For hard inputs, use denser shared selection grids, for example 8,193 or
32,769 samples plus keys. Size `--pose-feedback-max-validation-poses` for the
actual combined per-clip/key pool; its default is 65,536. Keep comparisons on
the same immutable animation, blending model, initial cage/support and poses
when claiming a repair-algorithm improvement. Configuration searches can change
the generated cage and selected fitting poses: report those gains as workflow
results and record tet count, allocated/positive influences and work cost.

### 5. Trade influence count against error only among acceptable fields

If the application permits more influences, rebuild/refit candidates at each
allowed capacity and rank them by the caller's priorities. Start the preference
at the input model's actual maximum positive unique influences per vertex, then
consider a bounded set within the hard cap. Prefer the lowest count that meets
all quality and error requirements when influence count has highest priority.
This is the lowest eligible count among the tested candidates, not a proof of
the global minimum; keep untried budgets visible when the search is bounded.
When error has highest priority, compare eligible candidates' error and cost.
An invalid field never wins because it uses fewer bones or has lower mean error.

The API's `SkeletonAdaptiveSelectionOptions::preferredInfluenceCount = 0`
infers that input preference. This differs from
`--skeleton-cage-influences 0`, whose construction default is
`max(8, source stride)`. `buildTetCageWithPriorities` searches influence counts
using supplied construction frames; it does not combine the full configuration
portfolio, pose feedback and independent holdout described here. Apply the full
validation contract to its selected field before publication.

Pruning must keep the largest weights and renormalize the retained weights to
sum to one. Pruning a passing cage to fewer influences can reopen folds; it is
not a substitute for a freshly qualified lower-capacity candidate. Compare
error in common world/posed units, especially across bind normalization, and
keep local/temporal checks alongside the mean-error score.

### 6. Freeze the winner and validate fresh poses and the runtime

Select configurations using a common feedback/selection bank. Reserve a
separate holdout for the selected final field, with zero repair or pose-addition
budget. The sample removes fitting and feedback times from the holdout grid;
inspect the reported actual count. For nested grids, 1,025 feedback / 2,049
holdout leaves 1,024 new times; 8,193 / 32,769 leaves 24,576; 32,769 / 65,537
leaves 32,768. Authored keys or other fitting times can remove additional times.
Record adequate disjoint coverage for every intended clip. A finite pass remains
a sampled result, not a continuous-time guarantee.

If a failed holdout is deliberately added to the next investigation's feedback
bank, reserve a larger/new disjoint holdout and record that change. Reusing its
pass/fail result to repeatedly select settings does not make it independent.
The current builder fails a holdout before export; it does not perform that
recovery automatically. Keep old failures visible.

For native D3D12 Adam, add `--gpu-optimize-tet-bone-weights` and explicit optimizer
settings to the chosen configuration, then rerun feedback and fresh validation
on that complete pipeline. Require submitted native GPU updates on every round;
a CPU-only pass does not qualify GPU output. Validate the matching cage/fragment
pair in the intended DXR/Vulkan consumer, retaining DQS references and normalized
binding metadata. Save asset/source hashes, commands, selected settings, clip
scope, pose banks, error/quality reports and backend evidence for reproduction.

### Automatic search scope and limits

Automatic search coordinates the generic process above within explicit limits.
Each candidate must satisfy the same animation, skinning model, structural
requirements and quality floors. It does not edit source motion, prune a passing
field after validation, waive error/normal checks or publish a partial solution.
No feasible field within the bounded portfolio is a reported failure. A qualified
best-so-far result is not proof of an optimal configuration. Reconstruction and
local/temporal fidelity still require the application's acceptance criteria;
finite sampled validity does not certify continuous-time motion.

## Animation samples and cage quality

Skeleton cage-weight repair is enabled by default with `ErrorAwarePolish`.
`--skeleton-repair-mode fold-only` selects the fold-only path. The additional
LBS/DQS constrained pass is opt-in: `--skeleton-repair-final-pass-iterations 128`
sets its iteration budget; zero disables this additional pass. The main repair
uses guarded, stored-weight updates within allowed cut support for LBS and DQS.
The extra pass follows repair and star fitting, retains topology and allowed
bone support, and commits only a
reduction in folded tets after float-weight reevaluation. DQS evaluates the
nonlinear normalized blend and its analytic weight Jacobian; invalid cancellation
trials are rejected. The pass does not run when cage fold repair is disabled.
Extra iterations do not guarantee
that a strict quality policy will accept the result.

With a positive LBS/DQS final-pass budget, the solver can also use a broader
borrowed-joint initializer. Cut confinement and residual repair are part of
that candidate's evaluation. If its final stored field remains invalid, the
solver evaluates a guarded candidate from the same entry weights. Both final
fields must preserve entry-positive volumes and entry-passing runtime quality at
every supplied pose. Eligible fields rank by runtime-invalid tets, folded
tet/pose observations, minimum signed-volume ratio, then surface error. A deeper
existing inversion alone does not disqualify a field with fewer invalid tets.
If neither field is eligible, the entry field is retained. Strict final quality
acceptance is unchanged; a lower remaining invalid count is still a failed build. Only the retained candidate
is published; repair/star counters describe that candidate, and verbose output
records additional trials. A larger repair budget can require more work.

API integrations can call `buildTetCageWithPriorities` to search influence
budgets with explicit hard limits and priorities for folds, influence count
and mean reconstruction error. Its preferred count defaults to the input's
actual positive unique influences per vertex. With `--auto-build`, the CLI
searches capacities using `--auto-preferred-influences`, `--auto-max-influences`
and `--auto-objective`; ordinary CLI builds use one requested capacity.

`--runtime-uniform-samples N` opts into N evenly spaced samples per animation
clip instead of authored-key/subinterval sampling. Zero retains the existing
sampling policy. This bounds smoke-test work; it changes the evaluated pose set
and must be held fixed in before/after repair or CPU/GPU comparisons. It does not
establish validity at unsampled times.

Use the original `input.boneSkinningMatrices` for sampled playback. Upload
cage rest vertices, tet indices and bone influences from the same build result.
The builder repairs cage weights without modifying the animation matrices.
Inspect `BuildResult::skeletonAdaptiveQuality`, `skeletonAdaptiveRepair` and
`skeletonAdaptiveStats` for the final cage quality and repair outcomes.
Generate intermediate matrices with the runtime's actual interpolation and include
them in the build input when construction/weight repair should account for them.
Quality measurements cover the supplied samples only.

<a id="adaptive-cage-lod"></a>

## Skeleton cage LOD

`--cage-lod finger-chain` or `major-bones` maps fine joints to retained ancestors.
It reduces cage articulation without changing original source animation. Fine
detail can still require directly skinned fragments; it is not free affine detail.
The API accepts `skeletonCageBoneRemap` and returns the resolved bone map plus
`tetSkeletonLodDirectRequired`. OBJ `sbr` describes the map; `sld` records direct
requirements. Preserve the original bone namespace and use the skinned DXR
viewer where fallback is needed.

## Cage-weight initialization and CPU optimization

Initialization transfers source influences and propagates them to cage vertices.
`--optimize-tet-bone-weights` fits weights on the fixed cage; it does not move
rest vertices or repair topology. The measured recipes above retain accepted
returned sparse cages. Dense centroid training loss and area-weighted returned-
cage polygon-vertex error are different metrics; compare the same metric and
pose set before and after optimization.

<a id="adaptive-d3d12-optimization"></a>

## D3D12 GPU acceleration

`--gpu-optimize-tet-bone-weights` selects optional GPU Adam;
`--gpu-reconstruction-error` requests GPU diagnostics. Use
`--list-gpu-adapters` and optional `--gpu-adapter` to select a device. Construction,
clipping, quality repair, file I/O and much checkpoint scoring remain CPU work.
GPU-local buffers use DEFAULT heaps; UPLOAD resources stage data and READBACK
resources return results. Batch/submission limits reflect memory and shader-work
budgets. Matching CPU settings do not imply equal results or a speedup.

For engine integration, `SkinnedTetCageAPI::external` supplies portable mesh,
sample and DQS-cache preparation, priority batching and validated sparse
checkpoints. Public D3D12 packers accept these opaque handles directly. The
bundled `GpuAssistD3D12` adapter uses this interface and owns device/queue work.
An `AdaptiveGpuOptimizationSession` borrows its input, seed and options; keep
them alive and unchanged until the single final install, and do not retain its
borrowed mesh/DQS views afterward. The same repair and quality guards apply.

<a id="shared-bounding-box-relative-reconstruction-error"></a>
<a id="adaptive-post-optimizer-refinement-retries"></a>
<a id="adaptive-cpu-adam-and-stopping"></a>

## Error budgets, stopping and retries

`--reconstruction-rms-error-percent` and related error limits use the active
source rest bounding-box diagonal, excluding unused/excluded vertices and cage
padding. They measure returned-cage error across supplied poses, not training loss.

`--skin-opt-stop-on-error-budgets` opts into checkpoint stopping;
`--skin-opt-budget-check-interval` sets its cadence. A compliant seed can stop
with zero updates. A cap miss does not establish budget compliance. Skeleton
checkpoints also enforce selected sampled-quality policies and can reject a
changed candidate, retaining an earlier accepted field.

`--post-opt-refinement-retries N` separately enables bounded topology refinement
and re-optimization for eligible Uniform/Adaptive and skeleton modes. It is off
by default and unavailable for SingleTetrahedron. Mandatory construction/weight
repair is not an optimizer retry. The primary Adam commands above leave early
stopping and retries off to make comparison straightforward. See `--help` and
`BuildOptions::optimization` / `postOptimizerRefinement` for the full controls.

## Single-tetrahedron mode

A sphere-, PCA- or optimized containing tet provides one affine approximation.
It bypasses grid refinement and cannot use region separation, compaction or
post-optimizer topology retries. Complex independent motion may remain inaccurate.

## Deformation-region separation for close limbs

`--separate-deforming-regions` splits ordinary grid cages around nearby surface
sheets with incompatible motion. Continuing source surfaces impose hard link
constraints; intentional cage copies must remain separate. Preserve ownership
and split metadata and never weld cage vertices by position. Skeleton presets
use their own domain/cut policies instead of this independent pass.

## Safe free-vertex compaction

Ordinary eligible rest-space cages can move free vertices to tighten the cage.
Containment, clipping, volume and shape checks reject unsafe moves. It does not
apply to skeleton presets or SingleTetrahedron. Different compaction settings
change the starting geometry and need fresh error/quality measurements.

## Surface exclusion and seam bindings

Caller-selected source triangles/vertices can remain outside the tet-owned
surface. The API returns exclusion maps and border bindings so the application
can animate that patch directly while joining it to the tet surface. Original
triangle IDs remain in the original source domain; do not renumber provenance
when excluding a subset.

## Outputs and renderer handoff

| Output | Purpose |
|---|---|
| Cage OBJ | Rest vertices, tet connectivity, influences and runtime metadata |
| `--write-clipped-tet-surfaces` | Combined per-tet fragments; one mini-mesh group per tet |
| `--write-reconstruction-error` | Error metrics and optimizer outcome |
| `--write-skeleton-quality` | Detailed sampled skeleton quality/acceptance report |

Keep cage, fragments and original GLB from the same build. Preserve source
material/triangle provenance, UVs, normals/tangents, variable influence rows,
quality and LOD metadata. DQS also needs `skm`, `dqmin` and complete `dqr` reference
bones. Sample file records are adapters, not requirements of the public API.
The [skinned DXR guide](../SkinnedTetCageDXRSample/README.md) explains hybrid playback;
[skinned Vulkan](../SkinnedTetCageVulkanRTSample/README.md) explains affine input limits.

## Optional original-triangle barycentrics

The API can optionally return per-clipped-vertex 2D coordinates in the original
source triangle, independently of OMM. See the
[API correspondence contract](../include/ARCHITECTURE.md#optional-source-correspondence-and-omms).
Sample OBJ export has no CLI switch for this payload.

## Controlled comparisons with exact poses and influence limits

The construction binding limit and the final repair capacity can be set
independently. `--skeleton-initial-cage-influences 8
--skeleton-cage-influences 12` starts freshly bound vertices with at most eight
positive weights while permitting repair to use twelve. Both limits count
bones, independently of `--skeleton-binding-neighbors 8`, which counts source
points. Initial pruning sorts by weight, keeps the largest weights and
renormalizes them to one; storage is padded to the final capacity. An initial
limit of zero preserves the existing coupled behavior. A positive initial
limit must not exceed the final capacity or an automatic search's hard cap.
Automatic search never tries a capacity below that explicit initial limit.

`--write-runtime-pose-bank poses.txt` writes the loaded original-bind-space
matrix bank before bind preparation. `--runtime-pose-bank poses.txt` imports
that exact bank. Matrices round-trip as float values, with double pose times
and clip metadata. The importer requires identical bone names, parents and
palette order, and rejects malformed/nonfinite data transactionally. An
imported bank replaces fitting poses; it cannot be combined with `--auto-build`,
`--pose-feedback` or positive `--runtime-uniform-samples`. Independent
read-only holdout validation remains available. Do not overwrite source assets
when choosing output paths.

The version-one text format begins with `TetCagePoseBank 1`, then
`frames N bones B`, B rows `bone index parent "name"`, followed by N frames.
Each frame has `frame index clipIndex timeSeconds "clipName"` and B rows
`matrix boneIndex` followed by sixteen column-major float coefficients. The
file ends with `end`. API callers already supply exact matrices through
`BuildInput::boneSkinningMatrices`; pose-bank I/O belongs to the sample.

The sample exposes these existing API continuation settings:

| CLI option | `skeletonAdaptive.penaltyContinuation` member | Default |
| --- | --- | --- |
| `--skeleton-penalty-levels` | `levels` | 0 |
| `--skeleton-penalty-sweeps` | `sweepsPerLevel` | 8 |
| `--skeleton-penalty-iterations` | `iterationsPerCorner` | 100 |
| `--skeleton-penalty-initial-weight` | `initialWeight` | 1 |
| `--skeleton-penalty-area-floor` | `areaFloorFraction` | 0.03 |
| `--skeleton-penalty-normal-weight` | `normalConditioningWeight` | 0 |
| `--skeleton-penalty-normal-target` | `normalTargetMultiplier` | 2 |
| `--skeleton-penalty-retain-checkpoint` | `retainFeasibleCheckpoint` | on |

For a repair-only comparison, freeze one cage, its initial weights, exact
fitting matrices, initial/final influence limits, support policy and solver
budgets. Rebuilding each method independently can change topology even with
matching numerical settings. The API's existing
`repairSkeletonAwareRuntimeValidity(input, options, result)` accepts a retained
adaptive result and repairs weights without changing its geometry. The CLI
does not import an arbitrary cage as an adaptive result. The maintainer
`tools/paper-lbs-comparison` adapter demonstrates the fixed-cage experiment
against an external research implementation.

Keep strict volume, shape and normal floors identical and record rejected
results. Run a fresh dense bank after fitting, with no feedback into either
solve; a sparse success does not imply dense or continuous-time success.

## Experimental automatic repair support

The API can compare protected repair with repair that may borrow neighbouring
joints across binding cuts. Select the policy with
`--skeleton-repair-support protected|cross-domain|automatic`. The default
remains `Protected`. Cross-domain
permission changes weight support, not rest geometry or surface ownership.
Every candidate retains the same hard cage-influence limit.
The CLI owns an original-animation evaluator for automatic support selection,
using `--pose-feedback-validation-samples` (default 1,025 plus authored keys).
This is a selection bank, not additional fitting poses or an independent
holdout, including when an exact fitting bank is imported.

```cpp
auto poses = SampleIO::makePoseFeedbackInput(assetPath, 1025);
auto input = SampleIO::makeBuildInput(model);
input.repairSelectionPoses = &poses; // caller-owned, alive throughout this call
options.optimization.enabled = false; // qualification currently covers CPU cage repair
options.skeletonAdaptive.repairSupport =
    SkinnedTetCageAPI::SkeletonRepairSupportPolicy::Automatic;
auto cage = SkinnedTetCageAPI::buildTetCage(input, options);
const auto& selection = cage.skeletonAdaptiveStats.repairSelection;
```

`PoseFeedbackInput` is the existing format-neutral evaluator contract; the
`SampleIO` calls above are adapter conveniences. The adapter generates original
uniform animation times and authored keys; users do not need to pick poses.
Automatic selection requires a nonempty pool of at most 65,536 poses, including
times beyond weight fitting. It streams identical sampled matrices through both
completed candidates, without appending them to the fitting input or altering
animation. Fitting poses are checked too. Caller-owned evaluators must remain
alive for the synchronous build/repair, and the original-bind-space flag is
honoured. Keep additional reserved poses for independent validation.

Cross-domain repair is eligible only if it preserves every protected passing
runtime-quality/normal observation, positive volume and per-tet fold severity.
Eligible fields are ranked by invalid tets, folded tets, invalid/folded
observations, then fitting surface error. Ties retain protected support.
LBS selection checks both float playback arithmetic and existing double
diagnostics; DQS retains its original reference bones and normalized model.
Strict policy failures on the selection pool reject the build, even if fitting
alone passed. `repairSelection` records both candidates' counts, actual positive
influences, selected support and the sampled-matrix fingerprint. This is sampled
validation, not a continuous-time guarantee. Explicit `CrossDomain` runs only
that control; `Protected` retains the existing path and does not sample this pool.

Both complete solves reuse the builder's immutable source data. Additional
selection scratch scales with cage vertices/tets, not all validation poses.
Automatic selection can cost two repairs. Measurements currently cover CPU cage
repair with Adam disabled. Optimizer-pipeline and viewer qualification of this
new policy remain outstanding; existing smoke defaults
and packaged developer archives have not been changed by this prototype.

## Experimental penalty continuation

This prototype adds a continuation candidate before the existing skeleton
repair. It is disabled by default; `--skeleton-penalty-levels 9` enables it:

```cpp
SkinnedTetCageAPI::BuildOptions options;
SkinnedTetCageAPI::applySkeletonConstructionPreset(options,
    SkinnedTetCageAPI::SkeletonConstructionPreset::Aware);
options.skeletonAdaptive.penaltyContinuation.levels = 9;
// Keep the desired quality policy, pose bank and cageInfluenceCount unchanged.
const auto result = SkinnedTetCageAPI::buildTetCage(input, options);
const auto& comparison = result.skeletonAdaptiveStats.penaltyContinuation;
```

Use `LinearBlendMatrices`, `DualQuaternionRigid` or
`DualQuaternionUniformScale` consistently for construction, error and runtime
evaluation. Existing DQS rigidity/scale validation remains strict. Apply the
skeleton preset before selecting the skinning model and continuation options.
Rigid DQS still rejects non-rigid matrices; the existing explicit static bind
normalization and uniform-scale model address their documented input cases.
`levels = 0` preserves current repair. With a positive level count and active
fold repair, the API runs current repair and continuation plus current repair
from exactly the same arriving field. It compares both routes before applying
the original strict quality rejection. A candidate may be retained only if it
preserves every baseline-positive pose, passing runtime-quality observation and
passing normal-quality observation. Remaining fold counts and worst inverted
ratios cannot worsen. Among eligible fields, invalid/folded tet counts precede
true area-weighted L1 mean position error. Otherwise the exact current field and
diagnostics are restored. Even a lower error with zero folds may be rejected
because normal transport regressed.

`retainFeasibleCheckpoint` defaults to `true`. After continuation, the API checks
every supplied pose and saves the stored field only if all tets pass volume,
shape and normal checks. If subsequent cleanup loses those checks or increases
true mean error, that complete checkpoint and its diagnostics are restored.
This prevents later repair from discarding conditioning already achieved by
continuation. It does not bypass the final strict checks. Set this flag to
`false` with `normalConditioningWeight = 0` to reproduce the previous volume-only
prototype for a matched comparison.

An optional signed weak-stretch penalty is enabled with
`normalConditioningWeight = 1` (default `0`). It reuses the quality validator's
one-sided Jacobi SVD. Fixed-corner proposals penalize deficient singular
directions, with the weakest mode signed negative for inverted tets so the
penalty permits unfolding. The target is `normalTargetMultiplier` (default `2`)
times the existing normal floor. This is a soft proposal target, not a changed
quality threshold or guaranteed final margin. Actual acceptance evaluates the
stored field's true singular values and L1 error. The existing influence cap,
pruning, ownership and quality guards remain active.

Fidelity selection uses mean position error. Maximum position error can rise,
and minimum singular-value margin can fall while remaining above the unchanged
normal threshold. Inspect `finalMaximumDistance` and the quality diagnostics
when evaluating those tradeoffs; this prototype does not impose a new peak-error
non-regression requirement.

The experimental settings are eight `sweepsPerLevel`, 100
`iterationsPerCorner`, `initialWeight = 1` and `areaFloorFraction = 0.03`.
Penalty weight increases fourfold at each level; the target volume margin is
the existing `foldRepairVolumeMargin`. The solver uses clipped surface areas,
a simplex projection and backtracking; actual acceptance evaluates pruned,
renormalized stored weights at the existing capacity. No 12-bone cap is imposed.
LBS uses affine fixed-corner position/volume models. DQS rebuilds the existing
exact weight Jacobians at each corner update, including uniform-scale
derivatives and a fixed hemisphere anchor. A local Gauss-Newton/FISTA model
proposes weights; acceptance reevaluates actual nonlinear DQS after float
pruning, with up to eight bounded line-search trials. DQS is not treated as an affine or
globally convex weight problem. No reference-bone changes are permitted, even
if the anchor's weight is pruned to zero. `dqsLinearizations` reports model work.
See [API architecture](../include/ARCHITECTURE.md#experimental-penalty-continuation)
for normalization and the distinction between its quadratic proposal surrogate
and true L1 acceptance objective.

`comparison.retained` identifies the returned route; `eligible`, raw baseline /
trial counts, errors, timings and `rejectionReasons` explain the decision.
`feasibleCheckpointAvailable` / `feasibleCheckpointRetained` identify the saved
stage; `cleanupInvalid`, `cleanupNonNormal`, `cleanupMeanError` and
`firstCleanupInvalidTet/Pose` describe the discarded cleanup when one exists.
Baseline/trial maximum errors and first invalid tet/pose diagnostics distinguish
mean-error gains from peak-error or conditioning tradeoffs. Cleanup counters are
meaningful only when a feasible checkpoint was available. When a checkpoint is
returned, repair/star metadata describes that field, while route timing includes
the cleanup work that was evaluated and discarded.
Reason bits are 1: new fold, 2: loss of passing runtime quality, 4: loss of passing
normal quality, 8: worsened unresolved folds. The serial CPU prototype runs two
repair routes and can be substantially slower. Existing exploratory/guarded
attempts each rerun continuation; stage counters describe the selected internal
attempt, while route timings include both attempts. It changes weights only: no pose
selection, animation edits, topology changes, weaker quality floors or new
runtime format. Rigid/scaled DQS outputs retain their existing model/bind tags
and per-vertex reference bones. Subsequent Adam/feedback remain separate operations. It has not
been qualified as a new default or as continuous-time animation certification.

## Implementation reference

The [PDF guide](SkinnedTetCageBuilder_User_Guide.pdf) includes these launch instructions plus
[architecture and algorithms](ARCHITECTURE.md): data ownership, processing
stages, numerical methods and runtime limitations.

Keep the complete six-header API include directory when copying this sample.
Continue including `TetCageAPI.h`; existing feature/backend switches select the
keyframe or skinned workflow and optional GPU/OMM companions automatically.

## Build requirements

The supplied Visual Studio project uses `v145` (Visual Studio 2026 with C++ tools).
CMake also supports VS2022 with `vs2022-d3d12-dxr` (CMake 3.21+)
and VS2026 with `vs2026-d3d12-dxr` (CMake 4.2+). See the
[CMake guide](../BUILDING_WITH_CMAKE.md#presets) for configuration and runtime dependencies.

## Clipped vertex sharing

Clipping reuses exact complete vertex payloads inside each tet, preserving all
attribute and bone-weight seams and triangle provenance. Per-vertex source-relative
barycentric output retains triangle domains. Vertex counts and local indices may
change while every triangle corner remains identical; always use exported indices.

## License

zlib License (`SPDX-License-Identifier: Zlib`); see [LICENSE.txt](../LICENSE.txt).
