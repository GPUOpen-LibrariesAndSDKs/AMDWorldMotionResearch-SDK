---
name: tet-cage-engine-integrator
description: Integrate the combined header-only TetCageAPI into C++ game-engine asset pipelines and renderers. Use when ChatGPT must inspect, design, implement, review, or debug static/keyframe or skeletal tet-cage building; map engine mesh, animation, skinning, exclusion, OMM, D3D12, or Vulkan data to the API; consume cages and clipped mini-meshes; adapt techniques from the bundled builder and rendering samples such as affine instance construction, selective direct skinning, mixed-mode seam snapping, current/previous pose history, normal handling, and TAA motion vectors; update VS2022/VS2026 or CMake projects; or package a clean developer-source tree.
---
<!--
Copyright (c) 2026 Advanced Micro Devices, Inc.
SPDX-License-Identifier: Zlib
-->

# Tet Cage Engine Integrator

Treat the current `TetCageAPI.h` supplied with the project as the source of truth. Build an engine-facing adapter around its public records and functions; do not duplicate its cage algorithms or call `detail` namespaces.

Use the project `README.md` as the task-oriented public overview. Use
[api-surface.md](references/api-surface.md) for exact public names and
[hybrid-rendering.md](references/hybrid-rendering.md) for the canonical
mixed-mode border contract. These references are bundled with the skill and
remain available in the clean developer archive. Do not derive current
behavior from dated status or evidence records.

This skill is self-contained in the clean developer-source tree. Use only:

- this `SKILL.md` and its bundled `references/`;
- the public header, build files, sample source, sample READMEs, and PDF guides
  shipped beside the skill; and
- an engine project, assets, or native toolchain explicitly supplied by the
  user.

Do not require a companion archive or development-only evidence. Their absence is normal and must not block
API integration, sample adaptation, or developer-source packaging.

## Intake

1. Locate the current `TetCageAPI.h`, engine project, build files, relevant sample projects, and representative asset path.
2. Determine the required workflow:
   - static mesh;
   - matching-topology keyframes;
   - skeletal animation;
   - excluded caller-animated patch;
   - DXR affine/direct hybrid rendering;
   - Vulkan rendering or porting, including the two separate samples' current
     Win32 platform, device-local scene buffers, cage-deformation compute,
     static reference-local per-tet BLASes, animated affine TLAS, and minimal
     primary-ray path with inverse-transpose affine normals, immutable
     per-triangle material provenance, sampled base-color textures, and
     alpha/sidedness any-hit policy;
     both samples are deliberately affine-only; `TetCageVulkanRTSample`
     demonstrates matching-topology GPU keyframe interpolation, while
     `SkinnedTetCageVulkanRTSample` demonstrates LBS/DQS cage compute and
     sampled base-color materials. Neither has a reconstruction-error slider,
     direct fragment skinning, or dynamic
     mini-BLAS path;
   - sample-derived rendering techniques such as motion vectors, BLAS/TLAS layout, selective skinning, seam snapping, and normal handling;
   - optional OMM processing;
   - optional D3D12 builder acceleration.
3. Confirm only genuinely missing decisions. Infer data layouts, ownership, current API names, and sample conventions from source before asking.
4. For an uploaded developer archive, work from a copied/extracted tree and
   return a complete updated developer archive, not isolated patches. Do not
   search for a separate companion package.

Read [api-surface.md](references/api-surface.md) before writing adapters. Read only the workflow references relevant to the task:

- [static-keyframe.md](references/static-keyframe.md)
- [skinned.md](references/skinned.md)
- [hybrid-rendering.md](references/hybrid-rendering.md)
- [sample-techniques.md](references/sample-techniques.md)
- [omm-and-d3d12.md](references/omm-and-d3d12.md)
- [cmake.md](references/cmake.md)
- [integration-contracts.md](references/integration-contracts.md)

## Integration architecture

Prefer a compiled adapter with a small engine-facing header and one private translation unit that includes the large API header:

```text
EngineTetCage.h      small stable engine interface
EngineTetCage.cpp    feature macros + #include "TetCageAPI.h"
```

Define a consistent feature set before the include. With no feature macro, the header exposes only the static/keyframe module; define skinned and OMM support explicitly. Never compile different feature macro values in translation units of one binary.

```cpp
#define TETCAGEAPI_ENABLE_STATIC_KEYFRAME
#define TETCAGEAPI_ENABLE_SKINNED
// #define TETCAGEAPI_ENABLE_OMM
// #define D3D12_GPU_SUPPORT
#include "TetCageAPI.h"
```

Keep one physical `TetCageAPI.h` in a shared include directory. Point all projects to it; do not copy it into project-local folders.

For CMake integrations, prefer the exported workflow targets instead of manually repeating feature macros. Read [cmake.md](references/cmake.md) before modifying CMake build files.

Catch `std::runtime_error` and `std::bad_alloc` at the adapter boundary and translate them to the engine's error/logging model. Keep API calls synchronous unless the adapter explicitly schedules the whole call on an engine worker.

## Build-system integration

Use the project targets when they are available:

```cmake
TetCage::Static
TetCage::Skinned
TetCage::StaticOmm
TetCage::SkinnedOmm
TetCage::All
TetCage::AllOmm
TetCage::BuilderD3D12   # Windows only; combine with a workflow target
```

Support both consumption modes:

```cmake
add_subdirectory(path/to/TetCageAPI)
# or
find_package(TetCageAPI CONFIG REQUIRED)
```

Do not attach static and skinned workflow targets with conflicting feature expectations to translation units that include different copies or configurations of the header. Keep sample targets off by default when the project is embedded through `add_subdirectory(...)`. Preserve Windows-only gating for D3D12, DXR, and both Vulkan samples. Missing Vulkan SDK discovery must skip only the Vulkan targets. Deploy the DXC runtime only for DXR applications.

## Data mapping rules

- Preserve source position and triangle index domains exactly while building inputs.
- Map the engine's requested starting density to `InitialGridOptions` explicitly:
  `cellsX/Y/Z` are exact source-space counts across the padded active-source
  AABB, and `paddingFraction` is a per-side fraction of its diagonal.
- For single-tet assets that need a ground/support face, map the request to
  `constrainBaseFaceToMinimumYPlane`. Place three base vertices at the active
  source minimum Y, one apex above, and source containment after optional shrink.
- Require three indices per triangle and finite geometry before invoking the API.
- Convert matrix layout explicitly; do not guess row/column-major or multiplication order.
- Keep source skinning fixed-stride where required by `BuildInput` and normalize positive weights.
- Carry normals, tangents, UVs, colors, and custom channels through public attribute streams.
- Treat returned vectors as owned output; treat OMM views and D3D12 pointers as caller-owned.
- Flatten per-tet mini-meshes into engine buffers only after preserving their tet ranges and source-triangle metadata.
- Serialize an asset version, source/settings hashes, feature flags, and builder/header version in cooked data.

## Use sample-derived techniques

Read [sample-techniques.md](references/sample-techniques.md) whenever the request mentions sample behavior, DXR, motion vectors, TAA, current/previous history, BLAS/TLAS construction, affine transforms, directly skinned mini-meshes, border snapping, or normal transforms.

1. Inspect the current sample source files named in that reference. Treat the source as authoritative and the reference as a navigation guide.
2. Separate the reusable invariant from sample scaffolding. Reuse the mathematics, ownership rule, resource ordering, and correspondence model; do not make OBJ/glTF records, root-signature layouts, descriptor indices, window code, or debug colors part of the engine API.
3. Preserve coordinate spaces and temporal ordering exactly. State where each point lives, which pose it belongs to, which camera projects it, and which sign/units the temporal consumer expects.
4. Use one predicate for direct/affine selection across skinning, BLAS updates, TLAS instance selection, shading, and motion reconstruction.
5. Update current and previous geometry with the same seam constraints before computing motion.
6. Adapt the sample to the engine's camera and TAA contract explicitly. Do not silently reverse motion-vector sign or switch between normalized UV, pixel, NDC, and world-space units.
7. Report when the project lacks the sample source needed to establish an exact implementation detail.

The Vulkan sample is an intentional exception to the DXR hybrid-selection
rules below. Keep every fragment on its immutable affine BLAS and animate only
its TLAS instance transform. Do not add the DXR reconstruction-error slider,
direct-fragment dispatch, mixed-mode seam snapping, or dynamic BLAS updates to
that sample unless the user explicitly changes this design decision.
For each Vulkan executable, this sample is deliberately affine-only; the rule
applies equally to the matching-topology and skinned cage producers.
Keep material/image data immutable during animation. Preserve clipped `fm`
provenance, explicit UV0, and the 63-authored-color/normal-view limit. Load
external PNG/JPEG, GLB buffer-view images and base64 image data URIs. Decode
base color as sRGB and normal maps as linear. Preserve mip generation and
matching primary-ray-footprint LOD for MASK alpha and closest-hit color.
Use the affine tangent/normal contract for tangent-space normal maps, including
geometric UV-frame fallback. Keep directional hard shadows enabled by default;
`--shadows off` permits hardware with recursion depth one. Preserve the separate
shadow miss/any-hit path and its material acceptance. See
[sample-techniques.md](references/sample-techniques.md) for renderer details and
[the Vulkan guide](../../SkinnedTetCageVulkanRTSample/README.md) for input limits.

## Workflow selection

### Static and keyframe

Use `TetCageAPI::buildCage(...)`. Enable bindings only for matching-topology keyframes. Preserve this order:

```text
resolve active surface -> build grid -> cull empty tets
-> optional initial compaction -> initial bindings
-> optional refineCageForKeyframes split/rebind loop -> final clipping
```

When motion-aware separation is requested, defer compaction until after adaptive
refinement and separation, then build the final region-restricted bindings.

Configure the starting grid through `CageBuildOptions::initialGrid`; treat
`cellsX/Y/Z` as exact total counts across the padded active-source AABB.

Use `refineCageForKeyframes(...)` for the adaptive keyframe loop instead of
reimplementing error aggregation, selection or rebinding in an adapter. Supply
later meshes through `KeyframeMeshSequence` and limits through
`AdaptiveKeyframeRefinementOptions`; frame zero is excluded from that sequence.
The function handles one-to-four splits, binding rebuilds, metadata preservation,
pass statistics and stopping. Borrowed frames need survive only until the next
frame request. Read [static-keyframe.md](references/static-keyframe.md#adaptive-keyframe-topology)
for exact defaults, stop/error semantics and compaction order.

After any application-owned topology change, call `buildBindingsForCage(...)`
before evaluating more keyframes. Do not compact after final bindings without rebuilding them.

### Skinned

Use `SkinnedTetCageAPI::BuildInput`, grouped `BuildOptions`, and `buildTetCage(...)`. Adaptive refinement uses direct animated source-versus-cage reconstruction error, not stretch/bend proxies. Configure by concern:

```cpp
options.topology
options.refinement
options.cleanup
options.deformationRegionSeparation
options.compaction
options.skinning
options.skeletonAdaptive // common engine for both skeleton presets
options.optimization
options.diagnostics
options.opacityMicromaps // only with TETCAGEAPI_ENABLE_OMM
options.execution
```

For bounded automatic configuration, use `buildTetCageAutomatically` with the
original animation sampler and explicit construction/playback contract. The API
owns configuration attempts, feedback and fresh final holdouts; GPU integration
supplies a complete transaction callback. The sample exposes `--auto-build`.
For quality within an exported tet limit, set `maximumExportedTets` and the
`MeanError` objective with a common-pose error callback. Generic refinement/fitting
profiles, optional caller profiles and bounded budget refinement live in the API;
the CLI exposes `--auto-max-tets` and `--auto-search-profile[-percent]`.
See [automatic configuration](references/skinned.md#automatic-configuration)
and the current builder guide for limits, failure routing and reporting.

The builder sample CLIs default to uniform topology and leave adaptive splitting, optimization, and compaction off. Treat those stages as explicit integration decisions rather than assuming sample startup enables them.

When disconnected articulated parts are close in the rest pose, enable
`options.deformationRegionSeparation` explicitly and supply animation matrices.
Keep the pass after ordinary refinement/cleanup and before compaction, skin
initialization, optimization, diagnostics, and clipping. Preserve its region
ownership during any custom binding or initializer fallback.

The classifier integrates moments over the exact source polygons clipped to
each tet and determines whether a disconnected patch pair can share one rigid
transform at every retained pose. It is invariant to common translation and
rotation. Bone-weight overlap is supporting evidence on the skinned path, not
a rest-only separator. Before the final vertex-star partition, treat a shared
face as hard MUST-LINK when its incident tets carry the same or source-adjacent
surface continuation, or when mixed/empty ownership leaves the face ambiguous.
Collapse transitive MUST-LINK groups before coloring the group-level cannot-
link graph. Keep a cannot-link inside one MUST-LINK group unresolved rather
than opening a visible source face. This still separates proven source-
disjoint face-, edge-, and point-only contacts.

Do not re-weld coincident copies by position. For augmented clipping, store one
local, non-transitive domain per tet: exact positive-area ownership plus exact
ownership from current full-index-shared face neighbors only. Global region
labels are diagnostics, not clipping domains. Preserve split-root lineage,
explicit cut faces, and both exact/local per-tet CSR through compaction and
serialization. An external skinned optimizer should expand `BuildResult`
per-vertex ownership through
`expandVertexRegionSourceVertexDomains(...)` before rebuilding an initializer.

Treat sampled-pose coverage, connected source bridges, ignored sub-threshold
patches, and unresolved mixed tets as explicit limitations. A nonzero
`finalMixedTetCount` is a quality warning, not an implicit region assignment.

Uniform and adaptive modes use `options.topology.initialGrid` with the same
exact-count and padding semantics as the static/keyframe workflow.

Use only the grouped option fields documented by the current header.

For skeleton-driven construction, apply an adaptive or aware preset and
configure `skeletonAdaptive`. Supply rest geometry, hierarchy and sampled runtime
matrices. Use LBS, strict proper-rigid DQS, or explicit positive-uniform-scale DQS. The aware preset adds explicit
coverage, source-continuation collars, connectivity and runtime acceptance.
SkeletonAdaptive does not support free-vertex compaction.

### Excluded caller-owned patch

Fully animate only the excluded patch and any intentional narrow transition ring. Keep the rest tet-owned. Permanently subdivide ownership-boundary source edges using `boundaryTetSegments`; constrain only the patch side with `evaluateTetPointBinding(...)` and `evaluateTetBarycentricPoint(...)`. Apply identical current/previous rules for motion vectors.

### Renderer handoff

Preserve one render owner per source triangle. For DXR hybrid rendering:

- affine tet: static affine-reference-local BLAS plus current tet instance
  transform built from rest geometry;
- adaptive direct path: preserve paired sampled reason tables and route marked
  mini-meshes through direct BLASes at every slider amount. Preserve variable
  source/cage influence capacities and explicit static rows in DXR; consult
  [skinned.md](references/skinned.md);
- optional direct path: at a positive slider amount, selectively skin tets whose `te`
  exceeds the threshold and, when explicitly enabled, tets selected by the
  mirrored animated-quality fallback; update only that CPU-selected subset;
- copied-surface defense: geometrically classify copied faces with source-
  triangle continuation metadata and force both incident tets direct whenever
  direct mode is active; the all-affine zero baseline applies only when no
  adaptive requirement exists. Adaptive fallback keeps the combined copied/LOD
  set direct at zero. Reject unavailable required direct fragment playback;
- snap only actual direct/affine shared fragment borders: overwrite the direct
  side's current and previous positions with that fragment vertex's stored
  reference coordinate evaluated in the owning current/previous cage tet. This
  is the vertex's tet-animated position, not a cage corner and not a blend;
- leave direct/direct borders fully skinned, perform no direct update for
  affine/affine, and never snap unmatched/exterior or merely coincident edges;
- derive continuation from source-triangle provenance plus overlapping clipped
  boundary segments, not from cage-face adjacency alone;
- transform snapped normals/tangents with the affine map or rebuild a geometric
  current-pose UV frame after final positions are known;
- generate TAA motion as projected previous UV minus projected current UV.

Use [sample-techniques.md](references/sample-techniques.md) for the exact sample correspondence, history, instance-transform, and motion-vector patterns.

## Header organization

The API uses the six-header layout described in the top-level README. Include
`TetCageAPI.h` with consistent feature macros; do not include companions directly.
The base owns shared foundations, Keyframe owns static/keyframe workflows, and
Skinned owns bone-animation construction/repair/feedback/search. GPU and OMM
companions load only when enabled. CMake installs the complete set.

## OMM and GPU boundaries

Enable OMM only when the application has an input/output convention. The API
accepts CPU source OMM views and regenerates conservative child OMM data for
clipped tet fragments, including packed payloads, deduplication, histograms,
logical references, and ordinary/OMM geometry partitions. The engine owns OMM
Array upload, geometry association, and BLAS creation. Bundled samples are not
required to ingest or render OMMs; their absence does not indicate missing
API-level fragment regeneration.

Enable `D3D12_GPU_SUPPORT` only in the private adapter translation unit or dedicated build target. The caller owns device, queue, allocator, command list, submission, and synchronization. Keep topology mutation, clipping, ownership resolution, and deterministic serialization on the CPU.

For skinned external optimizers, use `SkinnedTetCageAPI::external` preparation,
batching and checkpoint operations. Public D3D12 packers accept its opaque sample
and DQS handles. An adaptive session borrows input, seed and options through one
final install; its borrowed views cannot outlive it. Use the bundled adapter as
the example and the [boundary reference](references/omm-and-d3d12.md#bundled-sample-backend)
for ownership details. Do not copy private API helpers into the adapter.

## Implementation mode

When asked to implement:

1. Inspect all call sites, current public field names, and relevant sample source paths.
2. Make the smallest coherent adapter/project changes.
3. Preserve the sample technique's invariant while translating its resource layout and conventions to the engine.
4. Update comments and project documentation that describe changed API or renderer paths.
5. Preserve file-format independence: sample OBJ/glTF conventions are demonstrations, not API requirements.
6. When modifying this Tet Cage distribution, preserve `Copyright (c) 2026 Advanced Micro Devices, Inc.`, `LICENSE.txt`, and `SPDX-License-Identifier: Zlib` in every project-authored source, shader, script, and build/project file. In an external engine, retain the zlib notice for copied Tet Cage files or substantial sample-derived code, but do not relabel unrelated engine source.
7. Follow [integration-contracts.md](references/integration-contracts.md).
8. Apply the standalone developer-source packaging rule below and summarize
   material design choices and changed interfaces.

## Hybrid tet shading option

Affine normals remain the default. Hybrid's `--tet-normal-mode skinned` skins original source normals in a normal-only
compute pass, then interpolates three source-corner results per fragment vertex.
Positions stay tet-affine. Preserve saved source correspondence and do not
normalize the interpolated normal at clipped vertices. Skip source position
skinning in the normal-only pass and unused tangent skinning/loads in both paths.
DEFAULT heaps, mixed-sign UV fallback, normal-map checks and full-mesh LBS shading
remain. **N** switches source-skinned/affine normals; keep the title/HUD hint and
timing reset. Retain the independent source-normal compute oracle and actual VS
capture against every original indexed triangle corner at unchanged tolerances.

Both API clippers reuse exact complete vertex payloads within each tet. Preserve
all attribute and bone-weight seams, source-relative barycentric domains, triangle
order/provenance and OMM partition remaps. Never infer triangle blocks from vertex
indices. The Hybrid packer shares only identical raster payloads with equivalent
source-normal functions and the same tet owner. This is exact indexing reuse,
not an approximate positional weld or a change to source animation.

## Standalone developer-source packaging

Complete these preparation steps before staging or creating a Developer archive:

1. **Audit duplicated code and maximize reuse.** Review the API header, both
   builders, viewers, shaders and shared utilities for repeated implementations.
   Consolidate equivalent logic in existing shared helpers or reusable components
   before adding another implementation. Check precision, coordinate conventions,
   feature macros, resource ownership and threading before merging similar code;
   retain separate paths only when their different contracts require it. Record
   the consolidation decisions and validate every affected consumer.
2. **Remove redundant and unused code across all production sources, prioritizing
   the API header.** Audit declarations, implementations and callers across the
   supported feature macros and sample targets. Consolidate duplicate logic and
   remove dead paths and unused dependencies. Distinguish supported public API
   entry points from code unused by the bundled samples; preserve production
   input validation, cage-quality checks and required renderer behavior.
3. **Minimize temporary objects in the API header.** Review unnecessary copies,
   intermediate containers, repeated allocation and scratch storage in hot loops.
   Prefer references, moves, in-place operations and reusable buffers where
   lifetimes, aliasing and worker ownership permit. Measure representative paths
   when changing allocation behavior; preserve numerical behavior, output ownership
   and thread safety.
4. **Bring all documentation up to date with the final code.** Review every
   shipped README.md, ARCHITECTURE.md, skill reference and API-header comment against
   declarations, defaults, supported modes and both builders' actual help output.
   Remove stale options, examples and links. After source and prose changes are
   complete, regenerate all eight Developer PDFs from the current sources, then
   render and inspect them. Existing PDFs are not evidence of currentness.
5. **Keep the top-level README a concise conceptual overview and navigation.**
   Briefly explain the major builder/viewer workflows, construction choices,
   CPU defaults and important opt-ins such as cage-weight repair and GPU fitting.
   Link to the local project READMEs for command lines, individual options,
   influence/error priorities, pose validation and implementation details;
   do not duplicate those references in the root README.
   Place the "Choose a workflow" table before "Overview". Refer to the contents
   as "this repository", never "Developer archive", in this top-level README.
   Retain a short sentence explaining that the API consumes arrays/vectors and
   is independent of OBJ, glTF/GLB and other file formats.
   Explicitly introduce the automatic skinned builder mode and link to its
   local guide. Keep the skinned builder README and PDF current on API-owned
   search, feedback/validation, influence/error priorities and exported-tet
   budgets. Preserve this requirement in every future documentation revision.
   Keep build/launch order and required asset-license notices explicit. Describe
   cage repair as weight repair, without implying animation correction.
6. **Rebuild and validate supported targets and API feature modes.** Build both
   builders and all five viewers with the required CPU/native D3D12, DXR and Vulkan
   support. Compile the copied header set in static, skinned, GPU and OMM combinations, including optional-header absence checks.
7. **Run the complete maintained validation suite.** Include documentation audits,
   repair/DQS regressions and the full asset smoke sequence, including Hellhound
   aware, CPU/native GPU Adam, DXR/Vulkan viewers, the five actual Visual Studio
   default-argument launches and CPU OMM checks. Record every result and limitation.
8. **Compare against matching baselines.** Keep assets, poses, influence budgets,
   skinning models and quality/error definitions fixed. Record known failures
   separately and preserve strict acceptance checks.
9. **Stage the clean Developer profile.** Retain the six-header API, all seven
   samples, build files, documentation, license, integration guidance and requested
   procedural demo inputs/default launch arguments. Exclude maintenance/test tools,
   research/history, external-library models, build outputs and retained evidence.
   Always include the approved supplied `character.glb`, `scene.glb` and
   `frame0.obj` through `frame4.obj` directly at the archive root. These seven
   mandatory, hash-pinned inputs are an explicit exception to external-model
   exclusion. Never replace them with similarly named procedural demo files or
   nest them in another asset directory. Check their bundle identity in
   `assets/demo/LICENSES.json`. The user-supplied 3 December 2026 character
   revision supersedes the original `assets.7z` character; use the current
   approved hash from the persistent library, never the older bundle member.
   Prior character results remain historical until the replacement is tested.
   Builder debugger defaults use all five OBJ frames
   and the scene GLB at 7 x 7 x 7, with complete cage/fragment exports; native and
   CMake-generated project defaults must agree. Smoke-test those actual builder
   defaults, the documented character adaptive example and generated outputs
   in both DXR/Vulkan viewers from the extracted Developer package.
10. **Validate the staged package before creating the ZIP.** Check dependencies,
    links, solution configurations, modular header independence and absence of
    references to omitted files. After packaging, verify the ZIP and build/run
    from its extracted contents; rerun smoke tests after packaging if the audit
    changed sources. Keep audit and validation evidence in the Full handoff.
11. **Verify shipped-asset licenses and attribution in every Developer build.**
    Check every actual archived asset against `assets/demo/LICENSES.json`, including
    models, textures, material files, buffers and generated cages/fragments.
    Require a reviewed inventory entry and checksum for every shipped file. Spell
    out every applicable license and attribution under `## License` in the
    top-level `README.md`; a link or generic code-license statement alone is
    insufficient. Update the inventory and top-level notices whenever assets are
    added, replaced or relicensed. Packaging must reject unlisted/changed assets
    or a missing notice, and extracted-ZIP verification must repeat this check.
    Also preserve the prescribed notice below. Under `## License` in
    the top-level `README.md`, include the following notice verbatim, in addition
    to the existing code-license notice. Carry it into the generated API PDF:

    > The file 'character.glb' is a modified model from the Universal Animation Library (https://quaternius.itch.io/universal-animation-library) it is distributed under the CC0 1.0 license (https://creativecommons.org/publicdomain/zero/1.0). All other model files have been procedurally generated by C++ code that has been written inside AMD. They are distributed under the zlib License.

    Apply this requirement to every subsequent Developer package and validate
    the notice's presence in the staged README's License section before zipping.
12. **Verify the bundled skill is fully current with the release API.** Review
    this `SKILL.md` and every bundled reference against the exact final API header
    and shipped samples. Update public names/signatures, records, defaults,
    feature macros, supported modes, build/CLI examples, ownership and quality
    contracts, and experimental-feature status. Remove stale or unsupported
    guidance, verify links and examples, and confirm the skill works using only
    the clean Developer contents. Complete this review before creating the ZIP;
    record the reviewed API version and all released header hashes in the packaging evidence and
    repeat the review if the API or samples change before release.
13. **Review header comments for accuracy, readability and complete references.**
    Audit every released API header for clear, current human-readable comments.
    Explain public entry points, important options, units, coordinate conventions,
    ownership, constraints and non-obvious algorithm choices where they help the
    reader. Remove stale or misleading comments. The main `TetCageAPI.h` must
    explain basic API use in comments, including the header layout, feature
    selection and minimal static/keyframe and bone-animation workflows. Maintain
    a complete bibliography in the main header for all papers used to implement
    the API, with identifiable authors, titles, years and source links where
    available. Cite those entries beside the relevant implementation in the
    companion headers and check that all citation tags resolve. Distinguish
    methods used by default, opt-in/experimental implementations and reference-only
    comparisons; do not imply that rejected research methods are active API
    implementations. Record the human review before creating the archive and
    repeat it after relevant source changes.

Validate cleanup against the same assets, poses, influence budgets, skinning
models and quality/error definitions used before the change. Preserve repair
regression assertions and check final exported weights, folds, error, cut/support
constraints and deterministic execution where applicable. Compare known baseline
failures separately; do not relax correctness checks to approve cleanup. Keep
audit, allocation/performance and validation evidence in the Full handoff.
The archive validator's structural checks do not establish completion of these
preparation steps; record their actual completion or outstanding work separately.

Whenever a task changes this Tet Cage distribution and returns an updated
project, produce a clean developer-source archive directly from the supplied
developer tree. It must contain only the source needed to build the samples,
the six-file header-only API with `TetCageAPI.h` as its entry point,
the Visual Studio solution and projects,
CMake files, current README/PDF guides, the license, and this complete skill
directory.

Do not reference the skill from Visual Studio or CMake metadata. Exclude
internal maintenance tools, automated-test harnesses and fixtures, CTest/build-test
options and presets, test documentation, status/history material, manifests,
unapproved evaluation assets, build outputs, and retained evidence. None of
those excluded items is an input to this skill.

Retain the explicitly requested small procedural sources and prebuilt cages in
`assets/demo/`, their license/usage notes, shared launch.json and RunDemo launcher.
These redistributable demo inputs are part of the Developer package. Keep
external-library models and full smoke exports excluded. Preserve matching
default debugger arguments in all seven supplied projects and CMake Visual
Studio targets; builder defaults read the seven approved root inputs and write
to generated/keyframe and generated/skinned. All five viewer defaults consume
those builder outputs; both keyframe viewers must include all five frames.
Run the matching builder before starting a viewer. Retain the small prebuilt
procedural cages as alternate inputs.

Require exactly six API headers: `TetCageAPI.h`, `TetCageAPI_Base.h`,
`TetCageAPI_Keyframe.h`, `TetCageAPI_Skinned.h`, `TetCageAPI_D3D12.h` and
`TetCageAPI_OMM.h`. Callers include only the entry header. Copy the complete set;
verify static, skinned, combined, GPU and OMM feature modes without sample
headers. Disabled workflows and optional modules must not require their companion
files or platform dependencies. Keep foundations independent of both workflows.

Inspect CMake lists, presets, solution/project items and current Markdown/PDF
sources before packaging. Remove test registration, test-only dependency discovery,
harness scripts and links to omitted files; do not merely disable them. Keep
production input validation and renderer quality/visibility checks.
Exclude the Solution Documentation, CMake Support and Evaluation Assets projects
from the Developer solution, while retaining their underlying production files.
Keep all four x64 solution configurations and every remaining project mapping.
Do not leave an empty SolutionConfigurationPlatforms section when stripping
solution-only entries. Keep implementation slice history and validation evidence
in the Full handoff only.
Keep the top-level README as a concise introduction, major-mode/opt-in overview,
workflow map, AI-assistance disclosure and integration-skill link. Start project READMEs with a short
introduction; builder guides put Overview before Run examples, while viewers
show Run examples early. Put build-system details after usage. Keep README
commands on single source lines. Generate PDFs from current README and
ARCHITECTURE sources, retaining implementation detail and wrapping commands
within standard Letter/A4 page margins; never widen pages to fit commands.
Preserve the highly experimental GPU disclosure and distinguish native
`ReleaseD3D12` builders from CPU-only `Release`. Retain all source/header
ownership, sampled-quality and renderer fallback limitations.

Replace an existing developer deliverable when its
identity is known instead of creating ambiguous duplicates.

## Review mode

When asked to review an integration, report findings in this order:

1. correctness and ownership hazards;
2. topology/binding ordering errors;
3. sample-technique mismatches in coordinate space, pose history, correspondence, motion-vector sign/units, BLAS selection, or seam handling;
4. feature-macro, OMM, or D3D12 lifetime issues;
5. performance and threading opportunities;
6. maintainability and documentation issues.

Cite exact files/symbols and propose concrete fixes. Do not claim GPU runtime behavior was exercised unless it was actually run on a supported D3D12/DXR environment.

SkeletonAdaptive supports rest-space LBS, rigid DQS and positive-uniform-scale DQS. Preserve its independent
source/cage capacities, complete saved DQS references and model-specific quality
tables. Its repair/star solver is followed by optional constrained CPU or sample-side
D3D12 Adam, shared budget stopping and conforming post-optimizer retries.

Keep Developer documentation and source comments focused on current behavior.
Describe supported API calls and output contracts directly. Avoid release
narratives and comparisons between distributions.
