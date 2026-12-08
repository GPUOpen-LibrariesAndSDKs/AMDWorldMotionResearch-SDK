# OMM and D3D12 integration

Include `TetCageAPI.h` from the complete six-header API set. It loads the shared
base, selected Keyframe/Skinned workflow and optional OMM/D3D12 companions. Keep
feature macros consistent; companion headers are not independent entry points.

## OMM

Enable `TETCAGEAPI_ENABLE_OMM` only when the application has a defined source and cooked-asset convention.

The API:

1. requires CPU descriptor, payload, histogram, geometry, and index views;
2. carries original source-triangle barycentrics through clipping;
3. maps each destination microtriangle footprint into the source OMM domain;
4. conservatively reduces positively overlapping source states;
5. emits uniform special references or 2/4-state child payloads;
6. deduplicates child OMMs within each tet mini-mesh;
7. rebuilds histograms and ordinary/OMM geometry partitions.

The engine owns GPU OMM Array creation, index upload, geometry association, and BLAS creation. Do not invent OBJ/glTF OMM records unless the user explicitly defines that interchange format.

Sample asset loaders and renderers are not required to expose this path. Treat
CPU input-to-clipped-fragment OMM regeneration as the API contract; do not
report missing sample OMM usage as missing API functionality.

## D3D12 builder acceleration

Define `D3D12_GPU_SUPPORT` only in a dedicated integration translation unit or target. The header then exposes static/keyframe cage-position optimization and skinned dense weight/error kernels.

The caller owns:

- `ID3D12Device`;
- command queue;
- command allocator;
- graphics command list;
- submission, fence waits, and lifetime policy.

Do not reuse an allocator/list concurrently with renderer work. Prefer a dedicated compute/build context.

The builder shaders use `D3DCompile` and Shader Model 5.1. DXR viewers may still require DXC/Shader Model 6; do not conflate the two compiler policies.

Keep these CPU-owned unless the source explicitly changes:

- robust fp64 clipping;
- topology construction and mutation;
- exclusion/seam topology;
- deterministic compaction and index commitment;
- OMM rebaking/serialization;
- file I/O.

## Bundled sample backend

`SkinnedTetCageBuilder/src/GpuAssistD3D12.h/.cpp` uses the supported
`SkinnedTetCageAPI::external` boundary. Use `makeOptimizationMesh` and
`prepareOptimizationSampling` for ordinary cages, or an
`AdaptiveGpuOptimizationSession` for adaptive seeds. Public D3D12 packers accept
the opaque sample/DQS handles directly. Batching, sparse top-N pruning with
renormalization, checkpoint repair/acceptance, scoring and bounded retry policy
live in the portable API; the sample owns device/resources/commands and waits.

Keep a session's input, seed and options alive and unchanged through one final
`install`; session mesh/DQS views are borrowed and must not outlive it. Owned
mesh/DQS handle copies share immutable storage. `OptimizationSamples::info`
creates a diagnostic copy; use scalar queries and public packing/batching
operations for hot paths. Never copy `detail` types into an engine adapter.
