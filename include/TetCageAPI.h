// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

#define TETCAGEAPI_INTERNAL_INCLUDE_ACTIVE

// =============================================================================
// TetCageAPI.h
// Combined header-only construction API for static/keyframe and skinned tet cages
// =============================================================================
//
// Scope
// -----
// This entry header selects shared foundations and two workflow modules:
//   TetCageAPI_Base.h      shared portable records, math and geometry;
//   TetCageAPI_Keyframe.h  static/matching-topology keyframe workflows;
//   TetCageAPI_Skinned.h   bone-animation construction, repair and search;
//   TetCageAPI_OMM.h       optional CPU opacity-micromap processing;
//   TetCageAPI_D3D12.h     optional GPU builder helpers and embedded shaders.
// Keep the complete header set together. Applications include this entry file
// after selecting features, rather than including companions directly.
//
//   * TetCageAPI::buildCage(...)
//       Builds tetrahedral cages for static triangle meshes and matching-topology
//       keyframe animation. The module includes triangle/PCA cage bindings,
//       keyframe deformation, surface clipping, embedded correspondences,
//       reconstruction diagnostics, adaptive error-driven refinement, rest-cage
//       compaction, and optional cage-position optimization.
//
//   * SkinnedTetCageAPI::buildTetCage(...)
//       Builds cages for skeletal animation. The module transfers or optimizes
//       cage bone weights, supports caller-owned source-region exclusion with
//       exact seam bindings, emits clipped per-tet mini-meshes, and refines from
//       the measured source-versus-cage reconstruction residual.
//
// Public records use ordinary vectors and arrays of positions, indices,
// attributes, influences, matrices, tetrahedra, and diagnostics. The API is not
// tied to OBJ, glTF/GLB, DirectXMath, or an engine mesh class.
//
// CPU and optional D3D12 builder execution
// ----------------------------------------
// The portable CPU builders are always available and use caller-selected
// multithreading for independent geometry and numerical stages.
//
// Define D3D12_GPU_SUPPORT before including this file to expose the optional GPU
// builder backends:
//
//   * static/keyframe cage-position optimization;
//   * skinned cage-weight optimization;
//   * skinned direct reconstruction-error reduction.
//
// The caller owns the D3D12 device, queue, allocator, command list, submission,
// and synchronization. The header creates only builder-side buffers, root
// signatures, compute PSOs, fences, and readback resources. Embedded compute
// shaders are compiled with D3DCompile for Shader Model 5.1. Topology mutation,
// robust fp64 clipping, ownership resolution, OMM rebaking, and deterministic
// serialization remain CPU-owned. When D3D12_GPU_SUPPORT is absent, all Windows
// and D3D12 headers, public GPU records, HLSL strings, and GPU implementations are
// removed by preprocessing.
//
// SkinnedTetCageAPI::external provides portable preparation and checkpoint
// policy for external optimizers. Opaque meshes, sample sets and DQS frame
// caches feed the optional public GPU packers without exposing detail types.
// AdaptiveGpuOptimizationSession preserves cut ownership, saved DQS references
// and sampled quality when selecting/installing sparse GPU checkpoints. Device
// work remains caller-owned; the bundled GpuAssistD3D12 adapter uses this public
// boundary. The preparation/checkpoint interface also works in CPU-only builds.
//
// Feature selection
// -----------------
// Define the required workflow modules before including this file:
//
//   TETCAGEAPI_ENABLE_STATIC_KEYFRAME  static/keyframe API and implementation
//   TETCAGEAPI_ENABLE_SKINNED          skinned API and implementation
//   TETCAGEAPI_ENABLE_OMM              portable CPU OMM module
//
// If none of these macros is defined, only the static/keyframe module is
// enabled. Define TETCAGEAPI_ENABLE_SKINNED and/or TETCAGEAPI_ENABLE_OMM
// explicitly when those modules are required. Use identical feature-macro
// values in every translation unit of one program.
//
// Without TETCAGEAPI_ENABLE_OMM, all OMM types, fields, and implementation code
// are removed; TetCageAPI::omm::supportEnabled remains as a false sentinel.
//
// Call, ownership, error, and threading contract
// ---------------------------------------------
// Public calls are synchronous. Input vectors and non-owning views must remain
// valid until the call returns; returned result objects own their vector-backed
// output. OMM views and D3D12 interface pointers remain caller-owned. No API call
// stores references to ordinary mesh inputs after it returns, except explicitly
// stateful external optimizer sessions. Such sessions borrow their input, seed
// and options: keep these alive and unchanged through the single final install.
// A mesh or DQS view borrowed from a session must not outlive that session.
//
// Public build, clipping, deformation, optimization, and diagnostic calls may
// throw std::runtime_error for invalid input, unsupported data, numerical
// failure, or D3D12 failure. std::bad_alloc may propagate. Exceptions raised by
// CPU workers are forwarded to the calling thread. Engine adapters should catch
// these exceptions at their module boundary and translate them to the engine's
// result/logging model.
//
// A thread count of 0 selects a bounded hardware-concurrency policy, 1 forces
// serial execution, and N uses at most N workers. Calls do not use global mutable
// state, but a caller must not concurrently mutate any input object or reuse a
// caller-owned D3D12 allocator/list while a GPU builder call is active.
//
// The bundled skinned-builder D3D12 backend is a sample-owned transaction
// around this API. `buildTetCage` remains a synchronous CPU entry; the sample
// may run its separate D3D12 optimizer and publish its finalized cage afterward.
//
// Static/keyframe construction order
// ----------------------------------
// On the regular-grid path, TetCageAPI::buildCage(...):
//
//   1. resolves the active tet-owned source surface;
//   2. builds a padded regular tetrahedral grid with the requested exact X/Y/Z
//      cell counts;
//   3. removes empty tets and unreferenced cage vertices;
//   4. runs optional rest-cage compaction;
//   5. builds triangle/PCA bindings for the finalized cage vertices.
//
// Single-tet mode bypasses grid culling and rest-cage compaction. It may
// optionally constrain one face to the horizontal plane at the active source
// geometry's minimum Y coordinate. refineCageForKeyframes(...) may later
// split tets and rebuild bindings; that binding rebuild intentionally
// does not rerun compaction. Final clipping, deformation, optimization, and
// diagnostics use the finalized topology.
//
// Typical static workflow
// -----------------------
//   1. Fill TetCageAPI::TriangleMesh from application-owned mesh data.
//   2. Set CageBuildOptions::initialGrid.cellsX/cellsY/cellsZ to the exact
//      starting grid dimensions, then call TetCageAPI::buildCage(...).
//   3. Consume CageBuildResult::cage vertices and tetrahedron indices.
//   4. Optionally call clipSurfaceToAugmentedTets(...) to create renderable
//      per-tet mini-meshes while preserving arbitrary vertex attributes.
//
// Minimal array-based use (inside application code, after including this file):
//   TetCageAPI::TriangleMesh reference;
//   reference.positions = restPositions;
//   reference.indices = triangleIndices;
//   TetCageAPI::CageBuildOptions options;
//   options.buildBindings = true; // also permits later keyframe evaluation
//   auto asset = TetCageAPI::buildCage(reference, options);
//   // asset.cage owns vertices/indices; asset.bindings refers to source triangles.
//
// Typical matching-topology keyframe workflow
// -------------------------------------------
//   1. Build frame 0 with CageBuildOptions::buildBindings enabled. Requested
//      rest-cage compaction completes before these bindings are created.
//   2. Optionally call refineCageForKeyframes(...) with a KeyframeMeshSequence
//      and AdaptiveKeyframeRefinementOptions to score, split and rebind. Later
//      frames exclude frame 0; a loader may reuse one borrowed scratch mesh.
//   3. Evaluate the final triangle/PCA bindings with deformCageVertices(...) for
//      each later keyframe while reusing the final frame-0 tet connectivity.
//   4. Optionally build non-augmented embedded samples, optimize fixed-topology
//      cage keyframes, and compute global or per-tet reconstruction diagnostics.
//
// Typical skinned workflow
// ------------------------
//   1. Fill SkinnedTetCageAPI::BuildInput with the rest surface, fixed-stride
//      source skinning, optional attributes/exclusion data, and sampled bone
//      matrices when refinement, optimization, or diagnostics need animation.
//   2. Configure BuildOptions for Adaptive, Uniform, or SingleTetrahedron mode.
//      Uniform and Adaptive use topology.initialGrid.cellsX/cellsY/cellsZ as
//      exact source-space starting-grid dimensions. SingleTetrahedron can set
//      topology.singleTet.constrainBaseFaceToMinimumYPlane for a horizontal base
//      at the active source geometry's lowest Y coordinate.
//   3. For skeleton-driven LBS, rigid DQS or uniform-scale DQS, apply an
//      adaptive or aware SkeletonConstructionPreset and options.skeletonAdaptive.
//      Both presets use SkeletonAdaptive. Supply boneParentIndices and all
//      intended runtime matrix frames. The aware preset adds explicit dominant-bone
//      coverage, source-continuation collars, face connectivity and sampled
//      runtime volume/shape acceptance. Refinement and repair preserve rest
//      geometry, cut domains and source influence provenance. Both presets
//      support CPU/sample-side D3D12 Adam, budget stopping and topology retries.
//      tetVertices and clipped vertices are rest positions for affine placement
//      and direct skinning; no second construction geometry stream is stored.
//      An optional ancestor-only skeletonCageBoneRemap coarsens cage articulation
//      while preserving original source/fragment influences and bone namespace.
//      Preserve the resulting sourceBoneToCageBone map, LOD/direct mask and
//      adaptive quality/fallback reasons in the renderer handoff.
//   4. Call SkinnedTetCageAPI::buildTetCage(...).
//   5. Consume the cage topology, flat cage influences, clipped mini-meshes,
//      exclusion seam bindings, and direct reconstruction metrics.
//      Set outputSourceTriangleBarycentrics2D before building to retain clipped
//      vertex (u,v) in its source triangle, with corner weights (1-u-v,u,v).
//   6. Re-evaluate per-tet or per-vertex errors after replacing cage weights with
//      the public reconstruction-error helpers.
//
// Minimal bone-animation use (define TETCAGEAPI_ENABLE_SKINNED before inclusion):
//   SkinnedTetCageAPI::BuildInput input;
//   input.sourceBindVertices = restPositions;
//   input.sourceTriangleIndices = triangleIndices;
//   input.sourceBoneInfluenceCount = sourceStride;
//   input.sourceBoneIDs = boneIDs;
//   input.sourceBoneWeights = boneWeights;
//   input.boneSkinningMatrices = sampledSkinningMatrices;
//   SkinnedTetCageAPI::BuildOptions options;
//   auto asset = SkinnedTetCageAPI::buildTetCage(input, options);
// All arrays must use matching vertex/bone namespaces and coordinate units.
// Skeleton presets additionally require the original boneParentIndices table.
// Retain the original animation for playback. Failed strict quality checks throw;
// applications must not publish the rejected field as a successful build.
//
// Automatic bone-animation configuration (opt-in)
// -----------------------------------------------
// Call SkinnedTetCageAPI::buildTetCageAutomatically(input, options, poses, search)
// with a PoseFeedbackInput sampler for the original animation. The controller
// searches settings/pose banks and influence capacities within the supplied
// construction/skinning contract, then requires independent final validation.
// FirstValid is the default objective; MeanError uses a caller-supplied common-
// pose measureError callback. BuildConfigurationSearchOptions::maximumExportedTets
// limits actual returned tets (0 is unlimited), separately from the constructor's
// working topology cap. Skeleton searches may use generic or caller-specified
// BuildConfigurationSearchProfile fitting/refinement alternatives. Rejected
// candidates remain in the report; no search changes animation or relaxes strict
// quality floors. See SkinnedTetCageBuilder/README.md for the sample adapter.
//
// Hybrid caller-owned patch workflow
// ----------------------------------
// Surface exclusion is an ownership split, not a request to animate the complete
// source mesh twice. Fully animate only the localized excluded patch that needs
// non-tet animation, plus any deliberately selected narrow transition ring.
// Keep the remaining surface tet-owned.
//
//   1. Extract caller-owned triangles from
//      BuildResult::surfaceExclusion.sourceTriangleExcluded. Tet-owned triangles
//      remain represented only by the returned clipped mini-meshes.
//   2. Permanently subdivide every ownership-boundary source edge at the unique
//      edgeT0/edgeT1 values in boundaryTetSegments. One original edge can cross
//      several tets and therefore follows a piecewise-affine tet border.
//   3. Each frame, animate the cage and tet-owned surface through the tet path.
//      Run skeletal, morph, simulation, procedural, or other full animation only
//      for the excluded patch and optional transition ring.
//   4. Evaluate BoundaryVertexBinding records with evaluateTetPointBinding(...)
//      and BoundaryTetSegment endpoints with evaluateTetBarycentricPoint(...).
//      Apply the same rule to current and previous positions for motion vectors.
//   5. Hard-constrain the exact patch border to the tet targets. Interior patch
//      rings may blend toward the caller animation. Handle normal/tangent
//      continuity after final positions are known.
//
// Hybrid skinned renderer border handoff
// ---------------------------------------
// A renderer can also mix affine tet animation and direct LBS/DQS animation
// among the returned clipped mini-meshes. Across an actual source-surface
// continuation, a directly skinned border vertex must be constrained when its
// neighbor uses the affine tet path. Store that vertex's affine-reference
// coordinate b in its owning tet, then overwrite the direct-side current and
// previous positions with the same coordinate evaluated in the current and
// previous cage tets. This is the tet-animated position of that fragment
// vertex; it is not one of the four cage corners and it is not an average with
// the direct result. The affine side already evaluates the same reference
// point, so only the direct side needs to move.
//
// Keep direct/direct borders fully skinned and leave exterior or unrelated
// coincident edges unchanged. Cage-face adjacency alone does not prove visible
// surface continuity: preserve clipped source-triangle provenance and match
// real overlapping boundary segments before marking a border. Use the final
// per-tet render modes for the decision, apply the same rule to temporal
// history, and update normals/tangents after the final deformation is known.
// The bundled SkinnedTetCageDXRSample implements this renderer policy; see
// SkinnedTetCageDXRSample/README.md for the asset and playback contracts. These
// renderer policies are not requirements on the API's in-memory layout.
//
// Optional OMM workflow
// ---------------------
// With TETCAGEAPI_ENABLE_OMM, TetCageAPI::omm exposes CPU-side OMM views and
// owned outputs matching the logical DXR OMM model [DirectXRaytracingSpec].
// Attach source descriptors, payloads, geometry mappings, and triangle
// references to clipping/build inputs. Child triangles are conservatively
// rebaked in source-triangle barycentric space, semantically deduplicated,
// packed, and partitioned for application-owned GPU upload. This header does not
// define an OBJ/glTF OMM interchange convention or create DXR OMM Array/BLAS
// resources.
//
// Numeric and determinism conventions
// -----------------------------------
// Public geometry uses 32-bit floats. Robust clipping, plane tests, volumes,
// barycentrics, and optimization accumulation use double precision internally.
// Parallel stages write disjoint outputs or use private reductions followed by
// deterministic merges. Topology edits and first-occurrence OMM serialization
// remain ordered where output ownership depends on commit order.
//
// Algorithm and specification references
// --------------------------------------
// Citation tags below are used near the corresponding implementation:
// They identify implemented building blocks, related background, or an explicitly
// experimental option as described by each entry. They do not claim identical
// end-to-end results or continuous-time validation of the reference papers.
// Paper-style continuation and repair-support selection remain opt-ins; the
// default construction/repair and independent dense acceptance are documented above.
//
// [SutherlandHodgman1974] I. E. Sutherland and G. W. Hodgman, "Reentrant
//   Polygon Clipping," Communications of the ACM 17(1), 1974.
//   https://doi.org/10.1145/360767.360802
// [Ericson2005] C. Ericson, Real-Time Collision Detection, Morgan Kaufmann,
//   2005. Closest-point tests and AABB hierarchy traversal follow these standard
//   geometric building blocks.
// [Bentley1975] J. L. Bentley, "Multidimensional Binary Search Trees Used for
//   Associative Searching," Communications of the ACM 18(9), 1975.
// [Pearson1901] K. Pearson, "On Lines and Planes of Closest Fit to Systems of
//   Points in Space," Philosophical Magazine 2(11), 1901.
// [Hotelling1933] H. Hotelling, "Analysis of a Complex of Statistical Variables
//   into Principal Components," Journal of Educational Psychology 24, 1933.
// [GolubVanLoan2013] G. H. Golub and C. F. Van Loan, Matrix Computations,
//   4th edition, Johns Hopkins University Press, 2013. The header uses Jacobi
//   rotations for its small symmetric 3x3 eigensolver.
// [Kuhn1960] H. W. Kuhn, "Some Combinatorial Lemmas in Topology," IBM Journal
//   of Research and Development 4(5), 1960. The regular grid uses the standard
//   six-simplex cube triangulation around one body diagonal.
//   https://doi.org/10.1147/rd.45.0518
// [NelderMead1965] J. A. Nelder and R. Mead, "A Simplex Method for Function
//   Minimization," The Computer Journal 7(4), 1965.
// [Kiefer1953] J. Kiefer, "Sequential Minimax Search for a Maximum,"
//   Proceedings of the American Mathematical Society 4(3), 1953. The optional
//   minimum-Y single-tet constraint refines its one-dimensional yaw search with
//   a golden-section interval reduction.
// [Mitchell2016] W. F. Mitchell, "30 Years of Newest Vertex Bisection," AIP
//   Conference Proceedings 1738, 020011, 2016. The adaptive skinned path uses a
//   related shared-edge bisection strategy, not the full NVB algorithm.
// [Maubach1995] J. M. L. Maubach, "Local Bisection Refinement for
//   N-Simplicial Grids Generated by Reflection," SIAM J. Scientific Computing
//   16(1), 210-227, 1995, doi:10.1137/0916014. SkeletonAdaptive uses typed
//   vertex ordering and compatible midpoint closure in this bisection family.
//   https://doi.org/10.1137/0916014
// [Bey1995] J. Bey, "Tetrahedral Grid Refinement," Computing 55, 355-378,
//   1995, doi:10.1007/BF02238487. Related conforming-refinement background;
//   this header does not implement Bey's complete regular/irregular rule set.
//   https://doi.org/10.1007/BF02238487
// [Shepard1968] D. Shepard, "A Two-Dimensional Interpolation Function for
//   Irregularly-Spaced Data," Proc. 23rd ACM National Conference, 517-524,
//   1968, doi:10.1145/800186.810616. SkeletonAdaptive binds full source fields
//   using a confined, finite-neighbour inverse-distance interpolation variant.
//   https://doi.org/10.1145/800186.810616
// [BeckTeboulle2009] A. Beck and M. Teboulle, "A Fast Iterative
//   Shrinkage-Thresholding Algorithm for Linear Inverse Problems," SIAM J.
//   Imaging Sciences 2(1), 183-202, 2009, doi:10.1137/080716542. The LBS
//   quadratic star solve uses projected FISTA. The nonlinear DQS star solve
//   instead uses exact-Jacobian projected steps with true-loss backtracking.
//   https://doi.org/10.1137/080716542
// [DuchiEtAl2008] J. Duchi, S. Shalev-Shwartz, Y. Singer, and T. Chandra,
//   "Efficient Projections onto the l1-Ball for Learning in High Dimensions,"
//   ICML, 272-279, 2008, doi:10.1145/1390156.1390191. The star-weight
//   projection uses the sorted Euclidean probability-simplex procedure.
//   https://doi.org/10.1145/1390156.1390191
// [WelshPowell1967] D. J. A. Welsh and M. B. Powell, "An Upper Bound for the
//   Chromatic Number of a Graph and Its Application to Timetabling Problems,"
//   The Computer Journal 10(1), 1967. Compaction uses deterministic greedy
//   conflict coloring.
// [Marsaglia2003] G. Marsaglia, "Xorshift RNGs," Journal of Statistical
//   Software 8(14), 2003.
//   https://www.jstatsoft.org/article/view/v008i14
// [MagnenatThalmann1988] N. Magnenat-Thalmann, R. Laperriere, and D. Thalmann,
//   "Joint-Dependent Local Deformations for Hand Animation and Object
//   Grasping," Graphics Interface, 1988. This is a foundational LBS reference.
// [Kavan2008] L. Kavan, S. Collins, J. Zara, and C. O'Sullivan, "Geometric
//   Skinning with Approximate Dual Quaternion Blending," ACM TOG 27(4), 2008.
//   https://users.cs.utah.edu/~ladislav/kavan08geometric/kavan08geometric.html
// [KingmaBa2015] D. P. Kingma and J. Ba, "Adam: A Method for Stochastic
//   Optimization," ICLR, 2015.
//   https://arxiv.org/abs/1412.6980 (2014 preprint; ICLR 2015 publication).
// [LoshchilovHutter2019] I. Loshchilov and F. Hutter, "Decoupled Weight Decay
//   Regularization," ICLR, 2019.
//   https://arxiv.org/abs/1711.05101 (2017 preprint; ICLR 2019 publication).
// [GruenEtAl2026] H. Gruen, C. Benthin, M. Kern, and D. McAllister, "Ray
//   Tracing Massive Amounts of Animated Geometry," Proc. ACM Comput. Graph.
//   Interact. Tech. 9(4), Article 49, 2026, doi:10.1145/3820014. The builder
//   supports the tet-owned mini-mesh representation used by that work.
//   https://gpuopen.com/learn/ray-tracing-massive-amounts-animated-geometry/
// [LutonTricard2026] P. Luton and T. Tricard, "Fast Hardware Ray-Tracing of
//   Animated Objects Using a Tetrahedral Indirection Structure," HAL preprint
//   hal-05646767, 2026. Barycentric cage-weight fitting and unconstrained-weight
//   propagation are related to techniques described in that work.
//   https://hal.science/hal-05646767
//   The opt-in continuation experiment also draws on its fitting formulation;
//   its sparse reference evaluation is not the API's dense acceptance policy.
// [DirectXRaytracingSpec] Microsoft, DirectX Raytracing Functional
//   Specification, "Opacity Micromaps" and related API/HLSL sections.
//   https://microsoft.github.io/DirectX-Specs/d3d/Raytracing.html
// [KhronosGLTF2] Khronos Group, glTF 2.0 Specification, "Skins" section.
//   https://registry.khronos.org/glTF/specs/2.0/glTF-2.0.html#skins
//
// Namespaces
// ----------
//   TetCageAPI                 shared types and static/keyframe API
//   TetCageAPI::omm            optional OMM module
//   TetCageAPI::skinned        canonical skinned implementation
//   SkinnedTetCageAPI          skinned public facade alias
//
// The API is fully inline/header-only. Keep its six headers together in one
// include directory; callers include only TetCageAPI.h. The base is loaded first,
// then optional OMM support, the selected workflow(s), and optional D3D12 support.
// Companion headers have no dependency back to either animation workflow.

#if !defined(TETCAGEAPI_ENABLE_STATIC_KEYFRAME) && \
    !defined(TETCAGEAPI_ENABLE_SKINNED) && \
    !defined(TETCAGEAPI_ENABLE_OMM)
#define TETCAGEAPI_ENABLE_STATIC_KEYFRAME 1
#endif

#if defined(_MSC_VER)
#if defined(TETCAGEAPI_ENABLE_STATIC_KEYFRAME)
#pragma detect_mismatch("TETCAGEAPI_ENABLE_STATIC_KEYFRAME", "1")
#else
#pragma detect_mismatch("TETCAGEAPI_ENABLE_STATIC_KEYFRAME", "0")
#endif
#if defined(TETCAGEAPI_ENABLE_SKINNED)
#pragma detect_mismatch("TETCAGEAPI_ENABLE_SKINNED", "1")
#else
#pragma detect_mismatch("TETCAGEAPI_ENABLE_SKINNED", "0")
#endif
#if defined(TETCAGEAPI_ENABLE_OMM)
#pragma detect_mismatch("TETCAGEAPI_ENABLE_OMM", "1")
#else
#pragma detect_mismatch("TETCAGEAPI_ENABLE_OMM", "0")
#endif
#endif

// Shared portable implementation; it has no workflow-header dependencies.
#include "TetCageAPI_Base.h"

#if defined(TETCAGEAPI_ENABLE_OMM)
#include "TetCageAPI_OMM.h"
#else
namespace TetCageAPI { namespace omm { inline constexpr bool supportEnabled = false; } }
#endif

#if defined(TETCAGEAPI_ENABLE_STATIC_KEYFRAME)
#include "TetCageAPI_Keyframe.h"
#endif
#if defined(TETCAGEAPI_ENABLE_SKINNED)
#include "TetCageAPI_Skinned.h"
#endif
#ifdef D3D12_GPU_SUPPORT
#include "TetCageAPI_D3D12.h"
#endif
#undef TETCAGEAPI_INTERNAL_INCLUDE_ACTIVE
