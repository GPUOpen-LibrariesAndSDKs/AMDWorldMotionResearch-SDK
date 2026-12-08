// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// Static and matching-topology keyframe records, construction, bindings and refinement.
// Include TetCageAPI.h so feature selection and dependency ordering are shared.
#if !defined(TETCAGEAPI_INTERNAL_INCLUDE_ACTIVE)
#error "Include TetCageAPI.h instead of this companion header"
#endif

// =============================================================================
// Static and matching-topology keyframe API
// =============================================================================
// Public records appear first, followed by cage construction, binding,
// compaction, clipping, correspondence, refinement and CPU optimization.
// Optional GPU backends are in TetCageAPI_D3D12.h. The TetCageAPI.h entry
// overview describes module ordering and end-to-end usage.
namespace TetCageAPI
{

// Public 32-bit four-component vector used mainly for tetrahedral barycentric coordinates.
// The x/y/z/w components normally store weights for the four tetrahedron vertices and sum to one
// for valid embedded surface samples.
struct vec4f
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;
    float w = 0.0f;

    vec4f() = default;
    vec4f(float xx, float yy, float zz, float ww) : x(xx), y(yy), z(zz), w(ww) {}
};

// Declares how interpolated vertex attributes should be repaired after clipping.
// Most attributes are linearly interpolated; normal-like vec3 attributes can request
// renormalization so clipped mini-mesh shading data stays meaningful.
enum class AttributePostProcess
{
    None,
    NormalizeVec3
};

// Describes one arbitrary per-vertex attribute channel accompanying TriangleMesh positions.
// Attributes are stored as packed floats with a component count and are clipped/interpolated
// together with positions when mini-meshes are generated.
struct VertexAttribute
{
    std::string name;
    int components = 0;
    std::vector<float> values;
    AttributePostProcess postClip = AttributePostProcess::None;
};

// Engine-neutral indexed triangle mesh passed into the API.
// The position vector, triangle index buffer, and optional attributes all share the same vertex
// indexing convention.
struct TriangleMesh
{
    std::vector<vec3f> positions;
    // Three indices per triangle. Indices address positions and every attribute channel.
    std::vector<int> indices;
    std::vector<VertexAttribute> attributes;
};

// Reports whether a source vertex belongs to the tet-owned surface, the caller-owned excluded
// patch, or their indexed-topology boundary.
// Coincident but separately indexed vertices remain separate. The API does not infer welding across
// UV, normal, material, or primitive seams.
enum class TriangleExclusionVertexRole : unsigned char
{
    Unused,
    TetOnly,
    UserOnly,
    SharedBoundary
};

// Reports the source-topology ownership boundary of an excluded patch.
// sourceVertex0 is always less than sourceVertex1. The result array is sorted lexicographically for
// deterministic output.
struct TriangleExclusionBoundaryEdge
{
    int sourceVertex0 = -1;
    int sourceVertex1 = -1;
};

// Configures optional source triangle exclusion for buildCage(...).
// Triangle IDs address TriangleMesh::indices / 3. Vertex IDs address TriangleMesh::positions. A
// triangle is excluded when explicitly listed or when all three indexed corners are selected.
// Duplicate entries are harmless; invalid IDs are rejected. Empty input leaves the mesh unchanged.
// This workflow uses the supplied source mesh directly; it has no separate analysis mesh or
// bone-influence selection mode.
struct TriangleExclusionInput
{
    std::vector<int> sourceTriangleIndices;
    std::vector<int> sourceVertexIndices;

    bool empty() const
    {
        return sourceTriangleIndices.empty() && sourceVertexIndices.empty();
    }
};

// Returned in CageBuildResult so callers can extract and animate the excluded patch while tet-cage
// operations use only active triangles.
// Original source triangle and vertex IDs remain stable. The public active index buffer below uses
// original source vertex IDs; makeActiveTriangleMesh converts it to the compact vertex domain used
// internally.
struct TriangleExclusionResult
{
    bool anyExclusion = false;

    // One byte per original source triangle. Nonzero means caller-owned/excluded.
    std::vector<unsigned char> sourceTriangleExcluded;

    // One byte per original source vertex. Nonzero means explicitly selected by
    // TriangleExclusionInput::sourceVertexIndices.
    std::vector<unsigned char> selectedSourceVertices;

    // One byte per original source vertex. Nonzero means incident to an active
    // tet-owned triangle.
    std::vector<unsigned char> activeSourceVertices;

    // One ownership role per original source vertex.
    std::vector<TriangleExclusionVertexRole> sourceVertexRoles;

    // Active triangles in original source order, using original source vertex IDs.
    std::vector<int> activeSourceTriangleIndices;

    // One original source triangle ID per active triangle.
    std::vector<int> activeSourceTriangleOriginalIndices;

    // Compact active vertex mapping used internally by exclusion-aware geometry
    // work. The forward map is sorted by original source vertex ID; the inverse
    // contains -1 for user-only or unused vertices. On the no-exclusion identity
    // path, both maps include every source position, including unreferenced ones,
    // so cage bounds and PCA neighborhoods include the complete source domain.
    std::vector<int> activeSourceVertexOriginalIndices;
    std::vector<int> originalSourceVertexToActiveVertex;

    // Canonical indexed edges incident to both active and excluded triangles.
    std::vector<TriangleExclusionBoundaryEdge> boundaryEdges;

    std::size_t activeTriangleCount = 0;
    std::size_t excludedTriangleCount = 0;
    std::size_t sharedBoundaryVertexCount = 0;
};

// Selects how cage vertices are attached to the source mesh for keyframe deformation.
// Triangle mode uses closest-triangle frames; PCA mode uses frames fit from nearby source vertices
// and falls back to triangle mode when the PCA frame is unstable.
enum class BindingMode
{
    Triangle,
    Pca
};

// Stores one cage vertex in a source-triangle frame. u/v are coordinates in the
// two triangle-edge directions; normalOffset is measured along the configured
// triangle normal convention.
struct TriangleFrameBinding
{
    int sourceTriangleIndex = -1;
    double u = 0.0;
    double v = 0.0;
    double normalOffset = 0.0;
};

// Stores a cage vertex in a PCA frame fitted to a stable source-vertex
// neighborhood. referenceProjections fix axis permutation/sign across frames.
struct PcaFrameBinding
{
    std::vector<int> sourceVertexIndices;
    std::array<double, 3> localCoordinates{};
    std::array<std::vector<double>, 3> referenceProjections{};
};

// Complete, serializable binding for one cage vertex. PCA bindings always carry
// a triangle-frame fallback for keyframes whose PCA neighborhood degenerates.
struct CageBinding
{
    BindingMode mode = BindingMode::Triangle;
    TriangleFrameBinding triangle;
    PcaFrameBinding pca;
};

// Optional buildCage(...) mode that returns exactly one tetrahedron enclosing all source mesh
// vertices.
// The generated cage still participates in the normal downstream API: bindings, embedded-surface
// samples, clipped mini-mesh export, refinement, and per-tet diagnostics all see a normal
// TetCageMesh with four vertices and one tet. Empty-tet culling, regular grid cell counts, and
// rest-cage compaction are bypassed in this mode because there is no grid to cull or compact.
struct SingleTetCageOptions
{
    bool enabled = false;
    SingleTetConstructionMethod method = SingleTetConstructionMethod::Optimize;

    // Forces the face opposite cage vertex 0 to be horizontal at the minimum
    // source-space Y coordinate. The other three cage vertices lie exactly in
    // that plane and the fourth vertex lies above it. This is useful when the
    // single tet should sit on a known ground/support plane.
    bool constrainBaseFaceToMinimumYPlane = false;

    bool shrinkToMeshVertices = false;
    int shrinkPasses = 3;
    double containmentTolerance = 1.0e-8;
};


// Configures the geometric compaction pass run by buildCage(...).
// Compaction is deliberately frame-0-only. Later cage keyframes are deformations of the compacted
// rest cage, so bindings, embedded samples, final mini-mesh clipping, optimization, and diagnostics
// are all built after this pass.
struct CageCompactionOptions
{
    bool enabled = false;
    CompactionCandidateMode candidateMode = CompactionCandidateMode::ConservativeContact;

    // Number of CPU worker threads for graph-colored candidate evaluation.
    // 0 follows the same automatic thread policy as CageBuildOptions::threadCount.
    int threadCount = 0;

    // Padding added around the occupied non-augmented scratch surface bounds in
    // each candidate one-ring. 0 selects an automatic scale of about 1% of mean
    // tet edge length.
    float occupiedBoundsPadding = 0.0f;

    // Maximum per-axis move as a fraction of the mean tet edge length.
    float maxMoveFraction = 0.50f;

    // Affected tets must keep at least this fraction of their original absolute
    // signed volume magnitude.
    float minVolumeRatio = 0.20f;

    // Affected tets must keep min altitude / max edge above this value.
    float minAltitudeRatio = 1.0e-4f;

    // Barycentric slack for the scratch-vertex containment test. 0 uses
    // an automatic scale-dependent value.
    float containmentEpsilon = 0.0f;

    // Area-growth tolerance for the no-new-source-triangle-area test. 0 uses an
    // automatic scale-dependent value.
    float areaGainTolerance = 0.0f;

    // Number of binary-search iterations used to find the largest safe scalar
    // fraction of a proposed axis move.
    int binarySearchIterations = 18;

    // When true, CageBuildResult::preCompactionCage is populated so callers can
    // write a v/f/t snapshot before shrinkage.
    bool storePreCompactionCage = false;
};

// Diagnostic output from buildCage(...) when compaction is enabled.
// These counters are intentionally detailed because cage shrinkage is a conservative geometric
// pass. Rejection counts help distinguish too much padding, too strict no-new-area validation, and
// tet-quality problems.
struct CageCompactionStats
{
    bool enabled = false;
    CompactionCandidateMode candidateMode = CompactionCandidateMode::ConservativeContact;

    std::size_t scratchClippedTetCount = 0;
    std::size_t scratchClippedVertexCount = 0;
    std::size_t scratchAreaRecordCount = 0;

    std::size_t candidateCount = 0;
    std::size_t acceptedMoveCount = 0;

    std::size_t createdSplitCopies = 0;
    std::size_t weldedSplitCopies = 0;
    std::size_t keptMovedSplitCopies = 0;

    std::size_t rejectedContainment = 0;
    std::size_t rejectedNewArea = 0;
    std::size_t rejectedOrientation = 0;
    std::size_t rejectedVolume = 0;
    std::size_t rejectedShape = 0;
    std::size_t rejectedNonFinite = 0;

    float maxAcceptedMove = 0.0f;
    float averageAcceptedMove = 0.0f;
    float minFinalVolumeRatio = 1.0f;
    float maxFinalVolumeRatio = 1.0f;
    float minFinalAltitudeRatio = 1.0f;

    bool hasPreCompactionCage = false;
};

// Controls exact-count regular-grid construction and optional binding creation.
// initialGrid specifies the total padded-grid cell counts along X/Y/Z. Static cage users can leave
// buildBindings false; keyframe workflows enable it and choose triangle or PCA bindings.
struct CageBuildOptions
{
    InitialGridOptions initialGrid;
    bool keepEmptyTets = false;
    bool unitTriangleNormal = true;
    // Disabled by default so buildCage(mesh, options) only builds the static cage.
    // Set true before calling buildCage when the returned bindings will be used by
    // deformCageVertices(...) for keyframe deformation.
    BindingMode bindingMode = BindingMode::Triangle;
    // Number of nearest source vertices used when bindingMode is PCA.
    // Must be at least 3. Default: 10.
    int pcaNeighborCount = 10;
    bool buildBindings = false;

    // Number of worker threads used by expensive API loops.
    // 0 = use std::thread::hardware_concurrency(), 1 = single-threaded, N > 1 = up to N threads.
    int threadCount = 0;

    // Optional single-tetrahedron cage builder. When enabled, buildCage(...)
    // skips the regular grid, empty-tet culling, and compaction and returns one
    // bounding tetrahedron around all source mesh vertices.
    SingleTetCageOptions singleTet;

    // Optional frame-0 cage shrink pass. Disabled by default because it changes
    // rest cage geometry and topology before all downstream data is built.
    CageCompactionOptions compaction;

    // Optional original-source triangle ownership filter. Excluded triangles
    // and vertices referenced only by excluded triangles do not participate in
    // cage bounds, culling, compaction, bindings, embedded/optimizer samples,
    // reconstruction diagnostics, or clipped mini-mesh generation.
    TriangleExclusionInput triangleExclusion;
};

// Public tetrahedral cage mesh returned by buildCage and reused by later API calls.
// The tetrahedra vector stores four vertex indices per tet; boundaryTriangles is only for
// visualization/export convenience.
struct TetCageMesh
{
    std::vector<vec3f> vertices;
    // Four indices per tetrahedron.
    std::vector<int> tetrahedra;
    // Three indices per visualization triangle. Contains boundary faces only.
    std::vector<int> boundaryTriangles;
    int nx = 0;
    int ny = 0;
    int nz = 0;

    // Optional original-source-triangle exclusion mask attached by buildCage.
    // Downstream embedding and clipping helpers honor this mask automatically.
    // It is preserved by refineCageBySplittingTets(...).
    std::vector<unsigned char> sourceTriangleExcluded;

    // Optional deformation-region ownership written by
    // separateDeformingRegionsForKeyframes(...).  Every source-triangle ID is
    // in the original TriangleMesh domain. Empty arrays allow unrestricted
    // bindings.  The CSR records are retained on the cage so a
    // later binding rebuild cannot accidentally attach a duplicated limb
    // vertex to a nearby, independently moving surface sheet. Embedded and
    // augmented clipping use the separate per-tet one-face halo below,
    // retaining ordinary face-neighbor padding without allowing a remote
    // torso connection to merge two locally separated limbs.
    std::vector<int> vertexSourceTriangleOffsets;
    std::vector<int> vertexSourceTriangleIndices;
    // Exact positive-area source ownership at the time region separation was
    // analyzed. These records are used for binding/source candidate domains.
    std::vector<int> tetSourceTriangleOffsets;
    std::vector<int> tetSourceTriangleIndices;

    // Per-tet augmented-clipping allowlists. Each entry is the tet's exact
    // ownership plus the exact ownership of only its current full-index-shared
    // face neighbors. A copied cut face is intentionally absent from that
    // one-ring, even when both limbs reconnect elsewhere in the cage.
    std::vector<int> tetClippingSourceTriangleOffsets;
    std::vector<int> tetClippingSourceTriangleIndices;

    // Persistent deformation-cut audit metadata. The split-root array has one
    // entry per final cage vertex. Vertices that are copies of one another have
    // the same root; ordinary vertices map to themselves in the separation
    // input's pre-cut vertex domain.
    std::vector<int> deformationRegionVertexSplitRoot;
    std::vector<DeformationRegionCutFace> deformationRegionCutFaces;
};

// Reports how clipping-based empty-tet culling changed the cage size.
// Useful for diagnostics and for understanding how many regular-grid tets actually intersect the
// input surface.
struct TetCullStats
{
    std::size_t inputVertices = 0;
    std::size_t outputVertices = 0;
    std::size_t inputTets = 0;
    std::size_t outputTets = 0;
};

// Reports how cage-vertex binding construction was distributed between triangle and PCA bindings.
// PCA workflows can inspect fallback counts to detect neighborhoods that were degenerate or too
// small.
struct BindingBuildStats
{
    std::size_t triangleBindings = 0;
    std::size_t pcaBindings = 0;
    std::size_t pcaSourceFallbacks = 0;
    std::size_t regionRestrictedBindings = 0;
    std::size_t missingRegionDomainFallbacks = 0;
};

// Controls clipping of the source surface into per-tetrahedron mini-meshes.
// The outward plane offset is used only for augmented export clipping; embedded optimization
// samples use the non-augmented cage.
struct ClipOptions
{
    // Absolute object-space distance. Each tetrahedron clipping plane is moved by
    // this distance along its outward-facing unit normal only for clipping.
    float outwardPlaneOffset = 2.5e-6f;
    bool includeEmptyTets = true;

    // Number of worker threads used by per-tetrahedron clipping and optional
    // post-clipping OMM rebaking. 0 = use hardware_concurrency(), 1 = serial.
    int threadCount = 0;

#if defined(TETCAGEAPI_ENABLE_OMM)
    // Optional original-source-triangle OMM metadata. Empty input performs no
    // OMM work and returns the ordinary clipping output.
    CpuSourceBlasOmmView sourceOpacityMicromaps;

    // Conservative child rebaking and deterministic batching options.
    OpacityMicromapClipOptions opacityMicromaps;
#endif
    // Optional source-triangle (u,v) for every exported clipped vertex, independent
    // of OMM. Disabled leaves the output vector empty. Original corner weights
    // are (1-u-v,u,v), in the original source index-buffer order.
    bool outputSourceTriangleBarycentrics2D = false;

};

// Controls per-keyframe cage deformation from stored bindings.
// The normal-frame option must match the binding construction convention for triangle fallback
// evaluation.
struct DeformOptions
{
    bool unitTriangleNormal = true;

    // Number of worker threads used by per-cage-vertex deformation.
    // 0 = use std::thread::hardware_concurrency(), 1 = single-threaded.
    int threadCount = 0;
};

// Selects whether a batch of keyframes is parallelized over cage vertices or over keyframes.
// The choice matters because moderate cages may not expose enough vertex-level work to fill all CPU
// cores.
enum class DeformBatchParallelism
{
    // Process keyframes sequentially and parallelize each keyframe over cage vertices.
    CageVertices,
    // Process keyframes in parallel and evaluate each keyframe with one deformation thread.
    Keyframes
};

// Options for deforming many keyframes with one API call.
// This mirrors DeformOptions and adds a scheduling policy for CPU parallelism.
struct DeformBatchOptions
{
    bool unitTriangleNormal = true;
    int threadCount = 0;
    DeformBatchParallelism parallelism = DeformBatchParallelism::CageVertices;
};

// Stores the output cage vertices and diagnostics for one deformed keyframe.
// Tet connectivity is unchanged from the source cage, so only deformed vertices need to be carried
// per frame.
struct DeformedCageKeyframe
{
    std::vector<vec3f> vertices;
    std::size_t pcaEvaluationFallbacks = 0;
};

// Holds the clipped mini-mesh produced for one tetrahedron.
// Entries can be rendered independently or merged while retaining tet ownership.
struct ClippedTetMesh
{
    int tetIndex = -1;
    TriangleMesh mesh;
    std::size_t fragmentCount = 0;

    // One original source triangle ID per output triangle in mesh.indices.
    // This remains in the original unfiltered source domain even when clipping
    // operates on a compact active mesh.
    std::vector<int> sourceTriangleForTriangle;

#if defined(TETCAGEAPI_ENABLE_OMM)
    // Optional original-source barycentric map for each local vertex. Populated
    // only when OMM input is enabled and outputSourceTriangleBarycentrics is set.
    std::vector<vec3f> sourceTriangleBarycentrics;

    // Portable CPU OMM array data, logical references, geometry partitions, and
    // diagnostics for this mini-mesh. Empty OMM input leaves enabled false.
    ClippedTetOpacityMicromapData opacityMicromaps;
#endif
    // Optional one (u,v) pair per local vertex, populated only when
    // outputSourceTriangleBarycentrics2D is enabled. For a clipped triangle,
    // sourceTriangleForTriangle supplies its original source triangle ID.
    // p=(1-u-v)*p0+u*p1+v*p2, using that triangle's original input corner order.
    // Fan triangles can share vertices; different source triangles are not welded.
    // Empty for disabled output or an empty mini-mesh. Available without OMM.
    std::vector<std::array<float, 2>> sourceTriangleBarycentrics2D;

};

// Represents one clipped source-surface vertex embedded in a tetrahedron and linked to the
// high-resolution source mesh.
// It stores both tet barycentrics and source-triangle barycentrics, enabling
// correspondence-preserving cage refinement without closest-point searches.
struct EmbeddedTetVertex
{
    // Position of the clipped source-surface vertex in frame 0.
    vec3f position;

    // Barycentric coordinates with respect to the four vertices of cageVertex[].
    // Recombine these coordinates with any deformed cage keyframe to get the
    // low-resolution/reconstructed position for this embedded sample.
    vec4f barycentric;
    std::array<int, 4> cageVertex = { { -1, -1, -1, -1 } };

    // Exact source correspondence carried through triangle clipping.
    // sourceTriangleIndex addresses TriangleMesh::indices / 3 in the original
    // unclipped source mesh. sourceTriangleBarycentric is flat barycentric
    // coordinates on that source triangle and is reused on matching-topology
    // target keyframes to evaluate the high-resolution target point.
    int sourceTriangleIndex = -1;
    vec3f sourceTriangleBarycentric;
};

// Stores the embedded clipped-surface fragments for one tetrahedron.
// The mesh topology is local to the clipped fragments while every vertex still references the
// global cage tet and source triangle.
struct EmbeddedTetMesh
{
    int tetIndex = -1;
    std::vector<EmbeddedTetVertex> vertices;
    // Three indices per triangle. Indices address vertices in this EmbeddedTetMesh.
    std::vector<int> indices;
    std::size_t fragmentCount = 0;
};

// Collection of all embedded per-tet surface fragments used by reconstruction statistics and
// refinement.
// This is the static correspondence data built from frame 0 and reused for every keyframe.
struct EmbeddedTetSurface
{
    std::vector<EmbeddedTetMesh> tetMeshes;
    std::size_t vertexCount = 0;
    std::size_t triangleCount = 0;
};

// Summarizes distances between tet-reconstructed samples and their linked keyframe surface points.
struct EmbeddedSurfaceDistanceStats
{
    std::size_t sampleCount = 0;
    double minDistance = 0.0;
    double maxDistance = 0.0;
    double averageDistance = 0.0;
    double rmsDistance = 0.0;
    double meanSquaredDistance = 0.0;
};

// Carries per-tetrahedron reconstruction errors for diagnostics and heat maps.
// The vector index is the tetrahedron index used by TetCageMesh::tetrahedra / 4. Empty tets or tets
// with no embedded clipped-surface samples report sampleCount == 0.
struct EmbeddedSurfacePerTetDistanceStats
{
    std::vector<EmbeddedSurfaceDistanceStats> perTet;
};

// Reports whether an animated or rest-pose cage contains inverted, collapsed, or poorly shaped
// tetrahedra.
// The renderer and the instance-transform DXR sample require non-degenerate tetrahedra. These
// diagnostics validate cage quality across the complete generated keyframe sequence, not only
// frame 0.
struct TetQualityStats
{
    std::size_t tetCount = 0;
    std::size_t invertedTetCount = 0;
    std::size_t degenerateTetCount = 0;
    double minSignedVolume6 = 0.0;
    double minAbsVolume6 = 0.0;
    double maxAbsVolume6 = 0.0;
    double minVolumeRatioToReference = 1.0;
    double minAltitudeOverMaxEdge = 1.0;
    double maxEdgeLength = 0.0;
};

// Lets applications audit whether binding/refinement generated valid tetrahedra over the whole
// animation.
// aggregate is the worst-case/minimum-quality summary over all frames.
struct AnimatedTetQualityStats
{
    std::vector<TetQualityStats> perFrame;
    TetQualityStats aggregate;
};

// Selects the first-order optimizer used for cage-keyframe refinement.
// Adam follows [KingmaBa2015]; AdamW adds decoupled weight decay [LoshchilovHutter2019].
// SGD-momentum is also available for comparison and debugging.
enum class CageOptimizerType
{
    AdamW,
    Adam,
    SgdMomentum
};

// Controls CPU and GPU cage refinement.
// Learning-rate scaling, regularization weights, best-cage tracking, and stochastic batch settings
// are all configured here.
struct CageOptimizationOptions
{
    int iterations = 500;
    // 0 or a value greater than the embedded sample count means full-batch.
    int batchSize = 4096;
    int threadCount = 0;

    CageOptimizerType optimizer = CageOptimizerType::AdamW;

    // Relative step size used by default. The effective object-space optimizer
    // step is learningRate * diagonal(target keyframe bounding box). This makes
    // the default optimizer behavior less dependent on whether the input mesh is
    // modeled in meters, centimeters, or arbitrary normalized units.
    float learningRate = 1.0e-3f;

    // Optional absolute object-space override. Set useAbsoluteLearningRate=true
    // to ignore the bounding-box scaling above and use absoluteLearningRate
    // directly as the optimizer step size. This is useful for fixed object-space
    // step sizes or applications that already normalize model scale.
    bool useAbsoluteLearningRate = false;
    float absoluteLearningRate = 1.0e-3f;

    float beta1 = 0.9f;
    float beta2 = 0.999f;
    float epsilon = 1.0e-8f;
    // AdamW applies decoupled decay to displacement from the starting cage,
    // not to absolute world coordinates [LoshchilovHutter2019].
    float weightDecay = 1.0e-4f;

    float dataWeight = 1.0f;
    // Anchor to the initial cage supplied for this keyframe. In the refinement
    // workflow this initial cage is normally produced by triangle/PCA bindings.
    // No inter-frame temporal regularization is applied by the optimizer.
    float anchorWeight = 0.05f;
    float edgeLengthWeight = 0.01f;
    float volumeWeight = 0.01f;
    float laplacianWeight = 0.01f;

    // Optional normal-error diagnostic weight. The cage representation follows
    // [GruenEtAl2026]. The analytic optimizer gradient remains position-only;
    // diagnostic helpers may include this weight in a combined quality measure.
    float normalWeight = 0.0f;

    // Optional least-squares-style initialization before Adam/AdamW. For a fixed
    // keyframe, the position data term is linear in cage vertex positions. This
    // block-Jacobi initializer solves a diagonalized normal-equation system for a
    // few iterations, providing a better starting cage for the nonlinear regularized
    // optimizer.
    bool leastSquaresInitialization = false;
    int leastSquaresInitializationIterations = 8;
    float leastSquaresInitializationAnchorWeight = 0.05f;

    // Optional propagation for cage vertices that receive little or no direct
    // embedded-surface sample influence. It smooths displacement from constrained
    // neighboring cage vertices, following the unconstrained-weight propagation
    // described in [LutonTricard2026].
    bool propagateUnconstrainedVertices = false;
    int unconstrainedPropagationIterations = 16;
    float unconstrainedVertexWeightThreshold = 1.0e-8f;

    // Optional optimizer safeguards. Gradient clipping is applied before Adam/SGD
    // moment updates; max-step clamping limits the final per-vertex displacement
    // applied in a single optimizer iteration. Both relative values are scaled by
    // the target keyframe bounding-box diagonal. A value of zero disables the clamp.
    float gradientClipRelative = 0.0f;
    float maxStepRelative = 0.0f;

    // Track the best full-data reconstruction error seen during optimization and
    // return that cage instead of the last stochastic update. This is a useful
    // guardrail because mini-batch SGD/Adam can fluctuate even when the overall
    // trend is good. Set false only when you explicitly want the last iterate.
    bool keepBestCage = true;
    int bestCageCheckInterval = 1;

    // Optional stochastic sampling policy shared by the portable CPU optimizer
    // and the D3D12 backend. When enabled for a mini-batch run, batches are
    // biased toward tetrahedra whose embedded samples currently have high
    // reconstruction error, while a uniform fraction is still drawn from the
    // whole surface to keep the optimization from ignoring easy regions.
    bool prioritizeHighErrorTets = false;
    int priorityRefreshInterval = 50;
    float priorityUniformFraction = 0.30f;
    float priorityAlpha = 0.75f;
    float prioritySampleCountPower = 0.50f;

    std::uint32_t randomSeed = 1337u;
};

// Reports loss and progress information returned by the cage optimizer.
// The stats distinguish initial, final, and best losses so callers can tell whether best-cage
// tracking rejected a worse iterate.
struct CageOptimizationStats
{
    int iterationsRun = 0;
    std::size_t sampleCount = 0;
    std::size_t embeddedTriangleCount = 0;
    // Number of high-resolution target points evaluated from stored source
    // triangle indices and flat triangle barycentric coordinates.
    std::size_t targetPointEvaluations = 0;

    // Learning-rate diagnostics. learningRateScale is the bounding-box diagonal
    // used to turn a relative learning rate into object units. effectiveLearningRate
    // is the actual step size passed to Adam/AdamW/SGD.
    float learningRateScale = 1.0f;
    float effectiveLearningRate = 0.0f;
    bool usedAbsoluteLearningRate = false;
    bool usedLeastSquaresInitialization = false;
    bool usedUnconstrainedPropagation = false;
    std::size_t weakOrUnconstrainedVertexCount = 0;
    std::size_t gradientClipCount = 0;
    std::size_t stepClipCount = 0;

    float initialDataLoss = 0.0f;
    float initialTotalLoss = 0.0f;

    // If keepBestCage is enabled, finalDataLoss/finalTotalLoss describe the
    // returned cage, which may be an earlier/better iterate rather than the last
    // optimizer state. bestIteration==0 means the input binding cage was best.
    float bestDataLoss = 0.0f;
    float bestTotalLoss = 0.0f;
    int bestIteration = 0;
    float finalDataLoss = 0.0f;
    float finalTotalLoss = 0.0f;
};

// Stores the optimized cage vertices and optimizer diagnostics for one keyframe.
// Connectivity remains identical to the source cage; only vertex positions are optimized.
struct OptimizedCageKeyframe
{
    std::vector<vec3f> vertices;
    CageOptimizationStats stats;
};


// Public result bundle returned by buildCage.
// It contains the cage, optional bindings, and statistics from culling and binding construction.
struct CageBuildResult
{
    TetCageMesh cage;
    std::vector<CageBinding> bindings;
    TetCullStats cullStats;
    BindingBuildStats bindingStats;
    CageCompactionStats compactionStats;
    DeformationRegionSeparationStats deformationRegionSeparationStats;

    // Optional diagnostics populated by the keyframe-region separation entry
    // point. Region IDs are deterministic global vertex-connected component
    // labels but have no cross-build semantic meaning and are not clipping
    // ownership domains. vertexDeformationSplitRoot has one entry per final
    // cage vertex; cut-face records use final tet/vertex indices.
    std::vector<int> tetDeformationRegion;
    std::vector<int> vertexDeformationRegion;
    std::vector<int> vertexDeformationSplitRoot;
    std::vector<DeformationRegionCutFace> deformationRegionCutFaces;

    // Optional geometry-only snapshot of the cage after empty-tet culling but
    // before compaction. Populated only when options.compaction.storePreCompactionCage
    // is true and compaction is enabled.
    TetCageMesh preCompactionCage;

    // Resolved original-domain source ownership and active-domain mappings used
    // for this build.
    TriangleExclusionResult triangleExclusion;
};

// Adaptive keyframe topology uses the reference mesh's fixed vertex/index
// domain. frameCount counts later frames only (the reference is excluded).
// frame(i) returns a borrowed mesh that stays valid until the next frame call;
// a streaming loader may reuse one scratch mesh. No callback/input is retained.
struct KeyframeMeshSequence
{
    std::size_t frameCount = 0;
    std::function<const TriangleMesh&(std::size_t)> frame;
};

enum class AdaptiveKeyframeRefinementStop
{
    Disabled, NoKeyframes, SingleTetrahedron, ErrorTargetReached,
    NoEligibleTets, PassLimit
};
enum class AdaptiveKeyframeRefinementEvent { Started, Evaluated, SplitSelected, Refined };

// Error observations precede the split of this pass. A pass-limit return does
// not add a new final-field evaluation; use the public diagnostics if needed.
struct AdaptiveKeyframeRefinementPass
{
    std::size_t passIndex = 0, sampleCount = 0, selectedTetCount = 0;
    std::size_t inputVertexCount = 0, inputTetCount = 0;
    std::size_t outputVertexCount = 0, outputTetCount = 0;
    double meanSquaredDistance = 0.0, rmsDistance = 0.0, maxDistance = 0.0;
};

// These defaults preserve the builder's opt-in workflow. The split cap counts
// selected parent tets per pass, not final output tets. A top fraction of zero
// retains the existing all-eligible selection semantics, as does one.
struct AdaptiveKeyframeRefinementOptions
{
    int maxPasses = 0;
    double targetRms = 0.0, targetMax = 0.0, splitTopFraction = 0.10;
    std::size_t maxSplitTetsPerPass = 0;
    double normalWeight = 0.0;
    std::function<void(AdaptiveKeyframeRefinementEvent,
        const AdaptiveKeyframeRefinementPass&)> observe;
};

struct AdaptiveKeyframeRefinementResult
{
    CageBuildResult build;
    std::vector<AdaptiveKeyframeRefinementPass> passes;
    AdaptiveKeyframeRefinementStop stop = AdaptiveKeyframeRefinementStop::Disabled;
};

} // namespace TetCageAPI
namespace TetCageAPI
{
namespace detail
{
using core::Vec3;
using core::dot;
using core::cross;
using core::norm2;
using core::norm;
using core::isFinite;
using core::normalizeInPlace;
using core::component;
using core::setComponent;
using core::clamp01;
using core::normalizedThreadCount;
using core::fixedBlockWorkerCount;
using core::runFixedWorkerBlocks;
using core::parallelForRanges;
using core::parallelFor;
using core::AABB;
using core::toVec3;
using core::toVec3f;
using core::toVec3Vector;
using core::toVec3fVector;
using core::SymmetricEigen3;
using core::jacobiEigenDecomposition3;

// Internal compact triangle index record used after public TriangleMesh validation.
// The three entries address ObjMesh::vertices using unsigned integer indices.
struct Triangle
{
    std::array<int, 3> v{};
};

// Internal double-precision mesh representation used by geometry algorithms.
// It converts public float positions into Vec3 while preserving triangle topology.
struct ObjMesh
{
    std::vector<Vec3> vertices;
    std::vector<Triangle> triangles;
};

// Applies the common public tet-index shape check before any routine groups the
// flat index buffer into tetrahedra.
static void validateTetCageIndexCount(const TetCageMesh& cage)
{
    if ((cage.tetrahedra.size() % 4u) != 0u)
    {
        throw std::runtime_error(
            "TetCageMesh.tetrahedra must contain a multiple of four entries.");
    }
}


// Computes the AABB of an internal triangle mesh.
// Cage construction uses this as the starting bounds before adding user padding.
static AABB computeMeshBounds(const ObjMesh& mesh)
{
    AABB b;
    for (const Vec3& p : mesh.vertices)
    {
        b.expand(p);
    }
    return b;
}

// Computes the closest point on a segment to a query point.
// This supports robust handling of degenerate triangles in closest-point helpers.
static Vec3 closestPointOnSegment(const Vec3& p, const Vec3& a, const Vec3& b)
{
    Vec3 ab = b - a;
    double denom = norm2(ab);
    if (denom <= 1e-30) return a;
    double t = clamp01(dot(p - a, ab) / denom);
    return a + t * ab;
}

// Computes the closest point on a triangle with the standard region tests [Ericson2005].
static Vec3 closestPointOnTriangle(const Vec3& p, const Vec3& a, const Vec3& b, const Vec3& c)
{
    Vec3 ab = b - a;
    Vec3 ac = c - a;
    Vec3 n = cross(ab, ac);
    if (norm2(n) <= 1e-30)
    {
        Vec3 p0 = closestPointOnSegment(p, a, b);
        Vec3 p1 = closestPointOnSegment(p, b, c);
        Vec3 p2 = closestPointOnSegment(p, c, a);
        double d0 = norm2(p - p0);
        double d1 = norm2(p - p1);
        double d2 = norm2(p - p2);
        if (d0 <= d1 && d0 <= d2) return p0;
        if (d1 <= d0 && d1 <= d2) return p1;
        return p2;
    }

    // Christer Ericson, Real-Time Collision Detection, closest point on triangle.
    Vec3 ap = p - a;
    double d1 = dot(ab, ap);
    double d2 = dot(ac, ap);
    if (d1 <= 0.0 && d2 <= 0.0) return a;

    Vec3 bp = p - b;
    double d3 = dot(ab, bp);
    double d4 = dot(ac, bp);
    if (d3 >= 0.0 && d4 <= d3) return b;

    double vc = d1 * d4 - d3 * d2;
    if (vc <= 0.0 && d1 >= 0.0 && d3 <= 0.0)
    {
        double v = d1 / (d1 - d3);
        return a + v * ab;
    }

    Vec3 cp = p - c;
    double d5 = dot(ab, cp);
    double d6 = dot(ac, cp);
    if (d6 >= 0.0 && d5 <= d6) return c;

    double vb = d5 * d2 - d1 * d6;
    if (vb <= 0.0 && d2 >= 0.0 && d6 <= 0.0)
    {
        double w = d2 / (d2 - d6);
        return a + w * ac;
    }

    double va = d3 * d6 - d5 * d4;
    if (va <= 0.0 && (d4 - d3) >= 0.0 && (d5 - d6) >= 0.0)
    {
        double w = (d4 - d3) / ((d4 - d3) + (d5 - d6));
        return b + w * (c - b);
    }

    double denom = 1.0 / (va + vb + vc);
    double v = vb * denom;
    double w = vc * denom;
    return a + ab * v + ac * w;
}

// Computes exact squared point-to-triangle distance for one mesh triangle.
// BVH leaves call this after broad-phase pruning has selected candidate triangles.
static double pointTriangleDistanceSquared(const Vec3& p, const ObjMesh& mesh, int triIndex)
{
    const Triangle& t = mesh.triangles[static_cast<std::size_t>(triIndex)];
    const Vec3& a = mesh.vertices[static_cast<std::size_t>(t.v[0])];
    const Vec3& b = mesh.vertices[static_cast<std::size_t>(t.v[1])];
    const Vec3& c = mesh.vertices[static_cast<std::size_t>(t.v[2])];
    Vec3 q = closestPointOnTriangle(p, a, b, c);
    return norm2(p - q);
}

// Thin adapter around the shared AABB hierarchy. Exact point-to-triangle
// distance remains specific to the static/keyframe source mesh representation.
class TriangleBVH
{
public:
    explicit TriangleBVH(const ObjMesh& mesh)
        : mesh_(&mesh), hierarchy_(buildBounds(mesh))
    {
    }

    int nearestTriangle(const Vec3& point, double* outputDistanceSquared = nullptr) const
    {
        return hierarchy_.nearest(
            point,
            [&](int triangleIndex)
            {
                return pointTriangleDistanceSquared(point, *mesh_, triangleIndex);
            },
            outputDistanceSquared);
    }

    void collectOverlappingTriangles(
        const AABB& queryBounds,
        std::vector<int>& output,
        double epsilon = 0.0) const
    {
        hierarchy_.queryOverlaps(queryBounds, output, epsilon);
    }

private:
    const ObjMesh* mesh_ = nullptr;
    core::AabbBvh hierarchy_;

    // Builds one triangle AABB per internal source triangle.
    static std::vector<AABB> buildBounds(const ObjMesh& mesh)
    {
        std::vector<AABB> bounds(mesh.triangles.size());
        for (std::size_t triangleIndex = 0; triangleIndex < mesh.triangles.size(); ++triangleIndex)
        {
            const Triangle& triangle = mesh.triangles[triangleIndex];
            AABB& box = bounds[triangleIndex];
            box.expand(mesh.vertices[static_cast<std::size_t>(triangle.v[0])]);
            box.expand(mesh.vertices[static_cast<std::size_t>(triangle.v[1])]);
            box.expand(mesh.vertices[static_cast<std::size_t>(triangle.v[2])]);
        }
        return bounds;
    }
};

// PCA binding uses the shared point-neighbor hierarchy.
using VertexKdTree = core::PointBvh;

// Static/keyframe topology uses the common four-index tet record.
using Tet = core::IndexTet;

// Internal double-precision tetrahedral cage representation.
// The public TetCageMesh is produced by converting this structure back to float arrays.
struct Cage
{
    std::vector<Vec3> vertices;
    std::vector<Tet> tets;
    int nx = 0;
    int ny = 0;
    int nz = 0;
    AABB bounds;
};

using core::signedTetVolume6;

// Builds the exact shared-vertex Cartesian grid requested by InitialGridOptions.
// Counts apply to the padded active-source AABB, and each rectangular cell is split into six
// consistently oriented tetrahedra.
static Cage buildRegularTetCage(
    const ObjMesh& mesh,
    const InitialGridOptions& initialGrid)
{
    Cage cage;
    const core::CartesianGridLayout layout = core::makeCartesianGridLayout(
        computeMeshBounds(mesh),
        initialGrid);
    cage.bounds = layout.bounds;
    cage.nx = layout.cellsX;
    cage.ny = layout.cellsY;
    cage.nz = layout.cellsZ;

    cage.vertices = core::buildCartesianGridVertices(layout, 1);
    cage.tets = core::buildCartesianGridTets(
        layout,
        core::CartesianTetOrdering::StaticKeyframe,
        1);

    return cage;
}


// Internal half-space plane used for tetrahedron clipping.
// Normals are oriented so inside tests are consistent for tetrahedron faces and augmented clipping
// offsets.
struct ClipPlane
{
    Vec3 normal;
    double offset = 0.0;
};

// Creates one tetrahedron clipping plane with an inside-facing normal.
// The opposite tet vertex is used to orient the plane consistently.
static ClipPlane makeInsideFacingPlane(
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    const Vec3& insidePoint)
{
    Vec3 n = cross(b - a, c - a);
    double len = norm(n);
    if (len <= 1e-30)
    {
        throw std::runtime_error("Degenerate tetrahedron face encountered while building clipping planes.");
    }

    n = n / len;
    if (dot(n, insidePoint - a) < 0.0)
    {
        n = n * -1.0;
    }

    ClipPlane plane;
    plane.normal = n;
    plane.offset = dot(n, a);
    return plane;
}

// Builds the four half-space planes of one tetrahedron.
// Optional outward offsets are applied here for augmented mini-mesh export clipping.
static std::array<ClipPlane, 4> makeTetClipPlanes(
    const std::array<Vec3, 4>& tv,
    double outwardOffset = 0.0)
{
    std::array<ClipPlane, 4> planes;
    // Each plane is one tet face. The normal is flipped so the opposite tet vertex
    // lies in the positive half-space. A point is inside when dot(n, p) - offset >= 0.
    //
    // The stored normal is therefore the inward-facing unit normal of the clipping
    // half-space. The user-requested augmented-tet offset moves the geometric face
    // along the outward-facing unit normal, which is -normal, by outwardOffset:
    //
    //     facePoint' = facePoint + outwardOffset * outwardNormal
    //                = facePoint - outwardOffset * normal
    //
    // In the inside-facing plane equation this is exactly offset -= outwardOffset.
    planes[0] = makeInsideFacingPlane(tv[1], tv[2], tv[3], tv[0]);
    planes[1] = makeInsideFacingPlane(tv[0], tv[3], tv[2], tv[1]);
    planes[2] = makeInsideFacingPlane(tv[0], tv[1], tv[3], tv[2]);
    planes[3] = makeInsideFacingPlane(tv[0], tv[2], tv[1], tv[3]);

    if (outwardOffset != 0.0)
    {
        for (ClipPlane& plane : planes)
        {
            plane.offset -= outwardOffset;
        }
    }

    return planes;
}

// Computes the AABB of a tetrahedron from its four vertices.
// This is used as a cheap broad-phase query box before exact clipping.
static AABB computeTetBounds(const std::array<Vec3, 4>& tv)
{
    AABB b;
    for (const Vec3& p : tv)
    {
        b.expand(p);
    }
    return b;
}

// Solves the intersection point of three planes.
// Tet bounds from arbitrary planes are computed by intersecting plane triples.
static bool intersectThreePlanes(
    const ClipPlane& p0,
    const ClipPlane& p1,
    const ClipPlane& p2,
    Vec3& out)
{
    return core::intersectThreePlaneEquations(
        p0.normal, p0.offset,
        p1.normal, p1.offset,
        p2.normal, p2.offset,
        out);
}

// Computes an AABB for a tetrahedron represented by four clipping planes.
// Augmented plane offsets can change the clipping region without modifying the cage geometry.
static bool computeClipPlaneTetBounds(const std::array<ClipPlane, 4>& planes, AABB& bounds)
{
    // Plane i is opposite tet vertex i. Reconstruct the augmented tet vertices
    // from the intersections of the other three planes, then use those vertices
    // as a tight broad-phase AABB for triangle candidate collection.
    static constexpr int Triples[4][3] = {
        { 1, 2, 3 },
        { 0, 2, 3 },
        { 0, 1, 3 },
        { 0, 1, 2 }
    };

    bounds.reset();
    for (int i = 0; i < 4; ++i)
    {
        Vec3 v;
        if (!intersectThreePlanes(
            planes[Triples[i][0]],
            planes[Triples[i][1]],
            planes[Triples[i][2]],
            v))
        {
            return false;
        }
        bounds.expand(v);
    }

    return true;
}

// Computes the longest edge length of one tetrahedron.
// The clipping epsilon scales from this value to remain stable across model sizes.
static double maxTetEdgeLength(const std::array<Vec3, 4>& tv)
{
    double maxLen2 = 0.0;
    for (int i = 0; i < 4; ++i)
    {
        for (int j = i + 1; j < 4; ++j)
        {
            maxLen2 = std::max(maxLen2, norm2(tv[static_cast<std::size_t>(i)] - tv[static_cast<std::size_t>(j)]));
        }
    }
    return std::sqrt(maxLen2);
}

// Clips one triangle against the four tet half-spaces.
static bool clipTriangleToPlanes(
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    const std::array<ClipPlane, 4>& planes,
    double clipEps,
    std::vector<Vec3>& polygon,
    std::vector<Vec3>& scratch)
{
    return core::clipTriangleToHalfSpaces(
        a, b, c, planes, clipEps,
        [](const ClipPlane& plane, const Vec3& point)
        {
            return dot(plane.normal, point) - plane.offset;
        },
        [](const Vec3& p0, const Vec3& p1, double t)
        {
            return p0 + (p1 - p0) * t;
        },
        polygon, scratch);
}

// Returns twice the area of a geometry-only clipped polygon.
static double polygonDoubledArea(const std::vector<Vec3>& polygon)
{
    return core::polygonDoubledArea(
        polygon,
        [](const Vec3& point) -> const Vec3& { return point; });
}

// Tests whether a triangle leaves a non-zero fragment inside a tetrahedron.
// Empty-tet culling calls this without needing to allocate a full output mini-mesh.
static bool triangleSurvivesTetClipping(
    const Vec3& a,
    const Vec3& b,
    const Vec3& c,
    const std::array<ClipPlane, 4>& planes,
    double clipEps,
    double areaEps,
    std::vector<Vec3>& poly,
    std::vector<Vec3>& tmp)
{
    if (!clipTriangleToPlanes(a, b, c, planes, clipEps, poly, tmp))
    {
        return false;
    }

    return polygonDoubledArea(poly) > areaEps;
}

// Determines whether a tet intersects any source triangle fragment.
// The function combines BVH candidate lookup with exact clipping for empty-tet culling.
static bool tetContainsSourceTriangleFragment(
    const Tet& tet,
    const Cage& cage,
    const ObjMesh& mesh,
    const TriangleBVH& triangleBVH,
    std::vector<int>& candidateTriangles,
    std::vector<Vec3>& polygon,
    std::vector<Vec3>& clipScratch)
{
    std::array<Vec3, 4> tv = {
        cage.vertices[static_cast<std::size_t>(tet.v[0])],
        cage.vertices[static_cast<std::size_t>(tet.v[1])],
        cage.vertices[static_cast<std::size_t>(tet.v[2])],
        cage.vertices[static_cast<std::size_t>(tet.v[3])]
    };

    AABB tetBounds = computeTetBounds(tv);
    double edgeLen = std::max(maxTetEdgeLength(tv), 1e-30);
    double clipEps = std::max(edgeLen * 1e-12, 1e-15);
    double areaEps = std::max(edgeLen * edgeLen * 1e-18, 1e-30);

    triangleBVH.collectOverlappingTriangles(tetBounds, candidateTriangles, clipEps);
    if (candidateTriangles.empty())
    {
        return false;
    }

    std::array<ClipPlane, 4> planes = makeTetClipPlanes(tv);

    for (int triIndex : candidateTriangles)
    {
        const Triangle& tri = mesh.triangles[static_cast<std::size_t>(triIndex)];
        const Vec3& a = mesh.vertices[static_cast<std::size_t>(tri.v[0])];
        const Vec3& b = mesh.vertices[static_cast<std::size_t>(tri.v[1])];
        const Vec3& c = mesh.vertices[static_cast<std::size_t>(tri.v[2])];

        if (triangleSurvivesTetClipping(
                a, b, c, planes, clipEps, areaEps, polygon, clipScratch))
        {
            return true;
        }
    }

    return false;
}

// Removes cage vertices that are no longer referenced after tet culling.
// Tet indices are remapped so downstream API outputs remain dense and compact.
static void compactCageVertices(
    Cage& cage,
    std::vector<int>* persistentSplitRoots = nullptr)
{
    if (persistentSplitRoots && persistentSplitRoots->size() != cage.vertices.size())
        throw std::runtime_error(
            "Persistent deformation split lineage does not match cage vertices before compaction.");
    const std::uint32_t unused = std::numeric_limits<std::uint32_t>::max();
    std::vector<std::uint32_t> remap(cage.vertices.size(), unused);
    std::vector<Vec3> compactVertices;
    compactVertices.reserve(cage.vertices.size());
    std::vector<int> compactSplitRoots;
    if (persistentSplitRoots) compactSplitRoots.reserve(cage.vertices.size());

    for (Tet& tet : cage.tets)
    {
        for (std::uint32_t& idx : tet.v)
        {
            std::uint32_t& mapped = remap[static_cast<std::size_t>(idx)];
            if (mapped == unused)
            {
                if (compactVertices.size() > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()))
                {
                    throw std::runtime_error("Compacted cage still exceeds 32-bit index range.");
                }
                mapped = static_cast<std::uint32_t>(compactVertices.size());
                compactVertices.push_back(cage.vertices[static_cast<std::size_t>(idx)]);
                if (persistentSplitRoots)
                    compactSplitRoots.push_back(
                        (*persistentSplitRoots)[static_cast<std::size_t>(idx)]);
            }
            idx = mapped;
        }
    }

    cage.vertices.swap(compactVertices);
    if (persistentSplitRoots) persistentSplitRoots->swap(compactSplitRoots);
}

// Deletes tets that contain no clipped source-surface fragment.
// This turns the padded regular grid into a surface-following cage while preserving shared
// vertices.
static TetCullStats cullEmptyTetsByTriangleClipping(
    Cage& cage,
    const ObjMesh& mesh,
    int threadCount)
{
    TetCullStats stats;
    stats.inputVertices = cage.vertices.size();
    stats.inputTets = cage.tets.size();

    TriangleBVH triangleBVH(mesh);
    std::vector<unsigned char> keep(cage.tets.size(), 0u);

    struct CullScratch
    {
        std::vector<int> candidates;
        std::vector<Vec3> polygon, clip;
    };
    core::parallelForDynamicWithScratch(
        0u, cage.tets.size(), threadCount, [] { return CullScratch{}; },
        [&](std::size_t i, CullScratch& scratch)
        {
            if (tetContainsSourceTriangleFragment(
                    cage.tets[i], cage, mesh, triangleBVH,
                    scratch.candidates, scratch.polygon, scratch.clip))
            {
                keep[i] = 1u;
            }
        });

    std::vector<Tet> keptTets;
    keptTets.reserve(cage.tets.size());
    for (std::size_t i = 0; i < cage.tets.size(); ++i)
    {
        if (keep[i])
        {
            keptTets.push_back(cage.tets[i]);
        }
    }

    cage.tets.swap(keptTets);
    if (cage.tets.empty())
    {
        throw std::runtime_error("Triangle clipping removed every tetrahedron. Check that the source OBJ contains non-degenerate triangles.");
    }

    compactCageVertices(cage);
    stats.outputVertices = cage.vertices.size();
    stats.outputTets = cage.tets.size();
    return stats;
}


// Internal binding algorithms operate directly on the public records so build
// results can be inspected or serialized without an opaque implementation member.
using TriangleBinding = TriangleFrameBinding;
using PcaProjectionPattern = std::array<std::vector<double>, 3>;
using PcaBinding = PcaFrameBinding;
using Binding = CageBinding;

// Internal orthonormal PCA frame reconstructed from one source neighborhood.
struct PcaFrame
{
    Vec3 origin;
    std::array<Vec3, 3> axes{};
};


// Encodes a cage vertex in the local frame of a source triangle.
// The triangle edge basis plus normal basis is later evaluated on matching keyframe triangles.
static TriangleBinding makeTriangleBinding(const Vec3& p, const ObjMesh& mesh, int triangleIndex, bool unitNormal)
{
    const Triangle& tri = mesh.triangles[static_cast<std::size_t>(triangleIndex)];
    const Vec3& a = mesh.vertices[static_cast<std::size_t>(tri.v[0])];
    const Vec3& b = mesh.vertices[static_cast<std::size_t>(tri.v[1])];
    const Vec3& c = mesh.vertices[static_cast<std::size_t>(tri.v[2])];

    Vec3 e1 = b - a;
    Vec3 e2 = c - a;
    Vec3 n = cross(e1, e2);
    double n2 = norm2(n);
    if (n2 <= 1e-30)
    {
        throw std::runtime_error("Cannot bind to a degenerate nearest triangle. Remove degenerate faces or remesh the source object.");
    }

    if (unitNormal)
    {
        n = n / std::sqrt(n2);
        n2 = 1.0;
    }

    Vec3 ap = p - a;
    double w = dot(ap, n) / n2;
    Vec3 projected = ap - w * n;

    double d00 = dot(e1, e1);
    double d01 = dot(e1, e2);
    double d11 = dot(e2, e2);
    double d20 = dot(projected, e1);
    double d21 = dot(projected, e2);
    double denom = d00 * d11 - d01 * d01;
    if (std::fabs(denom) <= 1e-30)
    {
        throw std::runtime_error("Cannot compute coordinates in a degenerate triangle frame.");
    }

    TriangleBinding binding;
    binding.sourceTriangleIndex = triangleIndex;
    binding.u = (d11 * d20 - d01 * d21) / denom;
    binding.v = (d00 * d21 - d01 * d20) / denom;
    binding.normalOffset = w;
    return binding;
}

// Reconstructs a cage vertex from a stored triangle binding on a keyframe mesh.
// The same triangle index and local coordinates are reused across all keyframes.
static Vec3 evaluateTriangleBinding(const TriangleBinding& binding, const ObjMesh& mesh, bool unitNormal)
{
    const Triangle& tri = mesh.triangles[static_cast<std::size_t>(binding.sourceTriangleIndex)];
    const Vec3& a = mesh.vertices[static_cast<std::size_t>(tri.v[0])];
    const Vec3& b = mesh.vertices[static_cast<std::size_t>(tri.v[1])];
    const Vec3& c = mesh.vertices[static_cast<std::size_t>(tri.v[2])];

    Vec3 e1 = b - a;
    Vec3 e2 = c - a;
    Vec3 n = cross(e1, e2);
    double n2 = norm2(n);
    if (n2 <= 1e-30)
    {
        // Last-resort fallback for a deformed frame that became degenerate.
        // It preserves the in-plane affine component and drops the normal offset.
        return a + binding.u * e1 + binding.v * e2;
    }

    if (unitNormal)
    {
        n = n / std::sqrt(n2);
    }

    return a + binding.u * e1 + binding.v * e2 + binding.normalOffset * n;
}


// Fits a raw PCA frame to a local source neighborhood [Pearson1901] [Hotelling1933].
// The frame is rejected when the neighborhood is too small or numerically degenerate.
static bool computePcaFrameRaw(
    const ObjMesh& mesh,
    const std::vector<int>& vertexIndices,
    PcaFrame& frame)
{
    if (vertexIndices.size() < 3u)
    {
        return false;
    }

    Vec3 centroid;
    for (int index : vertexIndices)
    {
        if (index < 0 || index >= static_cast<int>(mesh.vertices.size()))
        {
            return false;
        }
        centroid += mesh.vertices[static_cast<std::size_t>(index)];
    }
    const double neighborCount = static_cast<double>(vertexIndices.size());
    centroid = centroid / neighborCount;

    double covariance[3][3] = {
        { 0.0, 0.0, 0.0 },
        { 0.0, 0.0, 0.0 },
        { 0.0, 0.0, 0.0 }
    };

    double totalVariance = 0.0;
    for (int index : vertexIndices)
    {
        Vec3 r = mesh.vertices[static_cast<std::size_t>(index)] - centroid;
        totalVariance += norm2(r);
        covariance[0][0] += r.x * r.x;
        covariance[0][1] += r.x * r.y;
        covariance[0][2] += r.x * r.z;
        covariance[1][1] += r.y * r.y;
        covariance[1][2] += r.y * r.z;
        covariance[2][2] += r.z * r.z;
    }

    if (!std::isfinite(totalVariance) || totalVariance <= 1e-30)
    {
        return false;
    }

    const double invCount = 1.0 / neighborCount;
    covariance[0][0] *= invCount;
    covariance[0][1] *= invCount;
    covariance[0][2] *= invCount;
    covariance[1][1] *= invCount;
    covariance[1][2] *= invCount;
    covariance[2][2] *= invCount;
    covariance[1][0] = covariance[0][1];
    covariance[2][0] = covariance[0][2];
    covariance[2][1] = covariance[1][2];

    SymmetricEigen3 eigen;
    if (!jacobiEigenDecomposition3(covariance, eigen))
    {
        return false;
    }

    // Require at least a stable 2D PCA neighborhood. The third axis can still be
    // the zero-variance normal of a planar local patch, but a line-like or
    // coincident vertex set does not define a useful 3-axis frame.
    double varianceEps = std::max(std::fabs(eigen.values[0]) * 1e-12, 1e-30);
    if (eigen.values[0] <= varianceEps || eigen.values[1] <= varianceEps)
    {
        return false;
    }

    frame.origin = centroid;
    frame.axes = eigen.vectors;
    Vec3 normal = cross(frame.axes[0], frame.axes[1]);
    if (!normalizeInPlace(normal))
    {
        return false;
    }
    if (dot(normal, frame.axes[2]) < 0.0)
    {
        normal = normal * -1.0;
    }
    frame.axes[2] = normal;

    return isFinite(frame.origin) && isFinite(frame.axes[0]) && isFinite(frame.axes[1]) && isFinite(frame.axes[2]);
}

// Projects neighborhood vertices into a PCA frame.
// The pattern is stored so later keyframes can orient the PCA axes consistently.
static PcaProjectionPattern computePcaProjectionPattern(
    const ObjMesh& mesh,
    const std::vector<int>& vertexIndices,
    const PcaFrame& frame)
{
    PcaProjectionPattern pattern{};
    for (int axis = 0; axis < 3; ++axis)
    {
        std::vector<double>& axisPattern = pattern[static_cast<std::size_t>(axis)];
        axisPattern.resize(vertexIndices.size());
        for (std::size_t i = 0; i < vertexIndices.size(); ++i)
        {
            const Vec3& p = mesh.vertices[static_cast<std::size_t>(vertexIndices[i])];
            axisPattern[i] = dot(p - frame.origin, frame.axes[static_cast<std::size_t>(axis)]);
        }
    }
    return pattern;
}

// Computes the norm of a PCA projection pattern vector.
// Used when comparing candidate PCA axis orientations.
static double patternNorm(const std::vector<double>& values)
{
    double s = 0.0;
    for (double v : values)
    {
        s += v * v;
    }
    return std::sqrt(s);
}

// Computes the dot product between two PCA projection patterns.
// Axis matching uses this to choose sign and permutation consistency across frames.
static double patternDot(
    const std::vector<double>& a,
    const std::vector<double>& b)
{
    if (a.size() != b.size())
    {
        return 0.0;
    }

    double s = 0.0;
    for (std::size_t i = 0; i < a.size(); ++i)
    {
        s += a[i] * b[i];
    }
    return s;
}

// Reorders and flips a PCA frame to match the source-frame projection pattern.
// This avoids frame popping when eigenvectors are sign-ambiguous between keyframes.
static bool orientPcaFrameToReference(
    const ObjMesh& mesh,
    const std::vector<int>& vertexIndices,
    const PcaProjectionPattern& referenceProjections,
    PcaFrame& frame)
{
    PcaProjectionPattern candidateProjections = computePcaProjectionPattern(mesh, vertexIndices, frame);

    std::array<double, 3> refNorms{};
    std::array<double, 3> candNorms{};
    for (int i = 0; i < 3; ++i)
    {
        refNorms[static_cast<std::size_t>(i)] = patternNorm(referenceProjections[static_cast<std::size_t>(i)]);
        candNorms[static_cast<std::size_t>(i)] = patternNorm(candidateProjections[static_cast<std::size_t>(i)]);
    }

    const std::array<std::array<int, 3>, 6> permutations = {{
        {{ 0, 1, 2 }},
        {{ 0, 2, 1 }},
        {{ 1, 0, 2 }},
        {{ 1, 2, 0 }},
        {{ 2, 0, 1 }},
        {{ 2, 1, 0 }}
    }};

    double bestScore = -std::numeric_limits<double>::infinity();
    std::array<Vec3, 3> bestAxes{};
    bool found = false;

    for (const auto& perm : permutations)
    {
        for (int signBits = 0; signBits < 8; ++signBits)
        {
            std::array<double, 3> signs = {
                (signBits & 1) ? -1.0 : 1.0,
                (signBits & 2) ? -1.0 : 1.0,
                (signBits & 4) ? -1.0 : 1.0
            };

            std::array<Vec3, 3> axes = {
                frame.axes[static_cast<std::size_t>(perm[0])] * signs[0],
                frame.axes[static_cast<std::size_t>(perm[1])] * signs[1],
                frame.axes[static_cast<std::size_t>(perm[2])] * signs[2]
            };

            if (dot(cross(axes[0], axes[1]), axes[2]) <= 0.0)
            {
                continue;
            }

            double score = 0.0;
            int scoredTerms = 0;
            for (int axis = 0; axis < 3; ++axis)
            {
                int candidateAxis = perm[static_cast<std::size_t>(axis)];
                double denom = refNorms[static_cast<std::size_t>(axis)] * candNorms[static_cast<std::size_t>(candidateAxis)];
                if (denom > 1e-30)
                {
                    double corr = signs[static_cast<std::size_t>(axis)] *
                        patternDot(
                            referenceProjections[static_cast<std::size_t>(axis)],
                            candidateProjections[static_cast<std::size_t>(candidateAxis)]) / denom;
                    score += corr;
                    ++scoredTerms;
                }
            }

            if (scoredTerms < 2)
            {
                continue;
            }

            if (score > bestScore)
            {
                bestScore = score;
                bestAxes = axes;
                found = true;
            }
        }
    }

    if (!found)
    {
        return false;
    }

    frame.axes = bestAxes;
    return true;
}

// Computes a stable PCA frame and optionally aligns it to a reference pattern.
// PCA binding and evaluation both call this higher-level frame builder.
static bool computePcaFrame(
    const ObjMesh& mesh,
    const std::vector<int>& vertexIndices,
    const PcaProjectionPattern* referenceProjections,
    PcaFrame& frame)
{
    if (!computePcaFrameRaw(mesh, vertexIndices, frame))
    {
        return false;
    }

    if (referenceProjections && !orientPcaFrameToReference(mesh, vertexIndices, *referenceProjections, frame))
    {
        return false;
    }

    return true;
}

// Creates a PCA binding for one cage vertex.
// It stores local coordinates plus the reference neighborhood pattern needed for later evaluation.
static bool makePcaBinding(
    const Vec3& p,
    const ObjMesh& mesh,
    const std::vector<int>& vertexIndices,
    PcaBinding& binding)
{
    PcaFrame frame;
    if (!computePcaFrame(mesh, vertexIndices, nullptr, frame))
    {
        return false;
    }

    binding.sourceVertexIndices = vertexIndices;
    binding.referenceProjections = computePcaProjectionPattern(mesh, vertexIndices, frame);

    Vec3 localVector = p - frame.origin;
    binding.localCoordinates = std::array<double, 3>{ {
        dot(localVector, frame.axes[0]),
        dot(localVector, frame.axes[1]),
        dot(localVector, frame.axes[2])
    } };

    return std::isfinite(binding.localCoordinates[0]) &&
        std::isfinite(binding.localCoordinates[1]) &&
        std::isfinite(binding.localCoordinates[2]);
}

// Evaluates a PCA binding on a later keyframe.
// If the PCA frame cannot be reconstructed, callers fall back to the stored triangle binding.
static bool evaluatePcaBinding(const PcaBinding& binding, const ObjMesh& mesh, Vec3& out)
{
    PcaFrame frame;
    if (!computePcaFrame(mesh, binding.sourceVertexIndices, &binding.referenceProjections, frame))
    {
        return false;
    }

    out = frame.origin +
        binding.localCoordinates[0] * frame.axes[0] +
        binding.localCoordinates[1] * frame.axes[1] +
        binding.localCoordinates[2] * frame.axes[2];
    return isFinite(out);
}

// Selects the nearest source vertices for one PCA binding.
// The requested neighbor count is clamped and validated before frame fitting.
static bool nearestPcaVertexSet(
    const VertexKdTree& vertexTree,
    const Vec3& p,
    int pcaNeighborCount,
    std::vector<int>& out,
    core::AabbBvh::NearestKScratch& scratch)
{
    if (pcaNeighborCount < 3)
    {
        return false;
    }

    const std::vector<int>& nearest = vertexTree.nearestVertices(p, pcaNeighborCount, scratch);
    if (nearest.size() != static_cast<std::size_t>(pcaNeighborCount))
    {
        return false;
    }

    out.assign(nearest.begin(), nearest.end());
    return true;
}

// Builds all cage-vertex deformation bindings for the source cage.
// The loop is parallelized and records stats for triangle/PCA usage and fallback cases.
static std::vector<Binding> buildBindings(
    const ObjMesh& firstMesh,
    const Cage& cage,
    BindingMode frameMode,
    bool unitNormal,
    int pcaNeighborCount,
    BindingBuildStats& stats,
    int threadCount,
    const std::vector<std::vector<int>>* sourceTriangleDomains = nullptr)
{
    TriangleBVH triangleBVH(firstMesh);
    VertexKdTree vertexTree(firstMesh.vertices);

    std::vector<Binding> bindings(cage.vertices.size());
    std::atomic<std::size_t> triangleBindings(0u);
    std::atomic<std::size_t> pcaBindings(0u);
    std::atomic<std::size_t> pcaSourceFallbacks(0u);
    std::atomic<std::size_t> regionRestrictedBindings(0u);
    std::atomic<std::size_t> missingRegionDomainFallbacks(0u);

    if (sourceTriangleDomains && sourceTriangleDomains->size() != cage.vertices.size())
    {
        throw std::runtime_error(
            "Region-restricted binding domain count must match the cage vertex count.");
    }

    parallelForRanges(
        cage.vertices.size(),
        threadCount,
        [&](std::size_t begin, std::size_t end)
        {
            std::size_t localTriangleBindings = 0u;
            std::size_t localPcaBindings = 0u;
            std::size_t localPcaSourceFallbacks = 0u;
            std::size_t localRegionRestrictedBindings = 0u;
            std::size_t localMissingRegionDomainFallbacks = 0u;
            core::AabbBvh::NearestKScratch nearestScratch;
            std::vector<int> nearestVertices;
            std::vector<int> candidates;

            for (std::size_t i = begin; i < end; ++i)
            {
                const Vec3& p = cage.vertices[i];
                const std::vector<int>* domain = sourceTriangleDomains
                    ? &(*sourceTriangleDomains)[i]
                    : nullptr;
                int tri = -1;
                if (domain && !domain->empty())
                {
                    double bestDistanceSquared = std::numeric_limits<double>::infinity();
                    for (int candidate : *domain)
                    {
                        if (candidate < 0 ||
                            static_cast<std::size_t>(candidate) >= firstMesh.triangles.size())
                        {
                            throw std::runtime_error(
                                "Region-restricted binding domain contains an invalid source triangle.");
                        }
                        const double distanceSquared = pointTriangleDistanceSquared(
                            p, firstMesh, candidate);
                        if (distanceSquared < bestDistanceSquared ||
                            (distanceSquared == bestDistanceSquared && candidate < tri))
                        {
                            bestDistanceSquared = distanceSquared;
                            tri = candidate;
                        }
                    }
                    ++localRegionRestrictedBindings;
                }
                else
                {
                    tri = triangleBVH.nearestTriangle(p);
                    if (domain) ++localMissingRegionDomainFallbacks;
                }
                if (tri < 0)
                {
                    throw std::runtime_error("Could not find a nearest triangle for a cage vertex.");
                }

                Binding binding;
                binding.mode = BindingMode::Triangle;
                binding.triangle = makeTriangleBinding(p, firstMesh, tri, unitNormal);

                if (frameMode == BindingMode::Pca)
                {
                    nearestVertices.clear();
                    bool foundPcaSource = false;
                    if (domain && !domain->empty())
                    {
                        candidates.clear();
                        candidates.reserve(domain->size() * 3u);
                        for (int sourceTriangle : *domain)
                        {
                            const Triangle& triangle = firstMesh.triangles[
                                static_cast<std::size_t>(sourceTriangle)];
                            candidates.insert(
                                candidates.end(), triangle.v.begin(), triangle.v.end());
                        }
                        std::sort(candidates.begin(), candidates.end());
                        candidates.erase(
                            std::unique(candidates.begin(), candidates.end()), candidates.end());
                        std::sort(
                            candidates.begin(), candidates.end(),
                            [&](int a, int b)
                            {
                                const double da = norm2(
                                    p - firstMesh.vertices[static_cast<std::size_t>(a)]);
                                const double db = norm2(
                                    p - firstMesh.vertices[static_cast<std::size_t>(b)]);
                                return da != db ? da < db : a < b;
                            });
                        if (candidates.size() >= static_cast<std::size_t>(pcaNeighborCount))
                        {
                            candidates.resize(static_cast<std::size_t>(pcaNeighborCount));
                            nearestVertices.assign(candidates.begin(), candidates.end());
                            foundPcaSource = true;
                        }
                    }
                    else
                    {
                        foundPcaSource = nearestPcaVertexSet(
                            vertexTree, p, pcaNeighborCount, nearestVertices, nearestScratch);
                    }
                    if (foundPcaSource &&
                        makePcaBinding(p, firstMesh, nearestVertices, binding.pca))
                    {
                        binding.mode = BindingMode::Pca;
                        ++localPcaBindings;
                    }
                    else
                    {
                        ++localPcaSourceFallbacks;
                        ++localTriangleBindings;
                    }
                }
                else
                {
                    ++localTriangleBindings;
                }

                bindings[i] = std::move(binding);
            }

            triangleBindings.fetch_add(localTriangleBindings, std::memory_order_relaxed);
            pcaBindings.fetch_add(localPcaBindings, std::memory_order_relaxed);
            pcaSourceFallbacks.fetch_add(localPcaSourceFallbacks, std::memory_order_relaxed);
            regionRestrictedBindings.fetch_add(
                localRegionRestrictedBindings, std::memory_order_relaxed);
            missingRegionDomainFallbacks.fetch_add(
                localMissingRegionDomainFallbacks, std::memory_order_relaxed);
        });

    stats.triangleBindings = triangleBindings.load(std::memory_order_relaxed);
    stats.pcaBindings = pcaBindings.load(std::memory_order_relaxed);
    stats.pcaSourceFallbacks = pcaSourceFallbacks.load(std::memory_order_relaxed);
    stats.regionRestrictedBindings =
        regionRestrictedBindings.load(std::memory_order_relaxed);
    stats.missingRegionDomainFallbacks =
        missingRegionDomainFallbacks.load(std::memory_order_relaxed);

    return bindings;
}

// Evaluates one internal binding on a keyframe mesh.
// PCA bindings fall back to triangle bindings if their deformed frame becomes unstable.
static Vec3 evaluateBinding(
    const Binding& binding,
    const ObjMesh& mesh,
    bool unitNormal,
    std::size_t* pcaEvaluationFallbacks)
{
    if (binding.mode == BindingMode::Pca)
    {
        Vec3 p;
        if (evaluatePcaBinding(binding.pca, mesh, p))
        {
            return p;
        }

        if (pcaEvaluationFallbacks)
        {
            ++(*pcaEvaluationFallbacks);
        }
    }

    return evaluateTriangleBinding(binding.triangle, mesh, unitNormal);
}

using FaceKey = core::CanonicalFaceKey;
using FaceKeyHasher = core::CanonicalFaceKeyHash;

// Stores the original oriented face associated with a FaceKey.
// When a face appears only once, the record provides the winding used in boundaryTriangles.
struct FaceRecord
{
    std::array<std::uint32_t, 3> face{};
    int count = 0;
};

// Creates a canonical sorted face key from three cage vertex indices.
// Boundary extraction uses it to count how many tets share each triangular face.
static FaceKey makeFaceKey(std::uint32_t a, std::uint32_t b, std::uint32_t c)
{
    return FaceKey(a, b, c);
}


// Evaluates all cage bindings for one keyframe in internal double precision.
// The public wrappers convert the result back to vec3f arrays.
static std::vector<Vec3> deformCageVerticesInternal(
    const std::vector<Binding>& bindings,
    const ObjMesh& deformedMesh,
    bool unitNormal,
    std::size_t* pcaEvaluationFallbacks = nullptr,
    int threadCount = 0)
{
    if (pcaEvaluationFallbacks)
    {
        *pcaEvaluationFallbacks = 0;
    }

    std::vector<Vec3> out(bindings.size());
    std::atomic<std::size_t> fallbackCount(0u);

    parallelForRanges(
        bindings.size(),
        threadCount,
        [&](std::size_t begin, std::size_t end)
        {
            std::size_t localFallbacks = 0u;
            for (std::size_t i = begin; i < end; ++i)
            {
                std::size_t oneBindingFallbacks = 0u;
                out[i] = evaluateBinding(
                    bindings[i],
                    deformedMesh,
                    unitNormal,
                    pcaEvaluationFallbacks ? &oneBindingFallbacks : nullptr);
                localFallbacks += oneBindingFallbacks;
            }

            if (localFallbacks > 0u)
            {
                fallbackCount.fetch_add(localFallbacks, std::memory_order_relaxed);
            }
        });

    if (pcaEvaluationFallbacks)
    {
        *pcaEvaluationFallbacks = fallbackCount.load(std::memory_order_relaxed);
    }

    return out;
}

} // namespace detail

namespace detail
{

// Validates public mesh topology and attribute sizes.
// The API fails early when indices or attribute arrays are inconsistent.
static void validateTriangleMesh(const TriangleMesh& mesh)
{
    if (mesh.positions.empty())
    {
        throw std::runtime_error("TriangleMesh.positions is empty.");
    }

    if (mesh.indices.empty() || (mesh.indices.size() % 3u) != 0u)
    {
        throw std::runtime_error("TriangleMesh.indices must contain a non-empty multiple of three entries.");
    }

    for (int idx : mesh.indices)
    {
        if (idx < 0 || idx >= static_cast<int>(mesh.positions.size()))
        {
            throw std::runtime_error("TriangleMesh.indices contains an out-of-range vertex index.");
        }
    }

    for (const VertexAttribute& attr : mesh.attributes)
    {
        if (attr.components <= 0)
        {
            throw std::runtime_error("VertexAttribute.components must be positive for attribute '" + attr.name + "'.");
        }

        const std::size_t expected = mesh.positions.size() * static_cast<std::size_t>(attr.components);
        if (attr.values.size() != expected)
        {
            std::ostringstream oss;
            oss << "VertexAttribute '" << attr.name << "' has " << attr.values.size()
                << " scalar values, expected " << expected << ".";
            throw std::runtime_error(oss.str());
        }

        if (attr.postClip == AttributePostProcess::NormalizeVec3 && attr.components != 3)
        {
            throw std::runtime_error("Attribute '" + attr.name + "' requests NormalizeVec3 but does not have exactly 3 components.");
        }
    }
}

// Converts a validated public TriangleMesh into internal double-precision geometry.
// Only positions and triangle topology are needed by most geometric algorithms.
static ObjMesh toInternalMesh(const TriangleMesh& mesh)
{
    validateTriangleMesh(mesh);

    ObjMesh out;
    out.vertices.reserve(mesh.positions.size());
    for (const vec3f& p : mesh.positions)
    {
        out.vertices.push_back(toVec3(p));
    }

    out.triangles.reserve(mesh.indices.size() / 3u);
    for (std::size_t i = 0; i < mesh.indices.size(); i += 3u)
    {
        Triangle t;
        t.v = { mesh.indices[i], mesh.indices[i + 1u], mesh.indices[i + 2u] };
        out.triangles.push_back(t);
    }

    return out;
}

// Temporary support-plane tetrahedron used by the optional single-tet cage builder. Builds the
// one-tetrahedron static/keyframe cage through the common point-set constructor shared with the
// skinned workflow.
static Cage buildSingleTetCage(
    const ObjMesh& mesh,
    const SingleTetCageOptions& options)
{
    core::BoundingTetOptions sharedOptions;
    sharedOptions.method = options.method;
    sharedOptions.constrainBaseFaceToMinimumYPlane =
        options.constrainBaseFaceToMinimumYPlane;
    sharedOptions.shrinkVertices = options.shrinkToMeshVertices;
    sharedOptions.shrinkPasses = options.shrinkPasses;
    sharedOptions.containmentTolerance = options.containmentTolerance;
    const core::BoundingTetResult boundingTet = core::buildBoundingTetrahedron(
        mesh.vertices,
        sharedOptions);

    Cage cage;
    cage.nx = 1;
    cage.ny = 1;
    cage.nz = 1;
    cage.vertices.assign(boundingTet.vertices.begin(), boundingTet.vertices.end());
    Tet tet;
    tet.v = { 0u, 1u, 2u, 3u };
    if (signedTetVolume6(
            cage.vertices[0],
            cage.vertices[1],
            cage.vertices[2],
            cage.vertices[3]) < 0.0)
    {
        std::swap(tet.v[2], tet.v[3]);
    }
    cage.tets.push_back(tet);
    cage.bounds = computeMeshBounds(mesh);
    return cage;
}

// Converts the finalized internal cage to public float vertices and flat index buffers.
static TetCageMesh toPublicCage(const Cage& cage);

} // namespace detail

// Public validation helper for API clients.
// It exposes the same checks used internally before cage building or deformation.
inline void validateTriangleMesh(const TriangleMesh& mesh)
{
    detail::validateTriangleMesh(mesh);
}

// Validates and resolves TriangleExclusionInput without building a cage. This is useful for
// inspection, asset preprocessing, and tests.
// Active triangles remain in original source triangle order. When any triangle is excluded, active
// vertices are compacted in ascending original source vertex order so user-only and otherwise
// unused vertices cannot affect cage bounds or PCA neighborhoods.
inline TriangleExclusionResult resolveTriangleExclusion(
    const TriangleMesh& mesh,
    const TriangleExclusionInput& input = TriangleExclusionInput())
{
    detail::validateTriangleMesh(mesh);

    const std::size_t vertexCount = mesh.positions.size();
    const std::size_t triangleCount = mesh.indices.size() / 3u;

    TriangleExclusionResult result;
    result.sourceTriangleExcluded.assign(triangleCount, 0u);
    result.selectedSourceVertices.assign(vertexCount, 0u);
    result.activeSourceVertices.assign(vertexCount, 0u);
    result.sourceVertexRoles.assign(vertexCount, TriangleExclusionVertexRole::Unused);
    result.originalSourceVertexToActiveVertex.assign(vertexCount, -1);

    for (int sourceTriangleIndex : input.sourceTriangleIndices)
    {
        if (sourceTriangleIndex < 0 || static_cast<std::size_t>(sourceTriangleIndex) >= triangleCount)
        {
            throw std::runtime_error(
                "TriangleExclusionInput.sourceTriangleIndices contains an out-of-range source triangle ID.");
        }
        result.sourceTriangleExcluded[static_cast<std::size_t>(sourceTriangleIndex)] = 1u;
    }

    for (int sourceVertexIndex : input.sourceVertexIndices)
    {
        if (sourceVertexIndex < 0 || static_cast<std::size_t>(sourceVertexIndex) >= vertexCount)
        {
            throw std::runtime_error(
                "TriangleExclusionInput.sourceVertexIndices contains an out-of-range source vertex ID.");
        }
        result.selectedSourceVertices[static_cast<std::size_t>(sourceVertexIndex)] = 1u;
    }

    if (!input.sourceVertexIndices.empty())
    {
        for (std::size_t triangleIndex = 0; triangleIndex < triangleCount; ++triangleIndex)
        {
            const std::size_t base = triangleIndex * 3u;
            const int a = mesh.indices[base + 0u];
            const int b = mesh.indices[base + 1u];
            const int c = mesh.indices[base + 2u];
            if (result.selectedSourceVertices[static_cast<std::size_t>(a)] != 0u &&
                result.selectedSourceVertices[static_cast<std::size_t>(b)] != 0u &&
                result.selectedSourceVertices[static_cast<std::size_t>(c)] != 0u)
            {
                result.sourceTriangleExcluded[triangleIndex] = 1u;
            }
        }
    }

    result.excludedTriangleCount = static_cast<std::size_t>(std::count(
        result.sourceTriangleExcluded.begin(),
        result.sourceTriangleExcluded.end(),
        static_cast<unsigned char>(1u)));
    result.activeTriangleCount = triangleCount - result.excludedTriangleCount;
    result.anyExclusion = result.excludedTriangleCount != 0u;

    if (result.activeTriangleCount == 0u)
    {
        throw std::runtime_error(
            "Triangle exclusion removed every source triangle; at least one tet-owned triangle is required.");
    }

    std::vector<unsigned char> excludedIncident(vertexCount, 0u);
    std::unordered_map<std::uint64_t, unsigned char> edgeOwnership;
    if (result.anyExclusion)
    {
        edgeOwnership.reserve(triangleCount * 3u);
    }

    auto makeEdgeKey = [](int a, int b) -> std::uint64_t
    {
        if (a > b)
        {
            std::swap(a, b);
        }
        return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(a)) << 32u) |
            static_cast<std::uint64_t>(static_cast<std::uint32_t>(b));
    };

    auto markEdge = [&](int a, int b, bool excluded)
    {
        if (!result.anyExclusion || a == b)
        {
            return;
        }
        unsigned char& flags = edgeOwnership[makeEdgeKey(a, b)];
        flags = static_cast<unsigned char>(
            flags | (excluded ? static_cast<unsigned char>(2u) : static_cast<unsigned char>(1u)));
    };

    result.activeSourceTriangleIndices.reserve(result.activeTriangleCount * 3u);
    result.activeSourceTriangleOriginalIndices.reserve(result.activeTriangleCount);

    for (std::size_t triangleIndex = 0; triangleIndex < triangleCount; ++triangleIndex)
    {
        const std::size_t base = triangleIndex * 3u;
        const int a = mesh.indices[base + 0u];
        const int b = mesh.indices[base + 1u];
        const int c = mesh.indices[base + 2u];
        const bool excluded = result.sourceTriangleExcluded[triangleIndex] != 0u;

        std::vector<unsigned char>& incident = excluded ? excludedIncident : result.activeSourceVertices;
        incident[static_cast<std::size_t>(a)] = 1u;
        incident[static_cast<std::size_t>(b)] = 1u;
        incident[static_cast<std::size_t>(c)] = 1u;

        if (!excluded)
        {
            result.activeSourceTriangleIndices.push_back(a);
            result.activeSourceTriangleIndices.push_back(b);
            result.activeSourceTriangleIndices.push_back(c);
            result.activeSourceTriangleOriginalIndices.push_back(static_cast<int>(triangleIndex));
        }

        markEdge(a, b, excluded);
        markEdge(b, c, excluded);
        markEdge(c, a, excluded);
    }

    for (std::size_t vertexIndex = 0; vertexIndex < vertexCount; ++vertexIndex)
    {
        const bool active = result.activeSourceVertices[vertexIndex] != 0u;
        const bool excluded = excludedIncident[vertexIndex] != 0u;
        if (active && excluded)
        {
            result.sourceVertexRoles[vertexIndex] = TriangleExclusionVertexRole::SharedBoundary;
            ++result.sharedBoundaryVertexCount;
        }
        else if (active)
        {
            result.sourceVertexRoles[vertexIndex] = TriangleExclusionVertexRole::TetOnly;
        }
        else if (excluded)
        {
            result.sourceVertexRoles[vertexIndex] = TriangleExclusionVertexRole::UserOnly;
        }
    }

    if (result.anyExclusion)
    {
        result.boundaryEdges.reserve(edgeOwnership.size());
        for (const auto& item : edgeOwnership)
        {
            if (item.second != 3u)
            {
                continue;
            }

            TriangleExclusionBoundaryEdge edge;
            edge.sourceVertex0 = static_cast<int>(static_cast<std::uint32_t>(item.first >> 32u));
            edge.sourceVertex1 = static_cast<int>(static_cast<std::uint32_t>(item.first & 0xffffffffu));
            result.boundaryEdges.push_back(edge);
        }

        std::sort(
            result.boundaryEdges.begin(),
            result.boundaryEdges.end(),
            [](const TriangleExclusionBoundaryEdge& lhs, const TriangleExclusionBoundaryEdge& rhs)
            {
                if (lhs.sourceVertex0 != rhs.sourceVertex0)
                {
                    return lhs.sourceVertex0 < rhs.sourceVertex0;
                }
                return lhs.sourceVertex1 < rhs.sourceVertex1;
            });
    }

    // With no excluded triangles, retain the complete source mesh, including
    // positions that are not referenced by any triangle.
    if (!result.anyExclusion)
    {
        result.activeSourceVertexOriginalIndices.resize(vertexCount);
        std::iota(
            result.activeSourceVertexOriginalIndices.begin(),
            result.activeSourceVertexOriginalIndices.end(),
            0);
        for (std::size_t vertexIndex = 0; vertexIndex < vertexCount; ++vertexIndex)
        {
            result.originalSourceVertexToActiveVertex[vertexIndex] = static_cast<int>(vertexIndex);
        }
        return result;
    }

    result.activeSourceVertexOriginalIndices.reserve(vertexCount);
    for (std::size_t vertexIndex = 0; vertexIndex < vertexCount; ++vertexIndex)
    {
        if (result.activeSourceVertices[vertexIndex] == 0u)
        {
            continue;
        }
        const int compactIndex = static_cast<int>(result.activeSourceVertexOriginalIndices.size());
        result.activeSourceVertexOriginalIndices.push_back(static_cast<int>(vertexIndex));
        result.originalSourceVertexToActiveVertex[vertexIndex] = compactIndex;
    }

    return result;
}

// Supports refined cages and downstream clipping/embedding calls that carry only
// TetCageMesh::sourceTriangleExcluded.
inline TriangleExclusionResult resolveTriangleExclusion(
    const TriangleMesh& mesh,
    const std::vector<unsigned char>& sourceTriangleExcluded)
{
    detail::validateTriangleMesh(mesh);
    if (sourceTriangleExcluded.empty())
    {
        return resolveTriangleExclusion(mesh, TriangleExclusionInput());
    }

    const std::size_t triangleCount = mesh.indices.size() / 3u;
    if (sourceTriangleExcluded.size() != triangleCount)
    {
        throw std::runtime_error(
            "TetCageMesh.sourceTriangleExcluded size must match the original source triangle count.");
    }

    TriangleExclusionInput input;
    input.sourceTriangleIndices.reserve(triangleCount);
    for (std::size_t triangleIndex = 0; triangleIndex < triangleCount; ++triangleIndex)
    {
        if (sourceTriangleExcluded[triangleIndex] != 0u)
        {
            input.sourceTriangleIndices.push_back(static_cast<int>(triangleIndex));
        }
    }
    return resolveTriangleExclusion(mesh, input);
}

// Lets callers apply the frame-0 active-domain mapping to matching- topology keyframes or inspect
// the exact mesh used by cage algorithms.
// Positions and attributes come from the supplied mesh; topology is validated against the original
// IDs captured by the exclusion result.
inline TriangleMesh makeActiveTriangleMesh(
    const TriangleMesh& mesh,
    const TriangleExclusionResult& exclusion)
{
    detail::validateTriangleMesh(mesh);
    const std::size_t vertexCount = mesh.positions.size();
    const std::size_t triangleCount = mesh.indices.size() / 3u;

    if (exclusion.sourceTriangleExcluded.size() != triangleCount ||
        exclusion.selectedSourceVertices.size() != vertexCount ||
        exclusion.activeSourceVertices.size() != vertexCount ||
        exclusion.sourceVertexRoles.size() != vertexCount ||
        exclusion.originalSourceVertexToActiveVertex.size() != vertexCount)
    {
        throw std::runtime_error(
            "TriangleExclusionResult does not match the supplied source mesh domain.");
    }
    if (exclusion.activeSourceTriangleIndices.size() !=
        exclusion.activeSourceTriangleOriginalIndices.size() * 3u)
    {
        throw std::runtime_error(
            "TriangleExclusionResult active triangle arrays are inconsistent.");
    }

    // With no excluded triangles, return the input mesh directly so unreferenced
    // positions remain part of cage bounds and PCA neighborhoods.
    if (!exclusion.anyExclusion)
    {
        return mesh;
    }

    TriangleMesh active;
    active.positions.reserve(exclusion.activeSourceVertexOriginalIndices.size());
    for (int originalVertexIndex : exclusion.activeSourceVertexOriginalIndices)
    {
        if (originalVertexIndex < 0 || static_cast<std::size_t>(originalVertexIndex) >= vertexCount)
        {
            throw std::runtime_error(
                "TriangleExclusionResult contains an invalid active source vertex mapping.");
        }
        active.positions.push_back(mesh.positions[static_cast<std::size_t>(originalVertexIndex)]);
    }

    active.attributes.reserve(mesh.attributes.size());
    for (const VertexAttribute& sourceAttribute : mesh.attributes)
    {
        VertexAttribute attribute;
        attribute.name = sourceAttribute.name;
        attribute.components = sourceAttribute.components;
        attribute.postClip = sourceAttribute.postClip;
        attribute.values.reserve(
            exclusion.activeSourceVertexOriginalIndices.size() *
            static_cast<std::size_t>(sourceAttribute.components));

        for (int originalVertexIndex : exclusion.activeSourceVertexOriginalIndices)
        {
            const std::size_t sourceBase =
                static_cast<std::size_t>(originalVertexIndex) *
                static_cast<std::size_t>(sourceAttribute.components);
            for (int componentIndex = 0; componentIndex < sourceAttribute.components; ++componentIndex)
            {
                attribute.values.push_back(
                    sourceAttribute.values[sourceBase + static_cast<std::size_t>(componentIndex)]);
            }
        }
        active.attributes.push_back(std::move(attribute));
    }

    active.indices.reserve(exclusion.activeSourceTriangleIndices.size());
    for (std::size_t activeTriangleIndex = 0;
         activeTriangleIndex < exclusion.activeSourceTriangleOriginalIndices.size();
         ++activeTriangleIndex)
    {
        const int originalTriangleIndex =
            exclusion.activeSourceTriangleOriginalIndices[activeTriangleIndex];
        if (originalTriangleIndex < 0 ||
            static_cast<std::size_t>(originalTriangleIndex) >= triangleCount)
        {
            throw std::runtime_error(
                "TriangleExclusionResult contains an invalid original source triangle mapping.");
        }

        const std::size_t originalBase = static_cast<std::size_t>(originalTriangleIndex) * 3u;
        const std::size_t activeBase = activeTriangleIndex * 3u;
        for (int corner = 0; corner < 3; ++corner)
        {
            const int expectedOriginalVertex =
                exclusion.activeSourceTriangleIndices[
                    activeBase + static_cast<std::size_t>(corner)];
            const int actualOriginalVertex =
                mesh.indices[originalBase + static_cast<std::size_t>(corner)];
            if (actualOriginalVertex != expectedOriginalVertex)
            {
                throw std::runtime_error(
                    "Source mesh topology does not match the topology used to resolve triangle exclusion.");
            }

            const int compactVertex = exclusion.originalSourceVertexToActiveVertex[
                static_cast<std::size_t>(actualOriginalVertex)];
            if (compactVertex < 0 ||
                static_cast<std::size_t>(compactVertex) >= active.positions.size())
            {
                throw std::runtime_error(
                    "TriangleExclusionResult active vertex inverse mapping is inconsistent.");
            }
            active.indices.push_back(compactVertex);
        }
    }

    detail::validateTriangleMesh(active);
    return active;
}

// Builds visualization triangle indices for tetrahedra.
// Callers can request boundary faces only or all tet faces including internal faces.
inline std::vector<int> makeTetFaceTriangleIndices(const std::vector<int>& tetrahedra, bool includeInternalFaces)
{
    if ((tetrahedra.size() % 4u) != 0u)
    {
        throw std::runtime_error("Tetrahedron index buffer must contain a multiple of four entries.");
    }

    std::vector<int> faces;
    faces.reserve(tetrahedra.size() / 4u * 12u);

    auto checkIndex = [](int v)
    {
        if (v < 0)
        {
            throw std::runtime_error("Tetrahedron index buffer contains a negative index.");
        }
        return static_cast<std::uint32_t>(v);
    };

    auto appendFace = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c)
    {
        faces.push_back(static_cast<int>(a));
        faces.push_back(static_cast<int>(b));
        faces.push_back(static_cast<int>(c));
    };

    if (includeInternalFaces)
    {
        for (std::size_t i = 0; i < tetrahedra.size(); i += 4u)
        {
            std::uint32_t v0 = checkIndex(tetrahedra[i]);
            std::uint32_t v1 = checkIndex(tetrahedra[i + 1u]);
            std::uint32_t v2 = checkIndex(tetrahedra[i + 2u]);
            std::uint32_t v3 = checkIndex(tetrahedra[i + 3u]);
            appendFace(v0, v2, v1);
            appendFace(v0, v1, v3);
            appendFace(v0, v3, v2);
            appendFace(v1, v2, v3);
        }
        return faces;
    }

    std::unordered_map<detail::FaceKey, detail::FaceRecord, detail::FaceKeyHasher> faceMap;
    faceMap.reserve(tetrahedra.size());

    auto addFace = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c)
    {
        detail::FaceKey key = detail::makeFaceKey(a, b, c);
        auto it = faceMap.find(key);
        if (it == faceMap.end())
        {
            detail::FaceRecord rec;
            rec.face = { a, b, c };
            rec.count = 1;
            faceMap.emplace(key, rec);
        }
        else
        {
            it->second.count += 1;
        }
    };

    for (std::size_t i = 0; i < tetrahedra.size(); i += 4u)
    {
        std::uint32_t v0 = checkIndex(tetrahedra[i]);
        std::uint32_t v1 = checkIndex(tetrahedra[i + 1u]);
        std::uint32_t v2 = checkIndex(tetrahedra[i + 2u]);
        std::uint32_t v3 = checkIndex(tetrahedra[i + 3u]);
        addFace(v0, v2, v1);
        addFace(v0, v1, v3);
        addFace(v0, v3, v2);
        addFace(v1, v2, v3);
    }

    for (const auto& kv : faceMap)
    {
        if (kv.second.count == 1)
        {
            appendFace(kv.second.face[0], kv.second.face[1], kv.second.face[2]);
        }
    }

    return faces;
}

namespace detail
{

// Converts the internal cage representation to the public TetCageMesh.
// This includes vertex conversion, tetrahedron flattening, and boundary-face generation.
static TetCageMesh toPublicCage(const Cage& cage)
{
    TetCageMesh out;
    out.nx = cage.nx;
    out.ny = cage.ny;
    out.nz = cage.nz;
    out.vertices.reserve(cage.vertices.size());
    for (const Vec3& p : cage.vertices)
    {
        out.vertices.push_back(toVec3f(p));
    }
    out.tetrahedra.reserve(cage.tets.size() * 4u);
    for (const Tet& t : cage.tets)
    {
        out.tetrahedra.push_back(static_cast<int>(t.v[0]));
        out.tetrahedra.push_back(static_cast<int>(t.v[1]));
        out.tetrahedra.push_back(static_cast<int>(t.v[2]));
        out.tetrahedra.push_back(static_cast<int>(t.v[3]));
    }
    out.boundaryTriangles = makeTetFaceTriangleIndices(out.tetrahedra, false);
    return out;
}


// Forward declaration for the optional frame-0 cage compaction pass implemented later in the
// header.
static CageCompactionStats compactCageGeometry(
    Cage& cage,
    const ObjMesh& mesh,
    const CageCompactionOptions& options,
    int fallbackThreadCount,
    std::vector<int>* persistentSplitRoots = nullptr);

// Keeps the existing deformCageVertices(...) contract: callers pass full matching-topology keyframe
// meshes even when frame 0 used exclusion.
static void remapBindingsToOriginalSourceDomain(
    std::vector<Binding>& bindings,
    const TriangleExclusionResult& exclusion)
{
    for (Binding& binding : bindings)
    {
        if (binding.triangle.sourceTriangleIndex < 0 ||
            static_cast<std::size_t>(binding.triangle.sourceTriangleIndex) >=
                exclusion.activeSourceTriangleOriginalIndices.size())
        {
            throw std::runtime_error(
                "Compact triangle binding index is outside the resolved active triangle domain.");
        }
        binding.triangle.sourceTriangleIndex = exclusion.activeSourceTriangleOriginalIndices[
            static_cast<std::size_t>(binding.triangle.sourceTriangleIndex)];

        if (binding.mode == BindingMode::Pca)
        {
            for (int& compactVertexIndex : binding.pca.sourceVertexIndices)
            {
                if (compactVertexIndex < 0 ||
                    static_cast<std::size_t>(compactVertexIndex) >=
                        exclusion.activeSourceVertexOriginalIndices.size())
                {
                    throw std::runtime_error(
                        "Compact PCA source vertex index is outside the resolved active vertex domain.");
                }
                compactVertexIndex = exclusion.activeSourceVertexOriginalIndices[
                    static_cast<std::size_t>(compactVertexIndex)];
            }
        }
    }
}

// Builds bindings in the active source domain, remaps source references to the original mesh, and
// transfers the internal records into the public result. Both initial construction and adaptive
// binding rebuilds use this path so their statistics and source-domain behavior stay identical.
static void buildPublicBindings(
    const ObjMesh& activeMesh,
    const Cage& cage,
    const CageBuildOptions& options,
    const TriangleExclusionResult& exclusion,
    CageBuildResult& result,
    const std::vector<std::vector<int>>* sourceTriangleDomains = nullptr)
{
    BindingBuildStats stats;
    std::vector<Binding> bindings = buildBindings(
        activeMesh,
        cage,
        options.bindingMode,
        options.unitTriangleNormal,
        options.pcaNeighborCount,
        stats,
        options.threadCount,
        sourceTriangleDomains);
    remapBindingsToOriginalSourceDomain(bindings, exclusion);

    result.bindingStats = stats;
    result.bindings.clear();
    result.bindings.reserve(bindings.size());
    for (Binding& binding : bindings)
    {
        result.bindings.push_back(std::move(binding));
    }
}

} // namespace detail

// Builds a tetrahedral cage around a static mesh or frame-0 keyframe.
// The regular path resolves exclusion, builds the grid, culls empty tets, removes unused vertices,
// runs optional rest-cage compaction, and only then creates triangle/PCA bindings. Single-tet mode
// bypasses culling and rest-cage compaction.
inline CageBuildResult buildCage(const TriangleMesh& mesh, const CageBuildOptions& options)
{
    if (options.buildBindings && options.bindingMode == BindingMode::Pca && options.pcaNeighborCount < 3)
    {
        throw std::runtime_error("CageBuildOptions::pcaNeighborCount must be at least 3 when PCA binding is enabled.");
    }

    CageBuildResult result;
    result.triangleExclusion = resolveTriangleExclusion(mesh, options.triangleExclusion);
    const TriangleMesh activeMesh = makeActiveTriangleMesh(mesh, result.triangleExclusion);
    detail::ObjMesh internalMesh = detail::toInternalMesh(activeMesh);

    detail::Cage cage;
    if (options.singleTet.enabled)
    {
        cage = detail::buildSingleTetCage(internalMesh, options.singleTet);
        result.cullStats.inputVertices = cage.vertices.size();
        result.cullStats.outputVertices = cage.vertices.size();
        result.cullStats.inputTets = cage.tets.size();
        result.cullStats.outputTets = cage.tets.size();
    }
    else
    {
        cage = detail::buildRegularTetCage(
            internalMesh,
            options.initialGrid);

        result.cullStats.inputVertices = cage.vertices.size();
        result.cullStats.outputVertices = cage.vertices.size();
        result.cullStats.inputTets = cage.tets.size();
        result.cullStats.outputTets = cage.tets.size();

        if (!options.keepEmptyTets)
        {
            TetCullStats s = detail::cullEmptyTetsByTriangleClipping(cage, internalMesh, options.threadCount);
            result.cullStats.inputVertices = s.inputVertices;
            result.cullStats.outputVertices = s.outputVertices;
            result.cullStats.inputTets = s.inputTets;
            result.cullStats.outputTets = s.outputTets;
        }

        if (options.compaction.enabled)
        {
            if (options.compaction.storePreCompactionCage)
            {
                result.preCompactionCage = detail::toPublicCage(cage);
                result.compactionStats.hasPreCompactionCage = true;
            }
            result.compactionStats = detail::compactCageGeometry(
                cage,
                internalMesh,
                options.compaction,
                options.threadCount);
            result.compactionStats.hasPreCompactionCage = options.compaction.storePreCompactionCage;
        }
    }

    result.cage = detail::toPublicCage(cage);
    if (result.triangleExclusion.anyExclusion)
    {
        result.cage.sourceTriangleExcluded = result.triangleExclusion.sourceTriangleExcluded;
        if (!result.preCompactionCage.vertices.empty())
        {
            result.preCompactionCage.sourceTriangleExcluded =
                result.triangleExclusion.sourceTriangleExcluded;
        }
    }

    if (options.buildBindings)
    {
        detail::buildPublicBindings(
            internalMesh,
            cage,
            options,
            result.triangleExclusion,
            result);
    }

    return result;
}


// Convenience overload for callers that keep positions, triangle indices, and attributes in
// separate arrays. It follows the same cage, culling, compaction, and binding path as buildCage().
inline CageBuildResult buildCage(
    const std::vector<vec3f>& positions,
    const std::vector<int>& triangleIndices,
    const std::vector<VertexAttribute>& attributes,
    const CageBuildOptions& options)
{
    TriangleMesh mesh;
    mesh.positions = positions;
    mesh.indices = triangleIndices;
    mesh.attributes = attributes;
    return buildCage(mesh, options);
}

// Evaluates stored triangle/PCA bindings on one matching-topology keyframe. The returned array
// contains vertex positions only; reuse the cage's tetrahedron index buffer.
inline std::vector<vec3f> deformCageVertices(
    const TriangleMesh& keyframeMesh,
    const std::vector<CageBinding>& bindings,
    const DeformOptions& options,
    std::size_t* pcaEvaluationFallbacks = nullptr)
{
    detail::ObjMesh internalMesh = detail::toInternalMesh(keyframeMesh);

    std::vector<detail::Vec3> deformed = detail::deformCageVerticesInternal(
        bindings,
        internalMesh,
        options.unitTriangleNormal,
        pcaEvaluationFallbacks,
        options.threadCount);

    std::vector<vec3f> out;
    out.reserve(deformed.size());
    for (const detail::Vec3& p : deformed)
    {
        out.push_back(detail::toVec3f(p));
    }
    return out;
}

// Convenience overload that constructs DeformOptions from the normal-frame and thread settings.
inline std::vector<vec3f> deformCageVertices(
    const TriangleMesh& keyframeMesh,
    const std::vector<CageBinding>& bindings,
    bool unitTriangleNormal,
    std::size_t* pcaEvaluationFallbacks = nullptr,
    int threadCount = 0)
{
    DeformOptions options;
    options.unitTriangleNormal = unitTriangleNormal;
    options.threadCount = threadCount;
    return deformCageVertices(keyframeMesh, bindings, options, pcaEvaluationFallbacks);
}

// Evaluates stored bindings for many keyframes.
// The batch helper supports vertex-parallel and keyframe-parallel CPU schedules.
inline std::vector<DeformedCageKeyframe> deformCageVerticesForKeyframes(
    const std::vector<TriangleMesh>& keyframeMeshes,
    const std::vector<CageBinding>& bindings,
    const DeformBatchOptions& options)
{
    if (options.threadCount < 0)
    {
        throw std::runtime_error("Thread count must be non-negative. Use 0 for automatic thread count.");
    }

    std::vector<DeformedCageKeyframe> results(keyframeMeshes.size());

    auto evaluateOne = [&](std::size_t keyframeIndex, int perKeyframeThreadCount)
    {
        detail::ObjMesh internalMesh = detail::toInternalMesh(keyframeMeshes[keyframeIndex]);
        std::size_t fallbackCount = 0;
        std::vector<detail::Vec3> deformed = detail::deformCageVerticesInternal(
            bindings,
            internalMesh,
            options.unitTriangleNormal,
            &fallbackCount,
            perKeyframeThreadCount);

        DeformedCageKeyframe out;
        out.vertices.reserve(deformed.size());
        for (const detail::Vec3& p : deformed)
        {
            out.vertices.push_back(detail::toVec3f(p));
        }
        out.pcaEvaluationFallbacks = fallbackCount;
        results[keyframeIndex] = std::move(out);
    };

    if (options.parallelism == DeformBatchParallelism::Keyframes)
    {
        detail::parallelForRanges(
            keyframeMeshes.size(),
            options.threadCount,
            [&](std::size_t begin, std::size_t end)
            {
                for (std::size_t i = begin; i < end; ++i)
                {
                    // The outer loop owns the workers in this mode, so keep each
                    // individual keyframe deformation single-threaded.
                    evaluateOne(i, 1);
                }
            });
    }
    else
    {
        for (std::size_t i = 0; i < keyframeMeshes.size(); ++i)
        {
            evaluateOne(i, options.threadCount);
        }
    }

    return results;
}

// Convenience overload that constructs DeformBatchOptions from individual settings.
inline std::vector<DeformedCageKeyframe> deformCageVerticesForKeyframes(
    const std::vector<TriangleMesh>& keyframeMeshes,
    const std::vector<CageBinding>& bindings,
    bool unitTriangleNormal,
    int threadCount = 0,
    DeformBatchParallelism parallelism = DeformBatchParallelism::CageVertices)
{
    DeformBatchOptions options;
    options.unitTriangleNormal = unitTriangleNormal;
    options.threadCount = threadCount;
    options.parallelism = parallelism;
    return deformCageVerticesForKeyframes(keyframeMeshes, bindings, options);
}

namespace detail
{

using core::normalizeSourceBarycentric;

// Attributed clipping vertex carrying position, packed attributes, and optional source barycentrics.
struct ClipVertexWithAttributes
{
    Vec3 p;
    std::vector<float> a;

    // Original source-triangle barycentric coordinate used by OMM rebaking.
    Vec3 sourceBarycentric;
    bool trackSourceBarycentrics = false;
};

// Computes packed offsets for arbitrary vertex attributes.
// Attribute-aware clipping uses these offsets to copy and interpolate channels.
static std::vector<std::size_t> attributeOffsets(const std::vector<VertexAttribute>& attrs)
{
    std::vector<std::size_t> offsets;
    offsets.reserve(attrs.size() + 1u);
    std::size_t total = 0;
    for (const VertexAttribute& attr : attrs)
    {
        offsets.push_back(total);
        total += static_cast<std::size_t>(attr.components);
    }
    offsets.push_back(total);
    return offsets;
}

// Creates one attribute-carrying clipping vertex from an input mesh vertex.
// The vertex stores position plus a packed copy of every requested attribute channel.
static ClipVertexWithAttributes makeClipVertex(
    const TriangleMesh& mesh,
    const std::vector<std::size_t>& offsets,
    int vertexIndex
#if defined(TETCAGEAPI_ENABLE_OMM)
    , int sourceTriangleCorner = -1
#endif
    )
{
    ClipVertexWithAttributes v;
    v.trackSourceBarycentrics = false;
    v.p = toVec3(mesh.positions[static_cast<std::size_t>(vertexIndex)]);
#if defined(TETCAGEAPI_ENABLE_OMM)
    if (sourceTriangleCorner == 0) v.sourceBarycentric = Vec3(1.0, 0.0, 0.0);
    else if (sourceTriangleCorner == 1) v.sourceBarycentric = Vec3(0.0, 1.0, 0.0);
    else if (sourceTriangleCorner == 2) v.sourceBarycentric = Vec3(0.0, 0.0, 1.0);
    else v.sourceBarycentric = Vec3(0.0, 0.0, 0.0);
#endif
    v.a.resize(offsets.back(), 0.0f);

    for (std::size_t attrIndex = 0; attrIndex < mesh.attributes.size(); ++attrIndex)
    {
        const VertexAttribute& attr = mesh.attributes[attrIndex];
        std::size_t dst = offsets[attrIndex];
        std::size_t src = static_cast<std::size_t>(vertexIndex) * static_cast<std::size_t>(attr.components);
        for (int c = 0; c < attr.components; ++c)
        {
            v.a[dst + static_cast<std::size_t>(c)] = attr.values[src + static_cast<std::size_t>(c)];
        }
    }
    return v;
}

// Interpolates position and attributes between two clipping vertices.
// Normals or other normalized attributes are repaired after the final clipped vertices are emitted.
static ClipVertexWithAttributes interpolateClipVertex(
    const ClipVertexWithAttributes& a,
    const ClipVertexWithAttributes& b,
    double t)
{
    ClipVertexWithAttributes out;
    out.p = a.p + (b.p - a.p) * t;
    out.trackSourceBarycentrics = a.trackSourceBarycentrics;
#if !defined(TETCAGEAPI_ENABLE_OMM)
    if (out.trackSourceBarycentrics)
#endif
    out.sourceBarycentric = normalizeSourceBarycentric(
        a.sourceBarycentric + (b.sourceBarycentric - a.sourceBarycentric) * t);
    out.a.resize(a.a.size());
    const float tf = static_cast<float>(t);
    for (std::size_t i = 0; i < out.a.size(); ++i)
    {
        out.a[i] = a.a[i] + (b.a[i] - a.a[i]) * tf;
    }
    return out;
}

// Clips a position-bearing triangle against one tetrahedron's half-spaces.
template <class VertexT, class InterpolateFn>
static bool clipPositionedTriangleToPlanes(
    const VertexT& a,
    const VertexT& b,
    const VertexT& c,
    const std::array<ClipPlane, 4>& planes,
    double clipEps,
    const InterpolateFn& interpolate,
    std::vector<VertexT>& polygon,
    std::vector<VertexT>& scratch)
{
    return core::clipTriangleToHalfSpaces(
        a, b, c, planes, clipEps,
        [](const ClipPlane& plane, const VertexT& vertex)
        {
            return dot(plane.normal, vertex.p) - plane.offset;
        },
        interpolate,
        polygon, scratch);
}

// Returns twice the area of a clipped polygon through its position accessor.
template <class VertexT>
static double positionedPolygonDoubledArea(const std::vector<VertexT>& polygon)
{
    return core::polygonDoubledArea(
        polygon,
        [](const VertexT& vertex) -> const Vec3& { return vertex.p; });
}

// Internal clipping vertex carrying source-triangle correspondence data.
// Used by embedded-surface construction so each clipped vertex remains linked to its original
// source triangle barycentrics.
struct ClipVertexWithSourceTriangle
{
    Vec3 p;
    std::array<double, 3> triBary{};
};

// Interpolates source-triangle correspondence data during clipping.
// This is the key step that avoids closest-point queries in the refinement objective.
static ClipVertexWithSourceTriangle interpolateSourceTriangleClipVertex(
    const ClipVertexWithSourceTriangle& a,
    const ClipVertexWithSourceTriangle& b,
    double t)
{
    ClipVertexWithSourceTriangle out;
    out.p = a.p + (b.p - a.p) * t;
    for (int i = 0; i < 3; ++i)
    {
        out.triBary[static_cast<std::size_t>(i)] =
            a.triBary[static_cast<std::size_t>(i)] +
            (b.triBary[static_cast<std::size_t>(i)] - a.triBary[static_cast<std::size_t>(i)]) * t;
    }

    double sum = out.triBary[0] + out.triBary[1] + out.triBary[2];
    if (std::isfinite(sum) && std::fabs(sum) > 1e-30)
    {
        for (double& v : out.triBary)
        {
            v /= sum;
        }
    }
    return out;
}


// Appends one embedded clipped vertex to an EmbeddedTetMesh.
// The helper computes tet barycentrics and stores source-triangle correspondence data.
static void appendClippedVertex(
    const ClipVertexWithAttributes& v,
    const std::vector<VertexAttribute>& sourceAttributes,
    const std::vector<std::size_t>& offsets,
    TriangleMesh& out)
{
    out.positions.push_back(toVec3f(v.p));

    for (std::size_t attrIndex = 0; attrIndex < sourceAttributes.size(); ++attrIndex)
    {
        const VertexAttribute& src = sourceAttributes[attrIndex];
        VertexAttribute& dst = out.attributes[attrIndex];
        std::size_t off = offsets[attrIndex];

        if (src.postClip == AttributePostProcess::NormalizeVec3)
        {
            double x = static_cast<double>(v.a[off + 0u]);
            double y = static_cast<double>(v.a[off + 1u]);
            double z = static_cast<double>(v.a[off + 2u]);
            double len = std::sqrt(x * x + y * y + z * z);
            if (std::isfinite(len) && len > 1e-30)
            {
                dst.values.push_back(static_cast<float>(x / len));
                dst.values.push_back(static_cast<float>(y / len));
                dst.values.push_back(static_cast<float>(z / len));
            }
            else
            {
                dst.values.push_back(0.0f);
                dst.values.push_back(0.0f);
                dst.values.push_back(0.0f);
            }
        }
        else
        {
            for (int c = 0; c < src.components; ++c)
            {
                dst.values.push_back(v.a[off + static_cast<std::size_t>(c)]);
            }
        }
    }
}

// The keyframe adapter shares the exact-reuse machinery with skeletal clipping.
// Never merge per-vertex source-relative coordinates across triangle domains.
static void reuseClippedSurfaceVertices(ClippedTetMesh& clipped)
{
    if (!clipped.sourceTriangleBarycentrics2D.empty()) return;
#if defined(TETCAGEAPI_ENABLE_OMM)
    if (!clipped.sourceTriangleBarycentrics.empty()) return;
#endif
    namespace reuse = TetCageAPI::detail::core;
    auto& mesh=clipped.mesh;
    const auto hash=[&](std::size_t i)
    {
        std::uint64_t h=UINT64_C(14695981039346656037);
        const auto word=[&](float v){reuse::hashExactWord(h,reuse::exactFloatWord(v));};
        word(mesh.positions[i].x);word(mesh.positions[i].y);word(mesh.positions[i].z);
        for (const auto& a:mesh.attributes)
            for (int c=0;c<a.components;++c)word(a.values[i*static_cast<std::size_t>(a.components)+c]);
        return h;
    };
    const auto equal=[&](std::size_t a,std::size_t b)
    {
        const auto& x=mesh.positions[a];const auto& y=mesh.positions[b];
        if(reuse::exactFloatWord(x.x)!=reuse::exactFloatWord(y.x) ||
           reuse::exactFloatWord(x.y)!=reuse::exactFloatWord(y.y) ||
           reuse::exactFloatWord(x.z)!=reuse::exactFloatWord(y.z))return false;
        for(const auto& attribute:mesh.attributes)
        {
            const auto n=static_cast<std::size_t>(attribute.components);
            if(std::memcmp(attribute.values.data()+a*n,attribute.values.data()+b*n,n*sizeof(float))!=0)return false;
        }
        return true;
    };
    const auto remap=reuse::makeExactVertexRemap(mesh.positions.size(),hash,equal);
    if(remap.first.size()==mesh.positions.size())return;
    for(int& index:mesh.indices)index=remap.oldToNew.at(static_cast<std::size_t>(index));
    reuse::compactExactVertexTuples(mesh.positions,remap.first);
    for(auto& attribute:mesh.attributes)
        reuse::compactExactVertexTuples(attribute.values,remap.first,static_cast<std::size_t>(attribute.components));
}

// Loads the four internal positions of a public cage tetrahedron.
// Clipping and barycentric routines use this to bridge public TetCageMesh data into double
// precision.
static std::array<Vec3, 4> tetPositionsFromPublic(const TetCageMesh& cage, std::size_t tetIndex)
{
    std::size_t base = tetIndex * 4u;
    if (base + 3u >= cage.tetrahedra.size())
    {
        throw std::runtime_error("Tetrahedron index out of range.");
    }

    std::array<Vec3, 4> tv{};
    for (int i = 0; i < 4; ++i)
    {
        int vertexIndex = cage.tetrahedra[base + static_cast<std::size_t>(i)];
        if (vertexIndex < 0 || vertexIndex >= static_cast<int>(cage.vertices.size()))
        {
            throw std::runtime_error("TetCageMesh.tetrahedra contains an out-of-range vertex index.");
        }
        tv[static_cast<std::size_t>(i)] = toVec3(cage.vertices[static_cast<std::size_t>(vertexIndex)]);
    }
    return tv;
}

// Flattened optimizer sample derived from EmbeddedTetSurface.
// It packs the tet indices, tet barycentrics, source triangle index, and source triangle
// barycentrics used by the refinement loss.
struct OptimizerSample
{
    std::array<std::uint32_t, 4> cageVertex{};
    std::array<double, 4> bary{};
    std::uint32_t sourceTriangleIndex = 0u;
    std::array<double, 3> sourceTriangleBary{};

    // Containing tetrahedron index in the frame-0 cage. The CPU optimizer's
    // optional high-error-tet sampler uses this to aggregate reconstruction
    // residuals per tet. The core data term still uses cageVertex[] and bary[].
    std::uint32_t tetIndex = 0u;
};

// Precomputed cage topology used by regularization terms.
// It stores unique edges and incident tetrahedra so edge, volume, and Laplacian penalties can be
// evaluated efficiently.
struct OptimizerTopology
{
    std::vector<Tet> tets;
    std::vector<std::pair<std::uint32_t, std::uint32_t>> edges;
};

// Advances a deterministic xorshift32 generator for reproducible stochastic batches [Marsaglia2003].
static std::uint32_t nextRandomU32(std::uint32_t& state)
{
    if (state == 0u)
    {
        state = 0x6d2b79f5u;
    }
    std::uint32_t x = state;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    state = x;
    return x;
}

// Solves tetrahedral barycentric coordinates for a 3D point.
// Embedded samples store these four weights so cage motion can reconstruct the clipped surface.
static bool computeTetBarycentric(
    const std::array<Vec3, 4>& tv,
    const Vec3& p,
    std::array<double, 4>& bary)
{
    const double volume6 = signedTetVolume6(tv[0], tv[1], tv[2], tv[3]);
    if (!std::isfinite(volume6) || std::fabs(volume6) <= 1e-30)
    {
        return false;
    }

    bary[0] = signedTetVolume6(p,     tv[1], tv[2], tv[3]) / volume6;
    bary[1] = signedTetVolume6(tv[0], p,     tv[2], tv[3]) / volume6;
    bary[2] = signedTetVolume6(tv[0], tv[1], p,     tv[3]) / volume6;
    bary[3] = signedTetVolume6(tv[0], tv[1], tv[2], p    ) / volume6;

    double sum = bary[0] + bary[1] + bary[2] + bary[3];
    if (!std::isfinite(sum) || std::fabs(sum) <= 1e-30)
    {
        return false;
    }

    for (double& b : bary)
    {
        b /= sum;
        if (!std::isfinite(b))
        {
            return false;
        }
    }

    return true;
}


// Internal compaction scratch data.
// It stores every clipped vertex produced by true/non-augmented clipping and a per-source-triangle
// area table. Accepted cage moves must keep the reference scratch vertices inside and must not
// create additional clipped area.
struct CompactionScratchTet
{
    std::vector<Vec3> clippedVertices;
    std::vector<std::pair<int, double>> sourceTriangleAreas;
};

// Internal compaction diagnostic selector.
// The public CageCompactionStats stores counters for these reasons.
enum class CompactionRejectReason
{
    None,
    Containment,
    NewArea,
    Orientation,
    Volume,
    Shape,
    NonFinite
};

// Internal helper for compaction validation.
// Unlike tetPositionsFromPublic, this works directly on the mutable internal Cage used before
// converting back to the public TetCageMesh.
static std::array<Vec3, 4> tetPositionsFromCage(const Cage& cage, const Tet& tet)
{
    return {
        cage.vertices[static_cast<std::size_t>(tet.v[0])],
        cage.vertices[static_cast<std::size_t>(tet.v[1])],
        cage.vertices[static_cast<std::size_t>(tet.v[2])],
        cage.vertices[static_cast<std::size_t>(tet.v[3])]
    };
}

// Internal compaction ownership helper.
// Clipping can produce multiple fragments from the same source triangle; the no-new-area validator
// compares against the recorded reference area.
static void sortAndMergeScratchAreas(std::vector<std::pair<int, double>>& areas)
{
    std::sort(areas.begin(), areas.end(), [](const auto& a, const auto& b) { return a.first < b.first; });
    std::vector<std::pair<int, double>> merged;
    merged.reserve(areas.size());
    for (const auto& entry : areas)
    {
        if (!merged.empty() && merged.back().first == entry.first)
        {
            merged.back().second += entry.second;
        }
        else
        {
            merged.push_back(entry);
        }
    }
    areas.swap(merged);
}

// Internal no-new-area validation helper.
// The area table is sorted by source triangle index.
static double lookupScratchArea(const std::vector<std::pair<int, double>>& areas, int triangleIndex)
{
    auto it = std::lower_bound(
        areas.begin(),
        areas.end(),
        triangleIndex,
        [](const std::pair<int, double>& entry, int value) { return entry.first < value; });
    return (it != areas.end() && it->first == triangleIndex) ? it->second : 0.0;
}

// Internal first stage of cage compaction.
// This scratch clip is intentionally separate from final augmented mini- mesh export. It represents
// true rest-pose ownership and is discarded after the compaction pass finishes.
static std::vector<CompactionScratchTet> buildCompactionScratchClip(
    const Cage& cage,
    const ObjMesh& mesh,
    const TriangleBVH& triangleBVH,
    int threadCount,
    CageCompactionStats& stats)
{
    std::vector<CompactionScratchTet> scratch(cage.tets.size());

    parallelForRanges(
        cage.tets.size(),
        threadCount,
        [&](std::size_t begin, std::size_t end)
        {
            std::vector<int> candidateTriangles;
            std::vector<Vec3> poly;
            std::vector<Vec3> tmp;

            for (std::size_t tetIndex = begin; tetIndex < end; ++tetIndex)
            {
                const Tet& tet = cage.tets[tetIndex];
                const std::array<Vec3, 4> tv = tetPositionsFromCage(cage, tet);
                const double edgeLen = std::max(maxTetEdgeLength(tv), 1e-30);
                const double clipEps = std::max(edgeLen * 1e-12, 1e-15);
                const double areaEps = std::max(edgeLen * edgeLen * 1e-18, 1e-30);

                const AABB tetBounds = computeTetBounds(tv);
                const std::array<ClipPlane, 4> planes = makeTetClipPlanes(tv, 0.0);
                triangleBVH.collectOverlappingTriangles(tetBounds, candidateTriangles, clipEps);

                CompactionScratchTet local;
                for (int triIndex : candidateTriangles)
                {
                    const Triangle& tri = mesh.triangles[static_cast<std::size_t>(triIndex)];
                    const Vec3& a = mesh.vertices[static_cast<std::size_t>(tri.v[0])];
                    const Vec3& b = mesh.vertices[static_cast<std::size_t>(tri.v[1])];
                    const Vec3& c = mesh.vertices[static_cast<std::size_t>(tri.v[2])];
                    if (!clipTriangleToPlanes(a, b, c, planes, clipEps, poly, tmp))
                    {
                        continue;
                    }
                    const double doubledArea = polygonDoubledArea(poly);
                    if (doubledArea <= areaEps)
                    {
                        continue;
                    }
                    local.sourceTriangleAreas.emplace_back(triIndex, 0.5 * doubledArea);
                    local.clippedVertices.insert(local.clippedVertices.end(), poly.begin(), poly.end());
                }
                sortAndMergeScratchAreas(local.sourceTriangleAreas);
                scratch[tetIndex] = std::move(local);
            }
        });

    for (const CompactionScratchTet& tetScratch : scratch)
    {
        if (!tetScratch.clippedVertices.empty())
        {
            ++stats.scratchClippedTetCount;
            stats.scratchClippedVertexCount += tetScratch.clippedVertices.size();
            stats.scratchAreaRecordCount += tetScratch.sourceTriangleAreas.size();
        }
    }

    return scratch;
}

// Internal compaction adjacency helper.
// The adjacency is rebuilt after optional split copies because vertex indices can change during
// compaction setup.
static std::vector<std::vector<std::uint32_t>> buildIncidentTetsPerVertex(const Cage& cage)
{
    std::vector<std::vector<std::uint32_t>> incident(cage.vertices.size());
    for (std::size_t ti = 0; ti < cage.tets.size(); ++ti)
    {
        const Tet& tet = cage.tets[ti];
        for (std::uint32_t v : tet.v)
        {
            incident[static_cast<std::size_t>(v)].push_back(static_cast<std::uint32_t>(ti));
        }
    }
    return incident;
}

// Internal boundary-candidate helper.
// Boundary vertices are the only vertices moved by the current compaction modes because the goal is
// to remove exterior slack, not alter interior ownership.
static std::vector<unsigned char> computeBoundaryVertices(const Cage& cage)
{
    // Sorted local face record used to mark boundary vertices during compaction.
    struct FaceRec
    {
        std::array<std::uint32_t, 3> v{};
    };

    std::vector<FaceRec> faces;
    faces.reserve(cage.tets.size() * 4u);
    auto addFace = [&](std::uint32_t a, std::uint32_t b, std::uint32_t c)
    {
        FaceRec f;
        f.v = { a, b, c };
        std::sort(f.v.begin(), f.v.end());
        faces.push_back(f);
    };

    for (const Tet& tet : cage.tets)
    {
        addFace(tet.v[1], tet.v[2], tet.v[3]);
        addFace(tet.v[0], tet.v[3], tet.v[2]);
        addFace(tet.v[0], tet.v[1], tet.v[3]);
        addFace(tet.v[0], tet.v[2], tet.v[1]);
    }

    std::sort(faces.begin(), faces.end(), [](const FaceRec& a, const FaceRec& b) { return a.v < b.v; });
    std::vector<unsigned char> boundary(cage.vertices.size(), 0u);
    for (std::size_t i = 0; i < faces.size(); )
    {
        std::size_t j = i + 1u;
        while (j < faces.size() && faces[j].v == faces[i].v)
        {
            ++j;
        }
        if (j - i == 1u)
        {
            for (std::uint32_t v : faces[i].v)
            {
                boundary[static_cast<std::size_t>(v)] = 1u;
            }
        }
        i = j;
    }
    return boundary;
}

// Internal conservative-contact candidate classifier.
// A clipped scratch vertex with a near-zero barycentric coordinate lies on the opposite tet face,
// so the three vertices of that face are blocked.
static std::vector<unsigned char> markConservativeContactBlockedVertices(
    const Cage& cage,
    const std::vector<CompactionScratchTet>& scratch,
    double eps)
{
    std::vector<unsigned char> blocked(cage.vertices.size(), 0u);
    for (std::size_t ti = 0; ti < cage.tets.size(); ++ti)
    {
        if (scratch[ti].clippedVertices.empty())
        {
            continue;
        }
        const Tet& tet = cage.tets[ti];
        const std::array<Vec3, 4> tv = tetPositionsFromCage(cage, tet);
        for (const Vec3& p : scratch[ti].clippedVertices)
        {
            std::array<double, 4> b{};
            if (!computeTetBarycentric(tv, p, b))
            {
                continue;
            }
            for (int k = 0; k < 4; ++k)
            {
                if (b[static_cast<std::size_t>(k)] <= eps)
                {
                    for (int j = 0; j < 4; ++j)
                    {
                        if (j != k)
                        {
                            blocked[static_cast<std::size_t>(tet.v[static_cast<std::size_t>(j)])] = 1u;
                        }
                    }
                }
                if (b[static_cast<std::size_t>(k)] >= 1.0 - eps)
                {
                    blocked[static_cast<std::size_t>(tet.v[static_cast<std::size_t>(k)])] = 1u;
                }
            }
        }
    }
    return blocked;
}

// Internal split-mode helper.
// Sharing one additional vertex means the tets share an edge through the candidate; sharing two
// means they share a full face through it.
static int sharedOtherVertexCount(const Tet& a, const Tet& b, std::uint32_t vertex)
{
    int count = 0;
    for (std::uint32_t av : a.v)
    {
        if (av == vertex)
        {
            continue;
        }
        for (std::uint32_t bv : b.v)
        {
            if (bv == vertex)
            {
                continue;
            }
            if (av == bv)
            {
                ++count;
            }
        }
    }
    return count;
}

// Internal topology-preparation step for compaction.
// The split itself never approves motion. It only expands the candidate space; every copy still
// passes the same strong validator before moving.
static void maybeSplitCompactionStars(
    Cage& cage,
    CompactionCandidateMode mode,
    std::vector<std::uint32_t>& originalOfVertex,
    CageCompactionStats& stats,
    std::vector<int>* persistentSplitRoots)
{
    if (persistentSplitRoots && persistentSplitRoots->size() != cage.vertices.size())
        throw std::runtime_error(
            "Persistent deformation split lineage does not match cage vertices before star splitting.");
    if (mode != CompactionCandidateMode::BoundarySplit &&
        mode != CompactionCandidateMode::BoundaryVertexEdgeSplit)
    {
        return;
    }

    const std::size_t originalVertexCount = cage.vertices.size();
    std::vector<unsigned char> boundary = computeBoundaryVertices(cage);
    std::vector<std::vector<std::uint32_t>> incident = buildIncidentTetsPerVertex(cage);
    const int requiredSharedOtherVertices =
        mode == CompactionCandidateMode::BoundarySplit ? 1 : 2;

    for (std::uint32_t v = 0; v < static_cast<std::uint32_t>(originalVertexCount); ++v)
    {
        if (!boundary[static_cast<std::size_t>(v)] || incident[static_cast<std::size_t>(v)].size() <= 1u)
        {
            continue;
        }

        const std::vector<std::uint32_t>& oneRing = incident[static_cast<std::size_t>(v)];
        const std::size_t n = oneRing.size();
        std::vector<int> component(n, -1);
        int componentCount = 0;
        for (std::size_t seed = 0; seed < n; ++seed)
        {
            if (component[seed] >= 0)
            {
                continue;
            }
            component[seed] = componentCount;
            std::vector<std::size_t> stack(1u, seed);
            while (!stack.empty())
            {
                const std::size_t a = stack.back();
                stack.pop_back();
                for (std::size_t b = 0; b < n; ++b)
                {
                    if (component[b] >= 0)
                    {
                        continue;
                    }
                    const Tet& ta = cage.tets[static_cast<std::size_t>(oneRing[a])];
                    const Tet& tb = cage.tets[static_cast<std::size_t>(oneRing[b])];
                    if (sharedOtherVertexCount(ta, tb, v) >= requiredSharedOtherVertices)
                    {
                        component[b] = componentCount;
                        stack.push_back(b);
                    }
                }
            }
            ++componentCount;
        }

        if (componentCount <= 1)
        {
            continue;
        }

        std::vector<std::uint32_t> componentVertex(static_cast<std::size_t>(componentCount), v);
        for (int c = 1; c < componentCount; ++c)
        {
            if (cage.vertices.size() > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()))
            {
                throw std::runtime_error("Cage compaction split produced too many vertices for 32-bit indices.");
            }
            componentVertex[static_cast<std::size_t>(c)] = static_cast<std::uint32_t>(cage.vertices.size());
            cage.vertices.push_back(cage.vertices[static_cast<std::size_t>(v)]);
            originalOfVertex.push_back(v);
            if (persistentSplitRoots)
                persistentSplitRoots->push_back(
                    (*persistentSplitRoots)[static_cast<std::size_t>(v)]);
            ++stats.createdSplitCopies;
        }

        for (std::size_t local = 0; local < n; ++local)
        {
            const int c = component[local];
            if (c <= 0)
            {
                continue;
            }
            Tet& tet = cage.tets[static_cast<std::size_t>(oneRing[local])];
            const std::uint32_t replacement = componentVertex[static_cast<std::size_t>(c)];
            for (std::uint32_t& tv : tet.v)
            {
                if (tv == v)
                {
                    tv = replacement;
                    break;
                }
            }
        }
    }
}

// Internal compaction scale helper.
// Scale-relative defaults make the shrink pass behave similarly across object-space unit systems.
static double meanCageTetEdgeLength(const Cage& cage)
{
    double sum = 0.0;
    std::size_t count = 0;
    for (const Tet& tet : cage.tets)
    {
        const std::array<Vec3, 4> tv = tetPositionsFromCage(cage, tet);
        for (int i = 0; i < 4; ++i)
        {
            for (int j = i + 1; j < 4; ++j)
            {
                sum += norm(tv[static_cast<std::size_t>(i)] - tv[static_cast<std::size_t>(j)]);
                ++count;
            }
        }
    }
    return count == 0u ? 1.0 : std::max(sum / static_cast<double>(count), 1e-30);
}

// Internal tet-quality validation helper.
// The ratio is zero for slivers/collapses and stays dimensionless.
static double minAltitudeOverMaxEdge(const std::array<Vec3, 4>& tv)
{
    const double vol6 = std::fabs(signedTetVolume6(tv[0], tv[1], tv[2], tv[3]));
    if (!std::isfinite(vol6) || vol6 <= 1e-30)
    {
        return 0.0;
    }

    double maxEdge = 0.0;
    for (int i = 0; i < 4; ++i)
    {
        for (int j = i + 1; j < 4; ++j)
        {
            maxEdge = std::max(maxEdge, norm(tv[static_cast<std::size_t>(i)] - tv[static_cast<std::size_t>(j)]));
        }
    }
    if (maxEdge <= 1e-30)
    {
        return 0.0;
    }

    static constexpr int Faces[4][3] = {
        { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 }
    };
    double minAltitude = std::numeric_limits<double>::max();
    for (int f = 0; f < 4; ++f)
    {
        const Vec3& a = tv[Faces[f][0]];
        const Vec3& b = tv[Faces[f][1]];
        const Vec3& c = tv[Faces[f][2]];
        const double area2 = norm(cross(b - a, c - a));
        if (area2 <= 1e-30)
        {
            return 0.0;
        }
        minAltitude = std::min(minAltitude, vol6 / area2);
    }
    return minAltitude / maxEdge;
}

// Internal compaction validation helper.
// Validation only touches tets incident to the candidate, so replacing the one candidate corner is
// enough to test a proposed move.
static std::array<Vec3, 4> movedTetPositionsForCandidate(
    const Cage& cage,
    const Tet& tet,
    std::uint32_t candidateVertex,
    const Vec3& movedPosition)
{
    std::array<Vec3, 4> tv = tetPositionsFromCage(cage, tet);
    for (int k = 0; k < 4; ++k)
    {
        if (tet.v[static_cast<std::size_t>(k)] == candidateVertex)
        {
            tv[static_cast<std::size_t>(k)] = movedPosition;
        }
    }
    return tv;
}

// Internal cage compaction acceptance predicate.
// A move must preserve reference scratch containment, introduce no new clipped source-triangle
// area, and keep tet orientation/volume/quality healthy.
static CompactionRejectReason validateCompactionMove(
    const Cage& cage,
    const ObjMesh& mesh,
    const TriangleBVH& triangleBVH,
    const std::vector<CompactionScratchTet>& scratch,
    const std::vector<double>& originalVolumes6,
    std::uint32_t candidateVertex,
    const std::vector<std::uint32_t>& incidentTets,
    const Vec3& movedPosition,
    double containmentEps,
    double areaTolerance,
    double minVolumeRatio,
    double minAltitudeRatio)
{
    if (!isFinite(movedPosition))
    {
        return CompactionRejectReason::NonFinite;
    }

    std::vector<int> candidateTriangles;
    std::vector<Vec3> poly;
    std::vector<Vec3> tmp;

    for (std::uint32_t tiU32 : incidentTets)
    {
        const std::size_t ti = static_cast<std::size_t>(tiU32);
        const Tet& tet = cage.tets[ti];
        const std::array<Vec3, 4> tv = movedTetPositionsForCandidate(cage, tet, candidateVertex, movedPosition);
        const double vol6 = signedTetVolume6(tv[0], tv[1], tv[2], tv[3]);
        if (!std::isfinite(vol6))
        {
            return CompactionRejectReason::NonFinite;
        }

        const double oldVol6 = originalVolumes6[ti];
        if (oldVol6 == 0.0 || (oldVol6 > 0.0) != (vol6 > 0.0))
        {
            return CompactionRejectReason::Orientation;
        }
        const double oldAbs = std::fabs(oldVol6);
        if (std::fabs(vol6) < oldAbs * minVolumeRatio)
        {
            return CompactionRejectReason::Volume;
        }
        if (minAltitudeOverMaxEdge(tv) < minAltitudeRatio)
        {
            return CompactionRejectReason::Shape;
        }

        for (const Vec3& p : scratch[ti].clippedVertices)
        {
            std::array<double, 4> bary{};
            if (!computeTetBarycentric(tv, p, bary))
            {
                return CompactionRejectReason::NonFinite;
            }
            for (double b : bary)
            {
                if (b < -containmentEps)
                {
                    return CompactionRejectReason::Containment;
                }
            }
        }

        const double edgeLen = std::max(maxTetEdgeLength(tv), 1e-30);
        const double clipEps = std::max(edgeLen * 1e-12, 1e-15);
        const double areaEps = std::max(edgeLen * edgeLen * 1e-18, 1e-30);
        const std::array<ClipPlane, 4> planes = makeTetClipPlanes(tv, 0.0);
        const AABB movedBounds = computeTetBounds(tv);
        triangleBVH.collectOverlappingTriangles(movedBounds, candidateTriangles, clipEps);
        for (const auto& oldArea : scratch[ti].sourceTriangleAreas)
        {
            candidateTriangles.push_back(oldArea.first);
        }
        std::sort(candidateTriangles.begin(), candidateTriangles.end());
        candidateTriangles.erase(std::unique(candidateTriangles.begin(), candidateTriangles.end()), candidateTriangles.end());

        for (int triIndex : candidateTriangles)
        {
            const Triangle& tri = mesh.triangles[static_cast<std::size_t>(triIndex)];
            const Vec3& a = mesh.vertices[static_cast<std::size_t>(tri.v[0])];
            const Vec3& b = mesh.vertices[static_cast<std::size_t>(tri.v[1])];
            const Vec3& c = mesh.vertices[static_cast<std::size_t>(tri.v[2])];
            double newArea = 0.0;
            if (clipTriangleToPlanes(a, b, c, planes, clipEps, poly, tmp))
            {
                const double doubledArea = polygonDoubledArea(poly);
                if (doubledArea > areaEps)
                {
                    newArea = 0.5 * doubledArea;
                }
            }
            if (newArea > lookupScratchArea(scratch[ti].sourceTriangleAreas, triIndex) + areaTolerance)
            {
                return CompactionRejectReason::NewArea;
            }
        }
    }
    return CompactionRejectReason::None;
}

// Internal compaction work item.
// Conflict coloring ensures candidates of the same color do not share any incident tetrahedron and
// can therefore be evaluated in parallel.
struct CompactionCandidate
{
    std::uint32_t vertex = 0u;
    std::vector<std::uint32_t> incidentTets;
};

// Internal compaction candidate classifier.
// The final legality of each move is still decided by validateCompactionMove.
static std::vector<CompactionCandidate> buildCompactionCandidates(
    const Cage& cage,
    const std::vector<CompactionScratchTet>& scratch,
    const std::vector<std::uint32_t>& originalOfVertex,
    CompactionCandidateMode mode,
    double conservativeContactEps)
{
    std::vector<unsigned char> boundary = computeBoundaryVertices(cage);
    std::vector<std::vector<std::uint32_t>> incident = buildIncidentTetsPerVertex(cage);
    std::vector<unsigned char> originalBlocked;
    if (mode == CompactionCandidateMode::ConservativeContact)
    {
        originalBlocked = markConservativeContactBlockedVertices(cage, scratch, conservativeContactEps);
    }

    std::vector<CompactionCandidate> candidates;
    for (std::uint32_t v = 0; v < static_cast<std::uint32_t>(cage.vertices.size()); ++v)
    {
        if (!boundary[static_cast<std::size_t>(v)] || incident[static_cast<std::size_t>(v)].empty())
        {
            continue;
        }
        if (mode == CompactionCandidateMode::ConservativeContact)
        {
            const std::uint32_t original = originalOfVertex.empty() ? v : originalOfVertex[static_cast<std::size_t>(v)];
            if (original < originalBlocked.size() && originalBlocked[static_cast<std::size_t>(original)])
            {
                continue;
            }
        }
        CompactionCandidate c;
        c.vertex = v;
        c.incidentTets = incident[static_cast<std::size_t>(v)];
        candidates.push_back(std::move(c));
    }
    return candidates;
}

// Internal deterministic multithreading helper for compaction.
// Workers stage candidate results for one color; the caller commits those staged moves only after
// the parallel loop completes.
static std::vector<std::vector<std::size_t>> colorCompactionCandidates(
    const Cage& cage,
    const std::vector<CompactionCandidate>& candidates)
{
    std::vector<std::vector<std::size_t>> tetToCandidates(cage.tets.size());
    for (std::size_t ci = 0; ci < candidates.size(); ++ci)
    {
        for (std::uint32_t ti : candidates[ci].incidentTets)
        {
            tetToCandidates[static_cast<std::size_t>(ti)].push_back(ci);
        }
    }

    std::vector<int> colorOf(candidates.size(), -1);
    int colorCount = 0;
    for (std::size_t ci = 0; ci < candidates.size(); ++ci)
    {
        std::vector<unsigned char> used(static_cast<std::size_t>(std::max(colorCount, 1)), 0u);
        for (std::uint32_t ti : candidates[ci].incidentTets)
        {
            for (std::size_t other : tetToCandidates[static_cast<std::size_t>(ti)])
            {
                if (other >= ci)
                {
                    continue;
                }
                const int c = colorOf[other];
                if (c >= 0)
                {
                    if (static_cast<std::size_t>(c) >= used.size())
                    {
                        used.resize(static_cast<std::size_t>(c) + 1u, 0u);
                    }
                    used[static_cast<std::size_t>(c)] = 1u;
                }
            }
        }
        int chosen = 0;
        while (chosen < static_cast<int>(used.size()) && used[static_cast<std::size_t>(chosen)])
        {
            ++chosen;
        }
        colorOf[ci] = chosen;
        colorCount = std::max(colorCount, chosen + 1);
    }

    std::vector<std::vector<std::size_t>> colors(static_cast<std::size_t>(colorCount));
    for (std::size_t ci = 0; ci < candidates.size(); ++ci)
    {
        colors[static_cast<std::size_t>(colorOf[ci])].push_back(ci);
    }
    return colors;
}

// Internal compaction movement proposal helper.
// The candidate moves only toward padded scratch occupied bounds of its incident tets and is capped
// by maxMove.
static double proposeCompactionAxisMove(
    const Cage& cage,
    const std::vector<CompactionScratchTet>& scratch,
    const CompactionCandidate& candidate,
    int axis,
    double padding,
    double maxMove)
{
    bool haveScratch = false;
    double lo = std::numeric_limits<double>::max();
    double hi = -std::numeric_limits<double>::max();
    for (std::uint32_t ti : candidate.incidentTets)
    {
        for (const Vec3& p : scratch[static_cast<std::size_t>(ti)].clippedVertices)
        {
            const double v = component(p, axis);
            lo = std::min(lo, v);
            hi = std::max(hi, v);
            haveScratch = true;
        }
    }
    if (!haveScratch)
    {
        return 0.0;
    }

    lo -= padding;
    hi += padding;
    const double current = component(cage.vertices[static_cast<std::size_t>(candidate.vertex)], axis);
    double target = current;
    if (current < lo)
    {
        target = lo;
    }
    else if (current > hi)
    {
        target = hi;
    }
    else
    {
        return 0.0;
    }
    const double delta = target - current;
    if (delta > maxMove) return maxMove;
    if (delta < -maxMove) return -maxMove;
    return delta;
}

// Internal statistics helper.
static void addCompactionReject(CageCompactionStats& stats, CompactionRejectReason reason)
{
    switch (reason)
    {
    case CompactionRejectReason::Containment: ++stats.rejectedContainment; break;
    case CompactionRejectReason::NewArea: ++stats.rejectedNewArea; break;
    case CompactionRejectReason::Orientation: ++stats.rejectedOrientation; break;
    case CompactionRejectReason::Volume: ++stats.rejectedVolume; break;
    case CompactionRejectReason::Shape: ++stats.rejectedShape; break;
    case CompactionRejectReason::NonFinite: ++stats.rejectedNonFinite; break;
    case CompactionRejectReason::None: break;
    }
}

// Internal split-mode finalization helper.
// Copies that moved to distinct safe positions become real final vertices; same-position copies are
// remapped back together and then unused vertices are compacted.
static void weldSamePositionSplitCopies(
    Cage& cage,
    const std::vector<std::uint32_t>& originalOfVertex,
    double tolerance,
    CageCompactionStats& stats,
    std::vector<int>* persistentSplitRoots)
{
    if (originalOfVertex.size() != cage.vertices.size())
    {
        compactCageVertices(cage, persistentSplitRoots);
        return;
    }
    if (persistentSplitRoots && persistentSplitRoots->size() != cage.vertices.size())
        throw std::runtime_error(
            "Persistent deformation split lineage does not match cage vertices before weld-back.");

    std::vector<std::uint32_t> remap(cage.vertices.size());
    for (std::uint32_t i = 0; i < static_cast<std::uint32_t>(remap.size()); ++i)
    {
        remap[static_cast<std::size_t>(i)] = i;
    }

    for (std::size_t i = 0; i < cage.vertices.size(); ++i)
    {
        if (originalOfVertex[i] == i)
        {
            continue;
        }
        const std::uint32_t original = originalOfVertex[i];
        std::uint32_t representative = static_cast<std::uint32_t>(i);
        for (std::size_t j = 0; j < i; ++j)
        {
            if (originalOfVertex[j] != original)
            {
                continue;
            }
            if (norm(cage.vertices[i] - cage.vertices[j]) <= tolerance)
            {
                representative = remap[j];
                break;
            }
        }
        if (representative != i)
        {
            if (persistentSplitRoots &&
                (*persistentSplitRoots)[i] !=
                    (*persistentSplitRoots)[static_cast<std::size_t>(representative)])
            {
                throw std::runtime_error(
                    "Compaction attempted to weld vertices from different persistent deformation split roots.");
            }
            remap[i] = representative;
            ++stats.weldedSplitCopies;
        }
        else
        {
            ++stats.keptMovedSplitCopies;
        }
    }

    for (Tet& tet : cage.tets)
    {
        for (std::uint32_t& v : tet.v)
        {
            v = remap[static_cast<std::size_t>(v)];
        }
    }
    compactCageVertices(cage, persistentSplitRoots);
}

// Internal compaction statistics helper.
// These values are useful for spotting over-aggressive compaction settings.
static void updateFinalCompactionQualityStats(
    const Cage& cage,
    const std::vector<double>& originalVolumes6,
    CageCompactionStats& stats)
{
    double minVolumeRatio = std::numeric_limits<double>::max();
    double maxVolumeRatio = 0.0;
    double minQuality = std::numeric_limits<double>::max();
    for (std::size_t ti = 0; ti < cage.tets.size(); ++ti)
    {
        const std::array<Vec3, 4> tv = tetPositionsFromCage(cage, cage.tets[ti]);
        const double oldAbs = std::max(std::fabs(originalVolumes6[ti]), 1e-30);
        const double newAbs = std::fabs(signedTetVolume6(tv[0], tv[1], tv[2], tv[3]));
        const double ratio = newAbs / oldAbs;
        minVolumeRatio = std::min(minVolumeRatio, ratio);
        maxVolumeRatio = std::max(maxVolumeRatio, ratio);
        minQuality = std::min(minQuality, minAltitudeOverMaxEdge(tv));
    }
    if (!cage.tets.empty())
    {
        stats.minFinalVolumeRatio = static_cast<float>(minVolumeRatio);
        stats.maxFinalVolumeRatio = static_cast<float>(maxVolumeRatio);
        stats.minFinalAltitudeRatio = static_cast<float>(minQuality);
    }
}

// Internal implementation of CageBuildOptions::compaction. The pass builds a
// non-augmented ownership snapshot, evaluates safe boundary/split-candidate moves
// with graph-colored parallelism, then finalizes topology and quality statistics.
static CageCompactionStats compactCageGeometry(
    Cage& cage,
    const ObjMesh& mesh,
    const CageCompactionOptions& options,
    int fallbackThreadCount,
    std::vector<int>* persistentSplitRoots)
{
    CageCompactionStats stats;
    stats.enabled = options.enabled;
    stats.candidateMode = options.candidateMode;
    if (!options.enabled || cage.tets.empty())
    {
        return stats;
    }

    const int threadCount = options.threadCount != 0 ? options.threadCount : fallbackThreadCount;
    TriangleBVH triangleBVH(mesh);
    std::vector<std::uint32_t> originalOfVertex(cage.vertices.size());
    for (std::uint32_t i = 0; i < static_cast<std::uint32_t>(originalOfVertex.size()); ++i)
    {
        originalOfVertex[static_cast<std::size_t>(i)] = i;
    }

    std::vector<CompactionScratchTet> scratch = buildCompactionScratchClip(cage, mesh, triangleBVH, threadCount, stats);
    if (stats.scratchClippedTetCount == 0u)
    {
        return stats;
    }

    std::vector<double> originalVolumes6;
    originalVolumes6.reserve(cage.tets.size());
    for (const Tet& tet : cage.tets)
    {
        const std::array<Vec3, 4> tv = tetPositionsFromCage(cage, tet);
        originalVolumes6.push_back(signedTetVolume6(tv[0], tv[1], tv[2], tv[3]));
    }

    maybeSplitCompactionStars(
        cage, options.candidateMode, originalOfVertex, stats,
        persistentSplitRoots);

    const double meanEdge = meanCageTetEdgeLength(cage);
    const double padding = options.occupiedBoundsPadding > 0.0f
        ? static_cast<double>(options.occupiedBoundsPadding)
        : meanEdge * 0.01;
    const double maxMove = meanEdge * std::max(0.0, static_cast<double>(options.maxMoveFraction));
    const double containmentEps = options.containmentEpsilon > 0.0f
        ? static_cast<double>(options.containmentEpsilon)
        : 1e-9;
    const double conservativeContactEps = std::max(containmentEps, 1e-6);
    const double areaTolerance = options.areaGainTolerance > 0.0f
        ? static_cast<double>(options.areaGainTolerance)
        : meanEdge * meanEdge * 1e-10;
    const double minVolumeRatio = std::max(0.0, static_cast<double>(options.minVolumeRatio));
    const double minAltitudeRatio = std::max(0.0, static_cast<double>(options.minAltitudeRatio));
    const int binaryIterations = std::max(1, options.binarySearchIterations);

    std::vector<CompactionCandidate> candidates = buildCompactionCandidates(
        cage,
        scratch,
        originalOfVertex,
        options.candidateMode,
        conservativeContactEps);
    stats.candidateCount = candidates.size();

    if (!candidates.empty() && maxMove > 0.0)
    {
        std::vector<std::vector<std::size_t>> colors = colorCompactionCandidates(cage, candidates);
        double acceptedMoveSum = 0.0;

        for (int axis = 0; axis < 3; ++axis)
        {
            for (const std::vector<std::size_t>& color : colors)
            {
                std::vector<unsigned char> accepted(color.size(), 0u);
                std::vector<Vec3> staged(color.size());
                std::vector<CompactionRejectReason> reject(color.size(), CompactionRejectReason::None);

                parallelForRanges(
                    color.size(),
                    threadCount,
                    [&](std::size_t begin, std::size_t end)
                    {
                        for (std::size_t local = begin; local < end; ++local)
                        {
                            const CompactionCandidate& candidate = candidates[color[local]];
                            const double delta = proposeCompactionAxisMove(
                                cage,
                                scratch,
                                candidate,
                                axis,
                                padding,
                                maxMove);
                            if (delta == 0.0)
                            {
                                continue;
                            }

                            const Vec3 original = cage.vertices[static_cast<std::size_t>(candidate.vertex)];
                            auto movedByFraction = [&](double fraction) -> Vec3
                            {
                                Vec3 p = original;
                                setComponent(p, axis, component(original, axis) + delta * fraction);
                                return p;
                            };

                            CompactionRejectReason reason = validateCompactionMove(
                                cage,
                                mesh,
                                triangleBVH,
                                scratch,
                                originalVolumes6,
                                candidate.vertex,
                                candidate.incidentTets,
                                movedByFraction(1.0),
                                containmentEps,
                                areaTolerance,
                                minVolumeRatio,
                                minAltitudeRatio);

                            double best = 0.0;
                            if (reason == CompactionRejectReason::None)
                            {
                                best = 1.0;
                            }
                            else
                            {
                                double lo = 0.0;
                                double hi = 1.0;
                                CompactionRejectReason lastReason = reason;
                                for (int iter = 0; iter < binaryIterations; ++iter)
                                {
                                    const double mid = 0.5 * (lo + hi);
                                    CompactionRejectReason midReason = validateCompactionMove(
                                        cage,
                                        mesh,
                                        triangleBVH,
                                        scratch,
                                        originalVolumes6,
                                        candidate.vertex,
                                        candidate.incidentTets,
                                        movedByFraction(mid),
                                        containmentEps,
                                        areaTolerance,
                                        minVolumeRatio,
                                        minAltitudeRatio);
                                    if (midReason == CompactionRejectReason::None)
                                    {
                                        lo = mid;
                                    }
                                    else
                                    {
                                        hi = mid;
                                        lastReason = midReason;
                                    }
                                }
                                best = lo;
                                reason = lastReason;
                            }

                            if (std::fabs(delta * best) > meanEdge * 1e-10)
                            {
                                staged[local] = movedByFraction(best);
                                accepted[local] = 1u;
                            }
                            else
                            {
                                reject[local] = reason;
                            }
                        }
                    });

                for (std::size_t local = 0; local < color.size(); ++local)
                {
                    const CompactionCandidate& candidate = candidates[color[local]];
                    if (accepted[local])
                    {
                        const Vec3 originalPosition = cage.vertices[static_cast<std::size_t>(candidate.vertex)];
                        const double moveLen = norm(staged[local] - originalPosition);
                        cage.vertices[static_cast<std::size_t>(candidate.vertex)] = staged[local];
                        ++stats.acceptedMoveCount;
                        acceptedMoveSum += moveLen;
                        stats.maxAcceptedMove = std::max(stats.maxAcceptedMove, static_cast<float>(moveLen));
                    }
                    else if (reject[local] != CompactionRejectReason::None)
                    {
                        addCompactionReject(stats, reject[local]);
                    }
                }
            }
        }

        if (stats.acceptedMoveCount > 0u)
        {
            stats.averageAcceptedMove = static_cast<float>(acceptedMoveSum / static_cast<double>(stats.acceptedMoveCount));
        }
    }

    weldSamePositionSplitCopies(
        cage, originalOfVertex, meanEdge * 1e-9, stats,
        persistentSplitRoots);
    updateFinalCompactionQualityStats(cage, originalVolumes6, stats);
    return stats;
}

// Reconstructs a 3D point from four cage vertices and tet barycentrics.
// This is the differentiable map optimized by the refinement stage.
static Vec3 recombineBarycentric(
    const std::vector<Vec3>& cageVertices,
    const OptimizerSample& sample)
{
    Vec3 p;
    for (int k = 0; k < 4; ++k)
    {
        p += cageVertices[static_cast<std::size_t>(sample.cageVertex[static_cast<std::size_t>(k)])] *
            sample.bary[static_cast<std::size_t>(k)];
    }
    return p;
}

// Evaluates a stored source-triangle barycentric coordinate on a target keyframe mesh.
// This provides the high-resolution target point for the refinement loss.
static Vec3 evaluateSourceTriangleCorrespondence(
    const ObjMesh& targetMesh,
    const OptimizerSample& sample)
{
    if (sample.sourceTriangleIndex >= targetMesh.triangles.size())
    {
        throw std::runtime_error("Embedded source triangle index is out of range for the target keyframe mesh.");
    }

    const Triangle& tri = targetMesh.triangles[static_cast<std::size_t>(sample.sourceTriangleIndex)];
    const Vec3& a = targetMesh.vertices[static_cast<std::size_t>(tri.v[0])];
    const Vec3& b = targetMesh.vertices[static_cast<std::size_t>(tri.v[1])];
    const Vec3& c = targetMesh.vertices[static_cast<std::size_t>(tri.v[2])];
    return a * sample.sourceTriangleBary[0] +
        b * sample.sourceTriangleBary[1] +
        c * sample.sourceTriangleBary[2];
}

// Precomputes edges and tet incidence for cage regularization.
// The optimizer uses this topology for edge-length, volume, and Laplacian penalties.
static OptimizerTopology makeOptimizerTopology(const TetCageMesh& cage)
{
    validateTetCageIndexCount(cage);

    OptimizerTopology topo;
    topo.tets.reserve(cage.tetrahedra.size() / 4u);
    std::vector<std::pair<std::uint32_t, std::uint32_t>> edges;
    edges.reserve(cage.tetrahedra.size() / 4u * 6u);

    auto checkedIndex = [&](int idx) -> std::uint32_t
    {
        if (idx < 0 || idx >= static_cast<int>(cage.vertices.size()))
        {
            throw std::runtime_error("TetCageMesh.tetrahedra contains an out-of-range vertex index.");
        }
        return static_cast<std::uint32_t>(idx);
    };

    auto addEdge = [&](std::uint32_t a, std::uint32_t b)
    {
        if (a > b)
        {
            std::swap(a, b);
        }
        edges.emplace_back(a, b);
    };

    for (std::size_t i = 0; i < cage.tetrahedra.size(); i += 4u)
    {
        Tet tet;
        tet.v = {
            checkedIndex(cage.tetrahedra[i + 0u]),
            checkedIndex(cage.tetrahedra[i + 1u]),
            checkedIndex(cage.tetrahedra[i + 2u]),
            checkedIndex(cage.tetrahedra[i + 3u])
        };
        topo.tets.push_back(tet);

        addEdge(tet.v[0], tet.v[1]);
        addEdge(tet.v[0], tet.v[2]);
        addEdge(tet.v[0], tet.v[3]);
        addEdge(tet.v[1], tet.v[2]);
        addEdge(tet.v[1], tet.v[3]);
        addEdge(tet.v[2], tet.v[3]);
    }

    std::sort(edges.begin(), edges.end());
    edges.erase(std::unique(edges.begin(), edges.end()), edges.end());
    topo.edges = std::move(edges);
    return topo;
}

// Flattens EmbeddedTetSurface into a contiguous optimizer sample array.
// Both CPU and GPU optimizers use this compact representation.
static std::vector<OptimizerSample> flattenEmbeddedSurfaceSamples(const EmbeddedTetSurface& embedded)
{
    std::vector<OptimizerSample> samples;
    samples.reserve(embedded.vertexCount);

    for (const EmbeddedTetMesh& tetMesh : embedded.tetMeshes)
    {
        for (const EmbeddedTetVertex& v : tetMesh.vertices)
        {
            OptimizerSample s;
            for (int k = 0; k < 4; ++k)
            {
                const int idx = v.cageVertex[static_cast<std::size_t>(k)];
                if (idx < 0)
                {
                    throw std::runtime_error("EmbeddedTetSurface contains a negative cage vertex index.");
                }
                s.cageVertex[static_cast<std::size_t>(k)] = static_cast<std::uint32_t>(idx);
            }
            s.bary = {
                static_cast<double>(v.barycentric.x),
                static_cast<double>(v.barycentric.y),
                static_cast<double>(v.barycentric.z),
                static_cast<double>(v.barycentric.w)
            };
            if (v.sourceTriangleIndex < 0)
            {
                throw std::runtime_error("EmbeddedTetSurface contains a missing source triangle correspondence.");
            }
            s.sourceTriangleIndex = static_cast<std::uint32_t>(v.sourceTriangleIndex);
            s.sourceTriangleBary = {
                static_cast<double>(v.sourceTriangleBarycentric.x),
                static_cast<double>(v.sourceTriangleBarycentric.y),
                static_cast<double>(v.sourceTriangleBarycentric.z)
            };
            if (tetMesh.tetIndex < 0)
            {
                throw std::runtime_error("EmbeddedTetSurface contains a negative tet index.");
            }
            s.tetIndex = static_cast<std::uint32_t>(tetMesh.tetIndex);
            samples.push_back(s);
        }
    }

    return samples;
}

// Optional source-triangle filter derived from a deformation-region-separated
// cage's local per-tet clipping domains. A domain contains exact ownership plus
// one full-index-shared face-neighbor halo; it is deliberately non-transitive.
struct ComponentSourceTriangleFilter
{
    std::vector<std::vector<int>> activeTrianglesByTet;

    bool enabled() const
    {
        return !activeTrianglesByTet.empty();
    }

    bool permits(std::size_t tetIndex, int activeTriangleIndex) const
    {
        if (!enabled()) return true;
        if (tetIndex >= activeTrianglesByTet.size())
            throw std::runtime_error(
                "Source-triangle local filter received an invalid tet index.");
        const std::vector<int>& allowed = activeTrianglesByTet[tetIndex];
        return std::binary_search(
            allowed.begin(), allowed.end(), activeTriangleIndex);
    }
};

// Validates original-source-domain CSR attached by deformation-region
// separation and maps the explicit per-tet clipping halo into the active domain.
// When only exact ownership is supplied, reconstruct the one-face halo from
// the cage's full-index-shared face adjacency.
static ComponentSourceTriangleFilter makeComponentSourceTriangleFilter(
    const TetCageMesh& cage,
    std::size_t originalSourceTriangleCount,
    const TriangleExclusionResult* exclusion)
{
    ComponentSourceTriangleFilter out;
    const bool haveExplicitClippingDomains =
        !cage.tetClippingSourceTriangleOffsets.empty() ||
        !cage.tetClippingSourceTriangleIndices.empty();
    const std::vector<int>& domainOffsets = haveExplicitClippingDomains
        ? cage.tetClippingSourceTriangleOffsets
        : cage.tetSourceTriangleOffsets;
    const std::vector<int>& domainIndices = haveExplicitClippingDomains
        ? cage.tetClippingSourceTriangleIndices
        : cage.tetSourceTriangleIndices;
    if (domainOffsets.empty() && domainIndices.empty())
    {
        return out;
    }

    const std::size_t tetCount = cage.tetrahedra.size() / 4u;
    if (domainOffsets.size() != tetCount + 1u ||
        domainOffsets.empty() ||
        domainOffsets.front() != 0 ||
        domainOffsets.back() < 0 ||
        static_cast<std::size_t>(domainOffsets.back()) != domainIndices.size())
    {
        throw std::runtime_error(
            "TetCageMesh local clipping source-triangle CSR arrays are inconsistent.");
    }

    std::vector<int> originalToActive(originalSourceTriangleCount, -1);
    if (exclusion)
    {
        for (std::size_t activeTriangle = 0;
             activeTriangle < exclusion->activeSourceTriangleOriginalIndices.size();
             ++activeTriangle)
        {
            const int original =
                exclusion->activeSourceTriangleOriginalIndices[activeTriangle];
            if (original < 0 ||
                static_cast<std::size_t>(original) >= originalSourceTriangleCount)
            {
                throw std::runtime_error(
                    "Triangle exclusion contains an invalid original triangle ID.");
            }
            originalToActive[static_cast<std::size_t>(original)] =
                static_cast<int>(activeTriangle);
        }
    }
    else
    {
        for (std::size_t triangle = 0; triangle < originalSourceTriangleCount; ++triangle)
            originalToActive[triangle] = static_cast<int>(triangle);
    }

    std::vector<std::vector<int>> sourceDomainsByTet(tetCount);
    for (std::size_t tetIndex = 0; tetIndex < tetCount; ++tetIndex)
    {
        std::vector<int>& activeDomain = sourceDomainsByTet[tetIndex];
        const int begin = domainOffsets[tetIndex];
        const int end = domainOffsets[tetIndex + 1u];
        if (begin < 0 || end < begin ||
            static_cast<std::size_t>(end) > domainIndices.size())
        {
            throw std::runtime_error(
                "TetCageMesh local clipping source-triangle CSR offsets are invalid.");
        }
        for (int cursor = begin; cursor < end; ++cursor)
        {
            const int original = domainIndices[
                static_cast<std::size_t>(cursor)];
            if (original < 0 ||
                static_cast<std::size_t>(original) >= originalSourceTriangleCount)
            {
                throw std::runtime_error(
                    "TetCageMesh tet source-triangle domain contains an invalid original triangle ID.");
            }
            const int active = originalToActive[static_cast<std::size_t>(original)];
            if (active < 0)
            {
                throw std::runtime_error(
                    "TetCageMesh tet source-triangle domain references an excluded triangle.");
            }
            activeDomain.push_back(active);
        }
        std::sort(activeDomain.begin(), activeDomain.end());
        activeDomain.erase(
            std::unique(activeDomain.begin(), activeDomain.end()),
            activeDomain.end());
    }

    if (!haveExplicitClippingDomains)
    {
        std::vector<region_separation::IndexTet> tets(tetCount);
        for (std::size_t tetIndex = 0; tetIndex < tetCount; ++tetIndex)
        {
            for (std::size_t corner = 0; corner < 4u; ++corner)
            {
                const int vertex = cage.tetrahedra[tetIndex * 4u + corner];
                if (vertex < 0 || static_cast<std::size_t>(vertex) >= cage.vertices.size())
                    throw std::runtime_error(
                        "TetCageMesh tetrahedron references an invalid vertex while building the local source-triangle filter.");
                tets[tetIndex].v[corner] = static_cast<std::uint32_t>(vertex);
            }
        }
        sourceDomainsByTet =
            region_separation::buildLocalClippingSourceTriangleDomains(
                tets, sourceDomainsByTet);
    }
    out.activeTrianglesByTet = std::move(sourceDomainsByTet);
    return out;
}

// Builds non-augmented embedded clipped-surface samples from frame 0.
// The result is the static correspondence structure reused by reconstruction stats and refinement.
static EmbeddedTetSurface buildEmbeddedSurfaceSamplesInternal(
    const TriangleMesh& sourceMesh,
    const TetCageMesh& cage,
    int threadCount,
    const ComponentSourceTriangleFilter* sourceTriangleFilter = nullptr)
{
    TetCageAPI::detail::validateTriangleMesh(sourceMesh);
    validateTetCageIndexCount(cage);

    const std::size_t tetCount = cage.tetrahedra.size() / 4u;
    ObjMesh internalMesh = toInternalMesh(sourceMesh);
    TriangleBVH triangleBVH(internalMesh);

    std::vector<EmbeddedTetMesh> perTet(tetCount);

    parallelForRanges(
        tetCount,
        threadCount,
        [&](std::size_t begin, std::size_t end)
        {
            std::vector<int> candidateTriangles;
            std::vector<ClipVertexWithSourceTriangle> poly;
            std::vector<ClipVertexWithSourceTriangle> tmp;

            for (std::size_t tetIndex = begin; tetIndex < end; ++tetIndex)
            {
                EmbeddedTetMesh embeddedTet;
                embeddedTet.tetIndex = static_cast<int>(tetIndex);

                std::size_t tetBase = tetIndex * 4u;
                std::array<int, 4> cageVertexIndices = {
                    cage.tetrahedra[tetBase + 0u],
                    cage.tetrahedra[tetBase + 1u],
                    cage.tetrahedra[tetBase + 2u],
                    cage.tetrahedra[tetBase + 3u]
                };

                std::array<Vec3, 4> tv = tetPositionsFromPublic(cage, tetIndex);
                const double edgeLen = std::max(maxTetEdgeLength(tv), 1e-30);
                const double clipEps = std::max(edgeLen * 1e-12, 1e-15);
                const double areaEps = std::max(edgeLen * edgeLen * 1e-18, 1e-30);

                const AABB tetBounds = computeTetBounds(tv);
                const std::array<ClipPlane, 4> planes = makeTetClipPlanes(tv, 0.0);
                triangleBVH.collectOverlappingTriangles(tetBounds, candidateTriangles, clipEps);

                for (int triIndex : candidateTriangles)
                {
                    if (sourceTriangleFilter &&
                        !sourceTriangleFilter->permits(tetIndex, triIndex))
                    {
                        continue;
                    }
                    const Triangle& tri = internalMesh.triangles[static_cast<std::size_t>(triIndex)];
                    ClipVertexWithSourceTriangle a;
                    a.p = internalMesh.vertices[static_cast<std::size_t>(tri.v[0])];
                    a.triBary = { 1.0, 0.0, 0.0 };
                    ClipVertexWithSourceTriangle b;
                    b.p = internalMesh.vertices[static_cast<std::size_t>(tri.v[1])];
                    b.triBary = { 0.0, 1.0, 0.0 };
                    ClipVertexWithSourceTriangle c;
                    c.p = internalMesh.vertices[static_cast<std::size_t>(tri.v[2])];
                    c.triBary = { 0.0, 0.0, 1.0 };

                    if (!clipPositionedTriangleToPlanes(
                            a, b, c, planes, clipEps,
                            [](const ClipVertexWithSourceTriangle& p0,
                               const ClipVertexWithSourceTriangle& p1,
                               double t)
                            {
                                return interpolateSourceTriangleClipVertex(p0, p1, t);
                            },
                            poly, tmp))
                    {
                        continue;
                    }
                    if (positionedPolygonDoubledArea(poly) <= areaEps)
                    {
                        continue;
                    }

                    const int baseIndex = static_cast<int>(embeddedTet.vertices.size());
                    for (const ClipVertexWithSourceTriangle& cp : poly)
                    {
                        std::array<double, 4> bary{};
                        if (!computeTetBarycentric(tv, cp.p, bary))
                        {
                            continue;
                        }

                        EmbeddedTetVertex v;
                        v.position = toVec3f(cp.p);
                        v.barycentric = vec4f(
                            static_cast<float>(bary[0]),
                            static_cast<float>(bary[1]),
                            static_cast<float>(bary[2]),
                            static_cast<float>(bary[3]));
                        v.cageVertex = cageVertexIndices;
                        v.sourceTriangleIndex = triIndex;
                        v.sourceTriangleBarycentric = vec3f(
                            static_cast<float>(cp.triBary[0]),
                            static_cast<float>(cp.triBary[1]),
                            static_cast<float>(cp.triBary[2]));
                        embeddedTet.vertices.push_back(v);
                    }

                    const int added = static_cast<int>(embeddedTet.vertices.size()) - baseIndex;
                    if (added >= 3)
                    {
                        for (int j = 1; j + 1 < added; ++j)
                        {
                            embeddedTet.indices.push_back(baseIndex);
                            embeddedTet.indices.push_back(baseIndex + j);
                            embeddedTet.indices.push_back(baseIndex + j + 1);
                        }
                        ++embeddedTet.fragmentCount;
                    }
                }

                perTet[tetIndex] = std::move(embeddedTet);
            }
        });

    EmbeddedTetSurface out;
    out.tetMeshes = std::move(perTet);
    for (const EmbeddedTetMesh& tetMesh : out.tetMeshes)
    {
        out.vertexCount += tetMesh.vertices.size();
        out.triangleCount += tetMesh.indices.size() / 3u;
    }
    return out;
}

// Adds a scaled vector contribution to an accumulator.
// Gradient and regularization helpers use this to keep formulas concise.
static void addScaled(Vec3& dst, const Vec3& src, double scale)
{
    dst.x += src.x * scale;
    dst.y += src.y * scale;
    dst.z += src.z * scale;
}

// Adds cage regularization loss and gradients to an existing gradient buffer.
// This includes anchor, edge-length, volume, and Laplacian displacement terms.
static double addRegularizationLossAndGradient(
    const std::vector<Vec3>& current,
    const std::vector<Vec3>& start,
    const OptimizerTopology& topo,
    const std::vector<double>& restEdgeLengths,
    const std::vector<double>& restVolumes6,
    const CageOptimizationOptions& options,
    std::vector<Vec3>* gradient)
{
    double loss = 0.0;

    const double anchorWeight = std::max(0.0, static_cast<double>(options.anchorWeight));
    if (anchorWeight > 0.0 && !current.empty())
    {
        const double scale = anchorWeight / static_cast<double>(current.size());
        for (std::size_t i = 0; i < current.size(); ++i)
        {
            const Vec3 d = current[i] - start[i];
            loss += scale * norm2(d);
            if (gradient)
            {
                addScaled((*gradient)[i], d, 2.0 * scale);
            }
        }
    }

    const double edgeWeight = std::max(0.0, static_cast<double>(options.edgeLengthWeight));
    if (edgeWeight > 0.0 && !topo.edges.empty())
    {
        const double scale = edgeWeight / static_cast<double>(topo.edges.size());
        for (std::size_t e = 0; e < topo.edges.size(); ++e)
        {
            const std::uint32_t ia = topo.edges[e].first;
            const std::uint32_t ib = topo.edges[e].second;
            const Vec3 diff = current[ia] - current[ib];
            const double len = std::sqrt(std::max(norm2(diff), 1e-30));
            const double delta = len - restEdgeLengths[e];
            loss += scale * delta * delta;
            if (gradient && len > 1e-30)
            {
                const double gscale = 2.0 * scale * delta / len;
                addScaled((*gradient)[ia], diff, gscale);
                addScaled((*gradient)[ib], diff, -gscale);
            }
        }
    }

    const double smoothWeight = std::max(0.0, static_cast<double>(options.laplacianWeight));
    if (smoothWeight > 0.0 && !topo.edges.empty())
    {
        const double scale = smoothWeight / static_cast<double>(topo.edges.size());
        for (const auto& edge : topo.edges)
        {
            const std::uint32_t ia = edge.first;
            const std::uint32_t ib = edge.second;
            const Vec3 displacementA = current[ia] - start[ia];
            const Vec3 displacementB = current[ib] - start[ib];
            const Vec3 diff = displacementA - displacementB;
            loss += scale * norm2(diff);
            if (gradient)
            {
                addScaled((*gradient)[ia], diff, 2.0 * scale);
                addScaled((*gradient)[ib], diff, -2.0 * scale);
            }
        }
    }

    const double volumeWeight = std::max(0.0, static_cast<double>(options.volumeWeight));
    if (volumeWeight > 0.0 && !topo.tets.empty())
    {
        const double scale = volumeWeight / static_cast<double>(topo.tets.size());
        for (std::size_t ti = 0; ti < topo.tets.size(); ++ti)
        {
            const Tet& tet = topo.tets[ti];
            const Vec3& a = current[tet.v[0]];
            const Vec3& b = current[tet.v[1]];
            const Vec3& c = current[tet.v[2]];
            const Vec3& d = current[tet.v[3]];
            const double vol6 = signedTetVolume6(a, b, c, d);
            const double denom = std::max(std::fabs(restVolumes6[ti]), 1e-30);
            const double rel = (vol6 - restVolumes6[ti]) / denom;
            loss += scale * rel * rel;

            if (gradient)
            {
                const Vec3 gb = cross(c - a, d - a);
                const Vec3 gc = cross(d - a, b - a);
                const Vec3 gd = cross(b - a, c - a);
                const Vec3 ga = (gb + gc + gd) * -1.0;
                const double gscale = 2.0 * scale * rel / denom;
                addScaled((*gradient)[tet.v[0]], ga, gscale);
                addScaled((*gradient)[tet.v[1]], gb, gscale);
                addScaled((*gradient)[tet.v[2]], gc, gscale);
                addScaled((*gradient)[tet.v[3]], gd, gscale);
            }
        }
    }

    return loss;
}

// Internal helper for least-squares initialization and unconstrained-vertex detection.
// The sum of squared barycentric weights approximates the diagonal of B^T B for the linearized data
// term.
static std::vector<double> computeSampleInfluenceWeights(
    const std::vector<OptimizerSample>& samples,
    std::size_t cageVertexCount)
{
    std::vector<double> weights(cageVertexCount, 0.0);
    for (const OptimizerSample& sample : samples)
    {
        for (int k = 0; k < 4; ++k)
        {
            const std::size_t v = static_cast<std::size_t>(sample.cageVertex[static_cast<std::size_t>(k)]);
            if (v >= cageVertexCount)
            {
                throw std::runtime_error("Optimizer sample references a cage vertex outside the cage.");
            }
            const double b = sample.bary[static_cast<std::size_t>(k)];
            weights[v] += b * b;
        }
    }
    return weights;
}

// Provides a block-Jacobi least-squares initializer for cage keyframes.
// For fixed source-triangle correspondences, v_recomp = B*C is linear in cage vertex positions.
// This routine iteratively solves a diagonally preconditioned normal equation with an optional
// anchor to the binding cage, making Adam/AdamW refinement start closer to the full-data optimum.
static void leastSquaresInitializeCageVertices(
    std::vector<Vec3>& current,
    const std::vector<Vec3>& start,
    const std::vector<OptimizerSample>& samples,
    const ObjMesh& targetMesh,
    const CageOptimizationOptions& options)
{
    if (!options.leastSquaresInitialization || options.leastSquaresInitializationIterations <= 0 || samples.empty())
    {
        return;
    }

    const double anchor = std::max(0.0, static_cast<double>(options.leastSquaresInitializationAnchorWeight));
    std::vector<Vec3> next(current.size());
    std::vector<Vec3> rhs(current.size());
    std::vector<double> diag(current.size(), 0.0);

    for (int iter = 0; iter < options.leastSquaresInitializationIterations; ++iter)
    {
        std::fill(rhs.begin(), rhs.end(), Vec3{});
        std::fill(diag.begin(), diag.end(), 0.0);

        for (const OptimizerSample& sample : samples)
        {
            const Vec3 q = evaluateSourceTriangleCorrespondence(targetMesh, sample);
            for (int corner = 0; corner < 4; ++corner)
            {
                const std::size_t vi = static_cast<std::size_t>(sample.cageVertex[static_cast<std::size_t>(corner)]);
                const double bi = sample.bary[static_cast<std::size_t>(corner)];
                Vec3 residualTarget = q;
                for (int other = 0; other < 4; ++other)
                {
                    if (other == corner) continue;
                    residualTarget = residualTarget - current[sample.cageVertex[static_cast<std::size_t>(other)]] *
                        sample.bary[static_cast<std::size_t>(other)];
                }
                rhs[vi] += residualTarget * bi;
                diag[vi] += bi * bi;
            }
        }

        for (std::size_t i = 0; i < current.size(); ++i)
        {
            const double d = diag[i] + anchor;
            if (d > 1.0e-30 && std::isfinite(d))
            {
                next[i] = (rhs[i] + start[i] * anchor) / d;
            }
            else
            {
                next[i] = current[i];
            }
        }
        current.swap(next);
    }
}

// Implements optional Laplacian propagation for weak/unconstrained cage vertices.
// Directly constrained vertices keep their displacement. Weak vertices iteratively average
// neighboring displacement so isolated cage vertices do not remain arbitrary after least-squares
// initialization.
static std::size_t propagateUnconstrainedCageVertexDisplacements(
    std::vector<Vec3>& current,
    const std::vector<Vec3>& start,
    const OptimizerTopology& topo,
    const std::vector<double>& influenceWeights,
    const CageOptimizationOptions& options)
{
    if (!options.propagateUnconstrainedVertices || options.unconstrainedPropagationIterations <= 0 || current.empty())
    {
        return 0u;
    }

    const double threshold = std::max(0.0, static_cast<double>(options.unconstrainedVertexWeightThreshold));
    std::vector<std::vector<std::uint32_t>> neighbors(current.size());
    for (const auto& e : topo.edges)
    {
        if (e.first < neighbors.size() && e.second < neighbors.size())
        {
            neighbors[e.first].push_back(e.second);
            neighbors[e.second].push_back(e.first);
        }
    }

    std::vector<unsigned char> constrained(current.size(), 0u);
    std::size_t weakCount = 0u;
    for (std::size_t i = 0; i < current.size(); ++i)
    {
        const bool isConstrained = i < influenceWeights.size() && influenceWeights[i] > threshold;
        constrained[i] = isConstrained ? 1u : 0u;
        if (!isConstrained)
        {
            ++weakCount;
        }
    }
    if (weakCount == 0u)
    {
        return 0u;
    }

    std::vector<Vec3> displacement(current.size());
    for (std::size_t i = 0; i < current.size(); ++i)
    {
        displacement[i] = current[i] - start[i];
    }
    std::vector<Vec3> next = displacement;

    for (int iter = 0; iter < options.unconstrainedPropagationIterations; ++iter)
    {
        for (std::size_t i = 0; i < current.size(); ++i)
        {
            if (constrained[i] || neighbors[i].empty())
            {
                next[i] = displacement[i];
                continue;
            }
            Vec3 avg{};
            for (std::uint32_t n : neighbors[i])
            {
                avg += displacement[n];
            }
            next[i] = avg / static_cast<double>(neighbors[i].size());
        }
        displacement.swap(next);
    }

    for (std::size_t i = 0; i < current.size(); ++i)
    {
        if (!constrained[i])
        {
            current[i] = start[i] + displacement[i];
        }
    }
    return weakCount;
}

// Internal optimizer safeguard used for gradient clipping and max-step clamping.
// Returns true when clamping occurred.
static bool clampVectorLength(Vec3& v, double maxLength)
{
    if (!(maxLength > 0.0) || !std::isfinite(maxLength))
    {
        return false;
    }
    const double len2 = norm2(v);
    const double max2 = maxLength * maxLength;
    if (len2 > max2 && len2 > 1.0e-300)
    {
        v = v * (maxLength / std::sqrt(len2));
        return true;
    }
    return false;
}

// Computes the correspondence data loss for a cage pose.
// It compares tet-reconstructed embedded samples against linked keyframe surface points.
static double computeDataLoss(
    const std::vector<Vec3>& current,
    const std::vector<OptimizerSample>& samples,
    const ObjMesh& targetMesh,
    const CageOptimizationOptions& options,
    std::size_t* targetPointEvaluationCount = nullptr)
{
    if (samples.empty())
    {
        return 0.0;
    }

    // Full-data loss checks can dominate long optimization runs. Evaluate fixed
    // contiguous blocks in parallel for large sample sets, then merge block sums
    // in index order so the result is deterministic for a given sample count and
    // thread setting. Small checks stay serial to avoid thread-launch overhead.
    const unsigned int workerCount = normalizedThreadCount(
        options.threadCount,
        samples.size());
    if (workerCount <= 1u || samples.size() < 4096u)
    {
        double squaredDistanceSum = 0.0;
        for (const OptimizerSample& sample : samples)
        {
            const Vec3 p = recombineBarycentric(current, sample);
            const Vec3 q = evaluateSourceTriangleCorrespondence(targetMesh, sample);
            squaredDistanceSum += norm2(p - q);
        }
        if (targetPointEvaluationCount)
        {
            *targetPointEvaluationCount += samples.size();
        }
        return static_cast<double>(options.dataWeight) *
            squaredDistanceSum / static_cast<double>(samples.size());
    }

    const std::size_t blockCount = std::min<std::size_t>(
        samples.size(),
        std::max<std::size_t>(1u, static_cast<std::size_t>(workerCount) * 4u));
    const std::size_t blockSize =
        (samples.size() + blockCount - 1u) / blockCount;
    std::vector<double> blockSums(blockCount, 0.0);

    core::parallelForStatic(
        0u,
        blockCount,
        options.threadCount,
        [&](std::size_t blockIndex)
        {
            const std::size_t begin = blockIndex * blockSize;
            const std::size_t end = std::min(samples.size(), begin + blockSize);
            double local = 0.0;
            for (std::size_t sampleIndex = begin; sampleIndex < end; ++sampleIndex)
            {
                const OptimizerSample& sample = samples[sampleIndex];
                const Vec3 p = recombineBarycentric(current, sample);
                const Vec3 q = evaluateSourceTriangleCorrespondence(targetMesh, sample);
                local += norm2(p - q);
            }
            blockSums[blockIndex] = local;
        },
        1u);

    double squaredDistanceSum = 0.0;
    for (double blockSum : blockSums)
    {
        squaredDistanceSum += blockSum;
    }
    if (targetPointEvaluationCount)
    {
        *targetPointEvaluationCount += samples.size();
    }
    return static_cast<double>(options.dataWeight) *
        squaredDistanceSum / static_cast<double>(samples.size());
}

// Returns a safe scale for bbox-relative optimizer learning rates.
// A value of one is used for degenerate meshes so relative learning rates remain finite.
static double meshBoundingBoxDiagonalOrOne(const ObjMesh& mesh)
{
    // The optimizer learning rate is normally specified as a fraction of the
    // target mesh bounding-box diagonal. This turns a dimensionless value such
    // as 1e-3 into an object-space step. Degenerate meshes fall back to 1.0 so
    // the API still behaves predictably for tiny test cases.
    if (mesh.vertices.empty())
    {
        return 1.0;
    }

    const AABB bounds = computeMeshBounds(mesh);
    const double diagonal = norm(bounds.extent());
    if (!std::isfinite(diagonal) || diagonal <= 1e-30)
    {
        return 1.0;
    }
    return diagonal;
}

// Converts relative or absolute optimizer learning-rate options into object-space units.
// Relative learning rate is scaled by the target keyframe bounding-box diagonal.
static double effectiveOptimizationLearningRate(
    const ObjMesh& targetMesh,
    const CageOptimizationOptions& options,
    double* outScale = nullptr)
{
    const double scale = meshBoundingBoxDiagonalOrOne(targetMesh);
    if (outScale)
    {
        *outScale = scale;
    }

    if (options.useAbsoluteLearningRate)
    {
        return static_cast<double>(options.absoluteLearningRate);
    }
    return static_cast<double>(options.learningRate) * scale;
}

// Thread-local accumulator for reconstruction distance statistics.
// Multiple accumulators are merged after parallel loops to avoid contention while computing
// min/mean/RMS/max distances.
struct DistanceStatsAccumulator
{
    std::size_t count = 0;
    double sum = 0.0;
    double sumSquared = 0.0;
    double minDistance = std::numeric_limits<double>::infinity();
    double maxDistance = 0.0;

    // Adds one distance sample to a reconstruction statistics accumulator.
    // The accumulator tracks min, max, mean, RMS, and mean squared distance.
    void add(double distance)
    {
        if (!std::isfinite(distance))
        {
            throw std::runtime_error("Non-finite reconstruction distance encountered.");
        }
        ++count;
        sum += distance;
        sumSquared += distance * distance;
        minDistance = std::min(minDistance, distance);
        maxDistance = std::max(maxDistance, distance);
    }

    // Merges another thread-local distance accumulator into this one.
    // Parallel statistics calls use this to combine worker results safely.
    void merge(const DistanceStatsAccumulator& other)
    {
        if (other.count == 0u)
        {
            return;
        }
        count += other.count;
        sum += other.sum;
        sumSquared += other.sumSquared;
        minDistance = std::min(minDistance, other.minDistance);
        maxDistance = std::max(maxDistance, other.maxDistance);
    }
};

// Converts an accumulator into the public reconstruction stats struct.
// It handles empty-sample cases and computes average/RMS values.
static EmbeddedSurfaceDistanceStats finalizeDistanceStats(const DistanceStatsAccumulator& acc)
{
    EmbeddedSurfaceDistanceStats out;
    out.sampleCount = acc.count;
    if (acc.count == 0u)
    {
        return out;
    }

    const double inv = 1.0 / static_cast<double>(acc.count);
    out.minDistance = acc.minDistance;
    out.maxDistance = acc.maxDistance;
    out.averageDistance = acc.sum * inv;
    out.meanSquaredDistance = acc.sumSquared * inv;
    out.rmsDistance = std::sqrt(std::max(0.0, out.meanSquaredDistance));
    return out;
}

// Reconstructs one sample while validating its cage indices. Diagnostics use this checked path;
// optimizer hot loops use recombineBarycentric(...) after validating their sample set once.
static Vec3 recombineBarycentricChecked(
    const std::vector<Vec3>& cageVertices,
    const OptimizerSample& sample)
{
    Vec3 p;
    for (int k = 0; k < 4; ++k)
    {
        const std::uint32_t index = sample.cageVertex[static_cast<std::size_t>(k)];
        if (index >= cageVertices.size())
        {
            throw std::runtime_error("EmbeddedTetSurface contains a cage vertex index outside the supplied cage vertex array.");
        }
        p += cageVertices[static_cast<std::size_t>(index)] *
            sample.bary[static_cast<std::size_t>(k)];
    }
    return p;
}

// Computes reconstruction distance statistics in internal precision.
// The public wrappers expose these values for console and CSV reporting.
static EmbeddedSurfaceDistanceStats computeEmbeddedSurfaceDistanceStatsInternal(
    const ObjMesh& targetMesh,
    const EmbeddedTetSurface& embedded,
    const std::vector<vec3f>& cageVertices,
    int threadCount)
{
    if (threadCount < 0)
    {
        throw std::runtime_error("Thread count must be non-negative. Use 0 for automatic thread count.");
    }

    std::vector<OptimizerSample> samples = flattenEmbeddedSurfaceSamples(embedded);
    if (samples.empty())
    {
        return EmbeddedSurfaceDistanceStats{};
    }

    const std::vector<Vec3> current = toVec3Vector(cageVertices);
    DistanceStatsAccumulator total;
    std::mutex totalMutex;

    parallelForRanges(
        samples.size(),
        threadCount,
        [&](std::size_t begin, std::size_t end)
        {
            DistanceStatsAccumulator local;
            for (std::size_t i = begin; i < end; ++i)
            {
                const OptimizerSample& sample = samples[i];
                const Vec3 p = recombineBarycentricChecked(current, sample);
                const Vec3 q = evaluateSourceTriangleCorrespondence(targetMesh, sample);
                const Vec3 r = p - q;
                local.add(std::sqrt(std::max(0.0, norm2(r))));
            }

            std::lock_guard<std::mutex> lock(totalMutex);
            total.merge(local);
        });

    return finalizeDistanceStats(total);
}


// Computes deterministic per-tet reconstruction statistics from embedded correspondences.
// Tets are independent and are evaluated in parallel.
static EmbeddedSurfacePerTetDistanceStats computeEmbeddedSurfacePerTetDistanceStatsInternal(
    const ObjMesh& targetMesh,
    const EmbeddedTetSurface& embedded,
    const std::vector<vec3f>& cageVertices,
    int threadCount)
{
    if (threadCount < 0)
    {
        throw std::runtime_error("Thread count must be non-negative. Use 0 for automatic thread count.");
    }

    EmbeddedSurfacePerTetDistanceStats out;
    out.perTet.resize(embedded.tetMeshes.size());
    if (embedded.tetMeshes.empty())
    {
        return out;
    }

    const std::vector<Vec3> current = toVec3Vector(cageVertices);

    parallelForRanges(
        embedded.tetMeshes.size(),
        threadCount,
        [&](std::size_t begin, std::size_t end)
        {
            for (std::size_t tetMeshIndex = begin; tetMeshIndex < end; ++tetMeshIndex)
            {
                const EmbeddedTetMesh& tetMesh = embedded.tetMeshes[tetMeshIndex];
                DistanceStatsAccumulator acc;
                for (const EmbeddedTetVertex& embeddedVertex : tetMesh.vertices)
                {
                    OptimizerSample sample;
                    for (int k = 0; k < 4; ++k)
                    {
                        const int cageIndex = embeddedVertex.cageVertex[static_cast<std::size_t>(k)];
                        if (cageIndex < 0)
                        {
                            throw std::runtime_error("EmbeddedTetSurface contains a negative cage vertex index.");
                        }
                        sample.cageVertex[static_cast<std::size_t>(k)] = static_cast<std::uint32_t>(cageIndex);
                    }
                    sample.bary = {
                        static_cast<double>(embeddedVertex.barycentric.x),
                        static_cast<double>(embeddedVertex.barycentric.y),
                        static_cast<double>(embeddedVertex.barycentric.z),
                        static_cast<double>(embeddedVertex.barycentric.w)
                    };
                    if (embeddedVertex.sourceTriangleIndex < 0)
                    {
                        throw std::runtime_error("EmbeddedTetSurface contains a missing source triangle correspondence.");
                    }
                    sample.sourceTriangleIndex = static_cast<std::uint32_t>(embeddedVertex.sourceTriangleIndex);
                    sample.sourceTriangleBary = {
                        static_cast<double>(embeddedVertex.sourceTriangleBarycentric.x),
                        static_cast<double>(embeddedVertex.sourceTriangleBarycentric.y),
                        static_cast<double>(embeddedVertex.sourceTriangleBarycentric.z)
                    };
                    sample.tetIndex = tetMesh.tetIndex < 0 ? 0u : static_cast<std::uint32_t>(tetMesh.tetIndex);

                    const Vec3 p = recombineBarycentricChecked(current, sample);
                    const Vec3 q = evaluateSourceTriangleCorrespondence(targetMesh, sample);
                    const Vec3 r = p - q;
                    acc.add(std::sqrt(std::max(0.0, norm2(r))));
                }
                out.perTet[tetMeshIndex] = finalizeDistanceStats(acc);
            }
        });

    return out;
}


// Accumulates stochastic or full-batch data gradients for CPU refinement.
// Each sample contributes to the four cage vertices of its containing tet.
struct CpuDataGradientScratch
{
    std::vector<std::vector<Vec3>> localGradients;
};

static void accumulateDataGradient(
    const std::vector<Vec3>& current,
    const std::vector<OptimizerSample>& samples,
    const std::vector<std::size_t>& batchIndices,
    const ObjMesh& targetMesh,
    const CageOptimizationOptions& options,
    std::vector<Vec3>& gradient,
    std::size_t* targetPointEvaluationCount,
    CpuDataGradientScratch& scratch)
{
    if (batchIndices.empty())
    {
        return;
    }

    const double dataWeight = std::max(0.0, static_cast<double>(options.dataWeight));
    if (dataWeight <= 0.0)
    {
        return;
    }

    const double gscale = 2.0 * dataWeight / static_cast<double>(batchIndices.size());

    auto accumulateRange = [&](std::size_t begin, std::size_t end, std::vector<Vec3>& localGradient)
    {
        for (std::size_t j = begin; j < end; ++j)
        {
            const std::size_t sampleIndex = batchIndices[j];
            if (sampleIndex >= samples.size())
            {
                throw std::runtime_error("Internal error: stochastic batch sample index is out of range.");
            }

            const OptimizerSample& sample = samples[sampleIndex];
            const Vec3 p = recombineBarycentric(current, sample);
            const Vec3 q = evaluateSourceTriangleCorrespondence(targetMesh, sample);
            const Vec3 r = p - q;
            for (int k = 0; k < 4; ++k)
            {
                addScaled(
                    localGradient[sample.cageVertex[static_cast<std::size_t>(k)]],
                    r,
                    gscale * sample.bary[static_cast<std::size_t>(k)]);
            }
        }
    };

    const unsigned int workerCount = gradient.size() < 32u
        ? 1u
        : fixedBlockWorkerCount(options.threadCount, batchIndices.size(), 64u);
    if (workerCount <= 1u)
    {
        accumulateRange(0u, batchIndices.size(), gradient);
        if (targetPointEvaluationCount)
        {
            *targetPointEvaluationCount += batchIndices.size();
        }
        return;
    }

    auto& localGradients = scratch.localGradients;
    localGradients.resize(static_cast<std::size_t>(workerCount));
    for (auto& local : localGradients)
        local.assign(gradient.size(), Vec3{});
    runFixedWorkerBlocks(
        batchIndices.size(),
        workerCount,
        [&](unsigned int workerIndex, std::size_t begin, std::size_t end)
        {
            accumulateRange(
                begin,
                end,
                localGradients[static_cast<std::size_t>(workerIndex)]);
        });

    for (const std::vector<Vec3>& local : localGradients)
    {
        for (std::size_t i = 0; i < gradient.size(); ++i)
        {
            gradient[i] += local[i];
        }
    }

    if (targetPointEvaluationCount)
    {
        *targetPointEvaluationCount += batchIndices.size();
    }
}


// Internal state for optional CPU-side prioritized mini-batch sampling.
// weightedTets and cumulativeScores form a simple cumulative distribution over tetrahedra. The
// distribution is rebuilt from current reconstruction errors at the configured refresh interval.
struct CpuTetPriorityDistribution
{
    std::vector<std::size_t> weightedTets;
    std::vector<double> cumulativeScores;
    double totalScore = 0.0;
};

// Internal helper for high-error-tet priority sampling.
// This preserves the original flattened sample indices; batch generation can therefore draw either
// uniformly from all samples or from the samples associated with a selected high-error tet.
static std::vector<std::vector<std::size_t>> makeCpuSamplesByTet(
    const std::vector<OptimizerSample>& samples,
    std::size_t tetCount)
{
    std::vector<std::vector<std::size_t>> samplesByTet(tetCount);
    for (std::size_t i = 0; i < samples.size(); ++i)
    {
        const std::size_t tetIndex = static_cast<std::size_t>(samples[i].tetIndex);
        if (tetIndex >= tetCount)
        {
            throw std::runtime_error("Embedded optimizer sample references a tetrahedron outside the cage topology.");
        }
        samplesByTet[tetIndex].push_back(i);
    }
    return samplesByTet;
}

// Internal multi-threaded score computation for CPU priority batching.
// The score is meanSquaredError^priorityAlpha * sampleCount^prioritySampleCountPower. This mirrors
// the D3D12 priority policy while staying in the header-only portable CPU path. Thread-local
// accumulators avoid locks in the hot loop.
static std::vector<double> computeCpuTetPriorityScores(
    const std::vector<Vec3>& current,
    const std::vector<OptimizerSample>& samples,
    const ObjMesh& targetMesh,
    std::size_t tetCount,
    const CageOptimizationOptions& options)
{
    std::vector<double> globalSum(tetCount, 0.0);
    std::vector<std::uint32_t> globalCount(tetCount, 0u);
    if (samples.empty() || tetCount == 0u)
    {
        return globalSum;
    }

    const unsigned int workerCount = tetCount < 16u
        ? 1u
        : fixedBlockWorkerCount(options.threadCount, samples.size(), 2048u);
    auto accumulateRange = [&](std::size_t begin, std::size_t end, std::vector<double>& localSum, std::vector<std::uint32_t>& localCount)
    {
        for (std::size_t i = begin; i < end; ++i)
        {
            const OptimizerSample& sample = samples[i];
            const std::size_t tetIndex = static_cast<std::size_t>(sample.tetIndex);
            if (tetIndex >= tetCount)
            {
                throw std::runtime_error("Embedded optimizer sample references a tetrahedron outside the cage topology.");
            }
            const Vec3 p = recombineBarycentric(current, sample);
            const Vec3 q = evaluateSourceTriangleCorrespondence(targetMesh, sample);
            localSum[tetIndex] += norm2(p - q);
            ++localCount[tetIndex];
        }
    };

    if (workerCount <= 1u)
    {
        accumulateRange(0u, samples.size(), globalSum, globalCount);
    }
    else
    {
        std::vector<std::vector<double>> localSums(
            static_cast<std::size_t>(workerCount),
            std::vector<double>(tetCount, 0.0));
        std::vector<std::vector<std::uint32_t>> localCounts(
            static_cast<std::size_t>(workerCount),
            std::vector<std::uint32_t>(tetCount, 0u));
        runFixedWorkerBlocks(
            samples.size(),
            workerCount,
            [&](unsigned int workerIndex, std::size_t begin, std::size_t end)
            {
                accumulateRange(
                    begin,
                    end,
                    localSums[static_cast<std::size_t>(workerIndex)],
                    localCounts[static_cast<std::size_t>(workerIndex)]);
            });

        for (unsigned int workerIndex = 0u; workerIndex < workerCount; ++workerIndex)
        {
            for (std::size_t tet = 0; tet < tetCount; ++tet)
            {
                globalSum[tet] += localSums[static_cast<std::size_t>(workerIndex)][tet];
                globalCount[tet] += localCounts[static_cast<std::size_t>(workerIndex)][tet];
            }
        }
    }

    const double alpha = std::max(0.0, static_cast<double>(options.priorityAlpha));
    const double countPower = std::max(0.0, static_cast<double>(options.prioritySampleCountPower));
    std::vector<double> scores(tetCount, 0.0);
    for (std::size_t tet = 0; tet < tetCount; ++tet)
    {
        if (globalCount[tet] == 0u)
        {
            continue;
        }
        const double meanError = globalSum[tet] / static_cast<double>(globalCount[tet]);
        const double errorTerm = (alpha == 0.0) ? 1.0 : std::pow(std::max(0.0, meanError), alpha);
        const double countTerm = (countPower == 0.0) ? 1.0 : std::pow(static_cast<double>(globalCount[tet]), countPower);
        scores[tet] = errorTerm * countTerm;
    }
    return scores;
}

// Internal helper for the optional CPU high-error-tet sampler.
// Empty tets or zero-error tets are omitted. If all scores are zero, the caller falls back to
// uniform sample selection.
static CpuTetPriorityDistribution rebuildCpuTetPriorityDistribution(
    const std::vector<double>& scores,
    const std::vector<std::vector<std::size_t>>& samplesByTet)
{
    CpuTetPriorityDistribution out;
    out.weightedTets.reserve(scores.size());
    out.cumulativeScores.reserve(scores.size());
    for (std::size_t tet = 0; tet < scores.size(); ++tet)
    {
        if (scores[tet] > 0.0 && tet < samplesByTet.size() && !samplesByTet[tet].empty())
        {
            out.totalScore += scores[tet];
            out.weightedTets.push_back(tet);
            out.cumulativeScores.push_back(out.totalScore);
        }
    }
    return out;
}

// Internal batch generator for prioritized CPU refinement.
// Sampling is with replacement, matching the existing stochastic CPU optimizer style. Full-data
// best-cage tracking remains unchanged, so the returned cage is still selected by the unbiased full
// reconstruction error.
static void fillCpuPriorityBatchIndices(
    std::vector<std::size_t>& batchIndices,
    const std::vector<OptimizerSample>& samples,
    const std::vector<std::vector<std::size_t>>& samplesByTet,
    const CpuTetPriorityDistribution& distribution,
    const CageOptimizationOptions& options,
    std::uint32_t& rngState)
{
    if (samples.empty())
    {
        return;
    }

    const double uniformFraction = std::min(1.0, std::max(0.0, static_cast<double>(options.priorityUniformFraction)));
    auto nextUnit = [&]() -> double
    {
        return static_cast<double>(nextRandomU32(rngState)) /
            static_cast<double>(std::numeric_limits<std::uint32_t>::max());
    };
    auto uniformSample = [&]() -> std::size_t
    {
        return static_cast<std::size_t>(nextRandomU32(rngState)) % samples.size();
    };
    auto prioritySample = [&]() -> std::size_t
    {
        if (distribution.weightedTets.empty() || distribution.totalScore <= 0.0)
        {
            return uniformSample();
        }
        const double r = nextUnit() * distribution.totalScore;
        const auto it = std::lower_bound(distribution.cumulativeScores.begin(), distribution.cumulativeScores.end(), r);
        std::size_t pos = static_cast<std::size_t>(std::distance(distribution.cumulativeScores.begin(), it));
        if (pos >= distribution.weightedTets.size())
        {
            pos = distribution.weightedTets.size() - 1u;
        }
        const std::vector<std::size_t>& tetSamples = samplesByTet[distribution.weightedTets[pos]];
        if (tetSamples.empty())
        {
            return uniformSample();
        }
        return tetSamples[static_cast<std::size_t>(nextRandomU32(rngState)) % tetSamples.size()];
    };

    for (std::size_t j = 0; j < batchIndices.size(); ++j)
    {
        batchIndices[j] = (nextUnit() < uniformFraction) ? uniformSample() : prioritySample();
    }
}

// Runs the CPU cage-refinement optimizer for one keyframe.
// It supports AdamW, Adam, and SGD-momentum, plus best-cage tracking to reject worse stochastic
// iterates. If prioritizeHighErrorTets is enabled, mini-batches are drawn from a
// uniform/high-error-tet mixture and priority scores are refreshed with a multi-threaded CPU pass.
static OptimizedCageKeyframe optimizeCageForKeyframeInternal(
    const ObjMesh& targetMesh,
    const TetCageMesh& cageTopology,
    const EmbeddedTetSurface& embedded,
    const std::vector<vec3f>& initialCageVertices,
    const CageOptimizationOptions& options,
    const ObjMesh* learningRateScaleMesh = nullptr)
{
    if (initialCageVertices.size() != cageTopology.vertices.size())
    {
        throw std::runtime_error("Initial cage vertex array size must match TetCageMesh.vertices size.");
    }
    if (options.iterations < 0)
    {
        throw std::runtime_error("CageOptimizationOptions::iterations must be non-negative.");
    }
    if (options.batchSize < 0)
    {
        throw std::runtime_error("CageOptimizationOptions::batchSize must be non-negative.");
    }
    if (options.threadCount < 0)
    {
        throw std::runtime_error("CageOptimizationOptions::threadCount must be non-negative.");
    }
    if (options.learningRate < 0.0f)
    {
        throw std::runtime_error("CageOptimizationOptions::learningRate must be non-negative.");
    }
    if (options.absoluteLearningRate < 0.0f)
    {
        throw std::runtime_error("CageOptimizationOptions::absoluteLearningRate must be non-negative.");
    }
    if (options.bestCageCheckInterval <= 0)
    {
        throw std::runtime_error("CageOptimizationOptions::bestCageCheckInterval must be positive.");
    }
    if (options.beta1 < 0.0f || options.beta1 >= 1.0f || options.beta2 < 0.0f || options.beta2 >= 1.0f)
    {
        throw std::runtime_error("CageOptimizationOptions beta values must be in [0, 1).");
    }
    if (options.epsilon <= 0.0f)
    {
        throw std::runtime_error("CageOptimizationOptions::epsilon must be positive.");
    }
    if (options.priorityRefreshInterval < 0)
    {
        throw std::runtime_error("CageOptimizationOptions::priorityRefreshInterval must be non-negative.");
    }
    if (options.priorityUniformFraction < 0.0f || options.priorityUniformFraction > 1.0f)
    {
        throw std::runtime_error("CageOptimizationOptions::priorityUniformFraction must be in [0, 1].");
    }
    if (options.priorityAlpha < 0.0f || options.prioritySampleCountPower < 0.0f)
    {
        throw std::runtime_error("CageOptimizationOptions priority exponents must be non-negative.");
    }
    if (options.leastSquaresInitializationIterations < 0 || options.unconstrainedPropagationIterations < 0)
    {
        throw std::runtime_error("CageOptimizationOptions initialization iteration counts must be non-negative.");
    }
    if (options.normalWeight < 0.0f || options.leastSquaresInitializationAnchorWeight < 0.0f ||
        options.unconstrainedVertexWeightThreshold < 0.0f || options.gradientClipRelative < 0.0f ||
        options.maxStepRelative < 0.0f)
    {
        throw std::runtime_error("CageOptimizationOptions weights and relative clamps must be non-negative.");
    }

    std::vector<OptimizerSample> samples = flattenEmbeddedSurfaceSamples(embedded);
    if (samples.empty())
    {
        throw std::runtime_error("EmbeddedTetSurface contains no samples. The source surface may not intersect the tetrahedral cage.");
    }

    std::vector<Vec3> current = toVec3Vector(initialCageVertices);
    const std::vector<Vec3> start = current;

    // Optional linear least-squares initializer and unconstrained-vertex propagation.
    // These are applied before rest-shape regularization data is measured so the
    // optimizer remains anchored to the original binding cage while starting from
    // a better data-fit pose.
    const OptimizerTopology topo = makeOptimizerTopology(cageTopology);
    if (options.leastSquaresInitialization)
    {
        leastSquaresInitializeCageVertices(current, start, samples, targetMesh, options);
    }
    const std::vector<double> influenceWeights = computeSampleInfluenceWeights(samples, current.size());
    const std::size_t weakVertexCount = propagateUnconstrainedCageVertexDisplacements(
        current, start, topo, influenceWeights, options);

    std::vector<double> restEdgeLengths;
    restEdgeLengths.reserve(topo.edges.size());
    for (const auto& edge : topo.edges)
    {
        restEdgeLengths.push_back(norm(start[edge.first] - start[edge.second]));
    }

    std::vector<double> restVolumes6;
    restVolumes6.reserve(topo.tets.size());
    for (const Tet& tet : topo.tets)
    {
        restVolumes6.push_back(signedTetVolume6(
            start[tet.v[0]], start[tet.v[1]], start[tet.v[2]], start[tet.v[3]]));
    }

    if (targetMesh.triangles.empty())
    {
        throw std::runtime_error("Target keyframe mesh has no triangles.");
    }

    std::vector<Vec3> gradient(current.size());
    std::vector<Vec3> m(current.size());
    std::vector<Vec3> v(current.size());
    std::vector<Vec3> velocity(current.size());

    std::uint32_t rngState = options.randomSeed == 0u ? 1337u : options.randomSeed;
    const std::size_t requestedBatch = static_cast<std::size_t>(options.batchSize);
    const bool fullBatch = requestedBatch == 0u || requestedBatch >= samples.size();
    const std::size_t batchSize = fullBatch ? samples.size() : requestedBatch;
    const bool useHighErrorTetPriority = !fullBatch && options.prioritizeHighErrorTets;
    const int priorityRefreshInterval = useHighErrorTetPriority ? options.priorityRefreshInterval : 0;
    double learningRateScale = 1.0;
    const ObjMesh& scaleMesh = learningRateScaleMesh ? *learningRateScaleMesh : targetMesh;
    const double lr = effectiveOptimizationLearningRate(scaleMesh, options, &learningRateScale);
    const double beta1 = static_cast<double>(options.beta1);
    const double beta2 = static_cast<double>(options.beta2);
    const double eps = static_cast<double>(options.epsilon);
    OptimizedCageKeyframe result;
    result.stats.sampleCount = samples.size();
    result.stats.embeddedTriangleCount = embedded.triangleCount;
    result.stats.learningRateScale = static_cast<float>(learningRateScale);
    result.stats.effectiveLearningRate = static_cast<float>(lr);
    result.stats.usedAbsoluteLearningRate = options.useAbsoluteLearningRate;
    result.stats.usedLeastSquaresInitialization = options.leastSquaresInitialization;
    result.stats.usedUnconstrainedPropagation = options.propagateUnconstrainedVertices;
    result.stats.weakOrUnconstrainedVertexCount = weakVertexCount;

    const double initialDataLoss = computeDataLoss(
        current, samples, targetMesh, options, &result.stats.targetPointEvaluations);
    const double initialTotalLoss = initialDataLoss + addRegularizationLossAndGradient(
        current, start, topo, restEdgeLengths, restVolumes6, options, nullptr);
    result.stats.initialDataLoss = static_cast<float>(initialDataLoss);
    result.stats.initialTotalLoss = static_cast<float>(initialTotalLoss);

    std::vector<Vec3> best = current;
    double bestDataLoss = initialDataLoss;
    double bestTotalLoss = initialTotalLoss;
    int bestIteration = 0;

    // Optional high-error-tet priority sampling for the portable CPU optimizer.
    // The grouping is static, but the per-tet distribution can be refreshed from
    // the current cage every priorityRefreshInterval iterations. The expensive
    // score computation is multi-threaded when options.threadCount permits it;
    // the existing accumulateDataGradient(...) call below then consumes the
    // selected batch using the same multi-threaded gradient accumulation path as
    // uniform CPU mini-batches.
    std::vector<std::vector<std::size_t>> prioritySamplesByTet;
    CpuTetPriorityDistribution priorityDistribution;
    if (useHighErrorTetPriority)
    {
        prioritySamplesByTet = makeCpuSamplesByTet(samples, topo.tets.size());
        priorityDistribution = rebuildCpuTetPriorityDistribution(
            computeCpuTetPriorityScores(current, samples, targetMesh, topo.tets.size(), options),
            prioritySamplesByTet);
    }

    std::vector<std::size_t> batchIndices(batchSize);
    CpuDataGradientScratch dataGradientScratch;
    if (fullBatch)
    {
        for (std::size_t j = 0; j < batchSize; ++j)
        {
            batchIndices[j] = j;
        }
    }

    for (int iter = 1; iter <= options.iterations; ++iter)
    {
        std::fill(gradient.begin(), gradient.end(), Vec3{});

        if (!fullBatch)
        {
            if (useHighErrorTetPriority)
            {
                if (iter > 1 && priorityRefreshInterval > 0 && ((iter - 1) % priorityRefreshInterval) == 0)
                {
                    priorityDistribution = rebuildCpuTetPriorityDistribution(
                        computeCpuTetPriorityScores(current, samples, targetMesh, topo.tets.size(), options),
                        prioritySamplesByTet);
                }
                fillCpuPriorityBatchIndices(batchIndices, samples, prioritySamplesByTet, priorityDistribution, options, rngState);
            }
            else
            {
                for (std::size_t j = 0; j < batchSize; ++j)
                {
                    batchIndices[j] = static_cast<std::size_t>(nextRandomU32(rngState)) % samples.size();
                }
            }
        }

        accumulateDataGradient(
            current,
            samples,
            batchIndices,
            targetMesh,
            options,
            gradient,
            &result.stats.targetPointEvaluations,
            dataGradientScratch);

        addRegularizationLossAndGradient(current, start, topo, restEdgeLengths, restVolumes6, options, &gradient);

        const double oneMinusBeta1Pow = 1.0 - std::pow(beta1, static_cast<double>(iter));
        const double oneMinusBeta2Pow = 1.0 - std::pow(beta2, static_cast<double>(iter));

        for (std::size_t i = 0; i < current.size(); ++i)
        {
            Vec3 g = gradient[i];
            if (!isFinite(g))
            {
                throw std::runtime_error("Non-finite gradient encountered during cage optimization.");
            }

            const double gradientClip = static_cast<double>(options.gradientClipRelative) * learningRateScale;
            if (clampVectorLength(g, gradientClip))
            {
                ++result.stats.gradientClipCount;
            }

            Vec3 update;
            if (options.optimizer == CageOptimizerType::SgdMomentum)
            {
                velocity[i] = velocity[i] * beta1 + g * lr;
                update = velocity[i];
            }
            else
            {
                m[i] = m[i] * beta1 + g * (1.0 - beta1);
                v[i].x = beta2 * v[i].x + (1.0 - beta2) * g.x * g.x;
                v[i].y = beta2 * v[i].y + (1.0 - beta2) * g.y * g.y;
                v[i].z = beta2 * v[i].z + (1.0 - beta2) * g.z * g.z;

                const Vec3 mh = m[i] / oneMinusBeta1Pow;
                const Vec3 vh = v[i] / oneMinusBeta2Pow;
                Vec3 step{
                    mh.x / (std::sqrt(std::max(vh.x, 0.0)) + eps),
                    mh.y / (std::sqrt(std::max(vh.y, 0.0)) + eps),
                    mh.z / (std::sqrt(std::max(vh.z, 0.0)) + eps)
                };

                if (options.optimizer == CageOptimizerType::AdamW && options.weightDecay > 0.0f)
                {
                    const Vec3 displacement = current[i] - start[i];
                    update += displacement * (lr * static_cast<double>(options.weightDecay));
                }
                update += step * lr;
            }

            const double maxStep = static_cast<double>(options.maxStepRelative) * learningRateScale;
            if (clampVectorLength(update, maxStep))
            {
                ++result.stats.stepClipCount;
            }
            current[i] = current[i] - update;

            if (!isFinite(current[i]))
            {
                throw std::runtime_error("Non-finite cage vertex encountered during cage optimization.");
            }
        }

        result.stats.iterationsRun = iter;

        // Stochastic optimizers can temporarily overshoot or end on a noisy mini-batch.
        // Keep the cage with the best full-data reconstruction loss seen so far.
        // The data loss is the user-facing reconstruction error, so it is the most
        // useful criterion for deciding whether refinement improved the binding cage.
        if (options.keepBestCage &&
            (iter == options.iterations || (iter % options.bestCageCheckInterval) == 0))
        {
            const double currentDataLoss = computeDataLoss(
                current, samples, targetMesh, options, &result.stats.targetPointEvaluations);
            if (currentDataLoss <= bestDataLoss)
            {
                const double currentTotalLoss = currentDataLoss + addRegularizationLossAndGradient(
                    current, start, topo, restEdgeLengths, restVolumes6, options, nullptr);
                best = current;
                bestDataLoss = currentDataLoss;
                bestTotalLoss = currentTotalLoss;
                bestIteration = iter;
            }
        }
    }

    if (!options.keepBestCage)
    {
        best = current;
        bestDataLoss = computeDataLoss(current, samples, targetMesh, options, &result.stats.targetPointEvaluations);
        bestTotalLoss = bestDataLoss + addRegularizationLossAndGradient(
            current, start, topo, restEdgeLengths, restVolumes6, options, nullptr);
        bestIteration = result.stats.iterationsRun;
    }

    result.stats.bestDataLoss = static_cast<float>(bestDataLoss);
    result.stats.bestTotalLoss = static_cast<float>(bestTotalLoss);
    result.stats.bestIteration = bestIteration;
    result.stats.finalDataLoss = static_cast<float>(bestDataLoss);
    result.stats.finalTotalLoss = static_cast<float>(bestTotalLoss);
    result.vertices = toVec3fVector(best);
    return result;
}

#if defined(TETCAGEAPI_ENABLE_OMM)
using namespace TetCageAPI::omm::detail;

// Deferred OMM rebake request for one emitted clipped child triangle.
struct PendingClippedOpacityMicromapTask
{
    std::size_t triangleOrdinal = 0u;
    int originalSourceTriangle = -1;
    Vec3 childSourceBarycentrics[3];
    std::size_t estimatedWorkingSetBytes = 0u;
};

// Per-tet OMM tasks, references, and deduplication state accumulated during clipping.
struct PerTetOpacityMicromapWork
{
    std::vector<PendingClippedOpacityMicromapTask> tasks;
    std::vector<std::int32_t> logicalReferences;
    MiniMeshOmmDeduplicator deduplicator;
};

// Canonical flattened address of one deferred per-tet OMM task.
struct FlattenedClippedOpacityMicromapTask
{
    std::size_t tetIndex = 0u;
    std::size_t localTaskIndex = 0u;
};
#endif // TETCAGEAPI_ENABLE_OMM


} // namespace detail


// Array-based overload of deformCageVertices(...). Triangle bindings reuse stored local triangle
// coordinates; PCA bindings rebuild the stored source-vertex neighborhood and fall back to the
// triangle binding if the deformed PCA frame is degenerate.
inline std::vector<vec3f> deformCageVertices(
    const std::vector<vec3f>& positions,
    const std::vector<int>& triangleIndices,
    const std::vector<VertexAttribute>& attributes,
    const std::vector<CageBinding>& bindings,
    const DeformOptions& options,
    std::size_t* pcaEvaluationFallbacks = nullptr)
{
    TriangleMesh mesh;
    mesh.positions = positions;
    mesh.indices = triangleIndices;
    mesh.attributes = attributes;
    return deformCageVertices(mesh, bindings, options, pcaEvaluationFallbacks);
}

// Array-based convenience overload that constructs DeformOptions from individual settings.
inline std::vector<vec3f> deformCageVertices(
    const std::vector<vec3f>& positions,
    const std::vector<int>& triangleIndices,
    const std::vector<VertexAttribute>& attributes,
    const std::vector<CageBinding>& bindings,
    bool unitTriangleNormal,
    std::size_t* pcaEvaluationFallbacks = nullptr,
    int threadCount = 0)
{
    DeformOptions options;
    options.unitTriangleNormal = unitTriangleNormal;
    options.threadCount = threadCount;
    return deformCageVertices(positions, triangleIndices, attributes, bindings, options, pcaEvaluationFallbacks);
}

// Provides a simple adaptive local refinement primitive for error-driven cage generation.
// This 1-to-4 refinement preserves the outer boundary of every refined tet exactly, so neighboring
// unrefined tetrahedra remain conforming across shared faces. It is intended to be followed by a
// fresh binding pass and fresh embedded-surface clipping.
inline TetCageMesh refineCageBySplittingTets(
    const TetCageMesh& cage,
    const std::vector<unsigned char>& splitTetMask)
{
    detail::validateTetCageIndexCount(cage);
    const std::size_t tetCount = cage.tetrahedra.size() / 4u;
    if (splitTetMask.size() != tetCount)
    {
        throw std::runtime_error("refineCageBySplittingTets split mask size must match the tet count.");
    }
    const bool anyTetSplit = std::find(
        splitTetMask.begin(), splitTetMask.end(),
        static_cast<unsigned char>(1)) != splitTetMask.end();
    if (anyTetSplit &&
        (!cage.deformationRegionVertexSplitRoot.empty() ||
         !cage.deformationRegionCutFaces.empty()))
    {
        throw std::runtime_error(
            "refineCageBySplittingTets cannot refine a deformation-region-separated cage; refine first and rerun region separation so cut lineage remains valid.");
    }

    auto unpackDomains = [](
        const std::vector<int>& offsets,
        const std::vector<int>& indices,
        std::size_t count,
        const char* description)
    {
        std::vector<std::vector<int>> domains;
        if (offsets.empty() && indices.empty()) return domains;
        if (offsets.size() != count + 1u || offsets.front() != 0 ||
            offsets.back() < 0 || static_cast<std::size_t>(offsets.back()) != indices.size())
        {
            throw std::runtime_error(std::string(description) + " CSR arrays are inconsistent.");
        }
        domains.resize(count);
        for (std::size_t item = 0; item < count; ++item)
        {
            const int begin = offsets[item];
            const int end = offsets[item + 1u];
            if (begin < 0 || end < begin || static_cast<std::size_t>(end) > indices.size())
                throw std::runtime_error(std::string(description) + " CSR offsets are invalid.");
            domains[item].assign(indices.begin() + begin, indices.begin() + end);
        }
        return domains;
    };
    const std::vector<std::vector<int>> inputVertexDomains = unpackDomains(
        cage.vertexSourceTriangleOffsets,
        cage.vertexSourceTriangleIndices,
        cage.vertices.size(),
        "TetCageMesh vertex source-triangle domain");
    const std::vector<std::vector<int>> inputTetDomains = unpackDomains(
        cage.tetSourceTriangleOffsets,
        cage.tetSourceTriangleIndices,
        tetCount,
        "TetCageMesh tet source-triangle domain");
    const std::vector<std::vector<int>> inputTetClippingDomains = unpackDomains(
        cage.tetClippingSourceTriangleOffsets,
        cage.tetClippingSourceTriangleIndices,
        tetCount,
        "TetCageMesh tet clipping source-triangle domain");
    std::vector<std::vector<int>> outputVertexDomains = inputVertexDomains;
    std::vector<std::vector<int>> outputTetDomains;
    if (!inputTetDomains.empty())
        outputTetDomains.reserve(tetCount + tetCount * 3u);
    std::vector<std::vector<int>> outputTetClippingDomains;
    if (!inputTetClippingDomains.empty())
        outputTetClippingDomains.reserve(tetCount + tetCount * 3u);

    TetCageMesh out;
    out.nx = cage.nx;
    out.ny = cage.ny;
    out.nz = cage.nz;
    out.sourceTriangleExcluded = cage.sourceTriangleExcluded;
    out.deformationRegionVertexSplitRoot =
        cage.deformationRegionVertexSplitRoot;
    out.deformationRegionCutFaces = cage.deformationRegionCutFaces;
    out.vertices = cage.vertices;
    out.tetrahedra.reserve(cage.tetrahedra.size() + tetCount * 12u);

    auto appendTetWithPositiveOrientation = [&](int a, int b, int c, int d)
    {
        if (a < 0 || b < 0 || c < 0 || d < 0)
        {
            throw std::runtime_error("Tetrahedron index buffer contains a negative index.");
        }
        const auto toV = [&](int idx) -> detail::Vec3
        {
            if (static_cast<std::size_t>(idx) >= out.vertices.size())
            {
                throw std::runtime_error("Tetrahedron index buffer references a vertex outside the cage.");
            }
            const vec3f& p = out.vertices[static_cast<std::size_t>(idx)];
            return detail::Vec3(p.x, p.y, p.z);
        };
        detail::Vec3 va = toV(a), vb = toV(b), vc = toV(c), vd = toV(d);
        if (detail::signedTetVolume6(va, vb, vc, vd) < 0.0)
        {
            std::swap(c, d);
        }
        out.tetrahedra.push_back(a);
        out.tetrahedra.push_back(b);
        out.tetrahedra.push_back(c);
        out.tetrahedra.push_back(d);
    };

    for (std::size_t t = 0; t < tetCount; ++t)
    {
        const int a = cage.tetrahedra[t * 4u + 0u];
        const int b = cage.tetrahedra[t * 4u + 1u];
        const int c = cage.tetrahedra[t * 4u + 2u];
        const int d = cage.tetrahedra[t * 4u + 3u];
        if (!splitTetMask[t])
        {
            appendTetWithPositiveOrientation(a, b, c, d);
            if (!inputTetDomains.empty()) outputTetDomains.push_back(inputTetDomains[t]);
            if (!inputTetClippingDomains.empty())
                outputTetClippingDomains.push_back(inputTetClippingDomains[t]);
            continue;
        }
        auto get = [&](int idx) -> vec3f
        {
            if (idx < 0 || static_cast<std::size_t>(idx) >= cage.vertices.size())
            {
                throw std::runtime_error("Tetrahedron index buffer references a vertex outside the cage.");
            }
            return cage.vertices[static_cast<std::size_t>(idx)];
        };
        const vec3f va = get(a), vb = get(b), vc = get(c), vd = get(d);
        vec3f center;
        center.x = 0.25f * (va.x + vb.x + vc.x + vd.x);
        center.y = 0.25f * (va.y + vb.y + vc.y + vd.y);
        center.z = 0.25f * (va.z + vb.z + vc.z + vd.z);
        const int e = static_cast<int>(out.vertices.size());
        out.vertices.push_back(center);
        if (!outputVertexDomains.empty())
        {
            if (!inputTetDomains.empty())
                outputVertexDomains.push_back(inputTetDomains[t]);
            else
                outputVertexDomains.push_back(std::vector<int>());
        }
        appendTetWithPositiveOrientation(e, b, c, d);
        appendTetWithPositiveOrientation(a, e, c, d);
        appendTetWithPositiveOrientation(a, b, e, d);
        appendTetWithPositiveOrientation(a, b, c, e);
        if (!inputTetDomains.empty())
        {
            for (int child = 0; child < 4; ++child)
                outputTetDomains.push_back(inputTetDomains[t]);
        }
        if (!inputTetClippingDomains.empty())
        {
            for (int child = 0; child < 4; ++child)
                outputTetClippingDomains.push_back(inputTetClippingDomains[t]);
        }
    }

    auto packDomains = [](
        const std::vector<std::vector<int>>& domains,
        std::vector<int>& offsets,
        std::vector<int>& indices)
    {
        if (domains.empty()) return;
        offsets.reserve(domains.size() + 1u);
        offsets.push_back(0);
        for (const std::vector<int>& domain : domains)
        {
            indices.insert(indices.end(), domain.begin(), domain.end());
            if (indices.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()))
                throw std::runtime_error("Source-triangle domain CSR exceeds signed index capacity.");
            offsets.push_back(static_cast<int>(indices.size()));
        }
    };
    packDomains(
        outputVertexDomains,
        out.vertexSourceTriangleOffsets,
        out.vertexSourceTriangleIndices);
    packDomains(
        outputTetDomains,
        out.tetSourceTriangleOffsets,
        out.tetSourceTriangleIndices);
    packDomains(
        outputTetClippingDomains,
        out.tetClippingSourceTriangleOffsets,
        out.tetClippingSourceTriangleIndices);
    out.boundaryTriangles = makeTetFaceTriangleIndices(out.tetrahedra, false);
    return out;
}

// Lets adaptive cage-generation workflows refine/split a cage and then rebuild bindings without
// reconstructing a regular grid from scratch.
// The input cage is copied into the result; empty-tet culling and rest-cage compaction are
// intentionally not rerun. Adaptive topology workflows call this after every split pass so bindings
// always match the current final vertex positions and indexing.
inline CageBuildResult buildBindingsForCage(
    const TriangleMesh& mesh,
    const TetCageMesh& cage,
    const CageBuildOptions& options)
{
    if (options.buildBindings && options.bindingMode == BindingMode::Pca && options.pcaNeighborCount < 3)
    {
        throw std::runtime_error("CageBuildOptions::pcaNeighborCount must be at least 3 when PCA binding is enabled.");
    }
    detail::validateTetCageIndexCount(cage);

    detail::validateTriangleMesh(mesh);

    TriangleExclusionResult resolvedExclusion;
    if (!options.triangleExclusion.empty())
    {
        resolvedExclusion = resolveTriangleExclusion(mesh, options.triangleExclusion);
        if (!cage.sourceTriangleExcluded.empty() &&
            cage.sourceTriangleExcluded != resolvedExclusion.sourceTriangleExcluded)
        {
            throw std::runtime_error(
                "buildBindingsForCage exclusion input does not match the source triangle mask attached to the cage.");
        }
    }
    else if (!cage.sourceTriangleExcluded.empty())
    {
        resolvedExclusion = resolveTriangleExclusion(mesh, cage.sourceTriangleExcluded);
    }
    else
    {
        resolvedExclusion = resolveTriangleExclusion(mesh, options.triangleExclusion);
    }

    const TriangleMesh activeMesh = makeActiveTriangleMesh(mesh, resolvedExclusion);
    detail::ObjMesh internalMesh = detail::toInternalMesh(activeMesh);
    detail::Cage internalCage;
    internalCage.vertices = detail::toVec3Vector(cage.vertices);
    internalCage.tets.reserve(cage.tetrahedra.size() / 4u);
    for (std::size_t i = 0; i < cage.tetrahedra.size(); i += 4u)
    {
        detail::Tet t;
        for (int k = 0; k < 4; ++k)
        {
            const int idx = cage.tetrahedra[i + static_cast<std::size_t>(k)];
            if (idx < 0 || static_cast<std::size_t>(idx) >= internalCage.vertices.size())
            {
                throw std::runtime_error("TetCageMesh.tetrahedra references a vertex outside the cage.");
            }
            t.v[static_cast<std::size_t>(k)] = static_cast<std::uint32_t>(idx);
        }
        internalCage.tets.push_back(t);
    }
    internalCage.nx = cage.nx;
    internalCage.ny = cage.ny;
    internalCage.nz = cage.nz;
    internalCage.bounds = detail::computeMeshBounds(internalMesh);

    std::vector<std::vector<int>> activeVertexDomains;
    if (!cage.vertexSourceTriangleOffsets.empty() ||
        !cage.vertexSourceTriangleIndices.empty())
    {
        if (cage.vertexSourceTriangleOffsets.size() != cage.vertices.size() + 1u ||
            cage.vertexSourceTriangleOffsets.front() != 0 ||
            cage.vertexSourceTriangleOffsets.back() < 0 ||
            static_cast<std::size_t>(cage.vertexSourceTriangleOffsets.back()) !=
                cage.vertexSourceTriangleIndices.size())
        {
            throw std::runtime_error(
                "TetCageMesh vertex source-triangle CSR arrays are inconsistent.");
        }
        const std::size_t originalTriangleCount = mesh.indices.size() / 3u;
        std::vector<int> originalToActiveTriangle(originalTriangleCount, -1);
        for (std::size_t activeTriangle = 0;
             activeTriangle < resolvedExclusion.activeSourceTriangleOriginalIndices.size();
             ++activeTriangle)
        {
            const int original = resolvedExclusion.activeSourceTriangleOriginalIndices[activeTriangle];
            originalToActiveTriangle[static_cast<std::size_t>(original)] =
                static_cast<int>(activeTriangle);
        }
        activeVertexDomains.resize(cage.vertices.size());
        for (std::size_t vertex = 0; vertex < cage.vertices.size(); ++vertex)
        {
            const int begin = cage.vertexSourceTriangleOffsets[vertex];
            const int end = cage.vertexSourceTriangleOffsets[vertex + 1u];
            if (begin < 0 || end < begin ||
                static_cast<std::size_t>(end) > cage.vertexSourceTriangleIndices.size())
            {
                throw std::runtime_error(
                    "TetCageMesh vertex source-triangle CSR offsets are invalid.");
            }
            std::vector<int>& domain = activeVertexDomains[vertex];
            domain.reserve(static_cast<std::size_t>(end - begin));
            for (int cursor = begin; cursor < end; ++cursor)
            {
                const int original = cage.vertexSourceTriangleIndices[
                    static_cast<std::size_t>(cursor)];
                if (original < 0 || static_cast<std::size_t>(original) >= originalTriangleCount)
                    throw std::runtime_error(
                        "TetCageMesh vertex source-triangle domain contains an invalid original triangle ID.");
                const int active = originalToActiveTriangle[static_cast<std::size_t>(original)];
                if (active < 0)
                    throw std::runtime_error(
                        "TetCageMesh vertex source-triangle domain references an excluded triangle.");
                domain.push_back(active);
            }
            std::sort(domain.begin(), domain.end());
            domain.erase(std::unique(domain.begin(), domain.end()), domain.end());
        }
    }

    CageBuildResult result;
    result.triangleExclusion = std::move(resolvedExclusion);
    result.cage = cage;
    result.vertexDeformationSplitRoot =
        cage.deformationRegionVertexSplitRoot;
    result.deformationRegionCutFaces =
        cage.deformationRegionCutFaces;
    result.cage.boundaryTriangles = makeTetFaceTriangleIndices(result.cage.tetrahedra, false);
    if (result.triangleExclusion.anyExclusion)
    {
        result.cage.sourceTriangleExcluded = result.triangleExclusion.sourceTriangleExcluded;
    }
    else
    {
        result.cage.sourceTriangleExcluded.clear();
    }
    result.cullStats.inputVertices = result.cullStats.outputVertices = result.cage.vertices.size();
    result.cullStats.inputTets = result.cullStats.outputTets = result.cage.tetrahedra.size() / 4u;

    if (options.buildBindings)
    {
        detail::buildPublicBindings(
            internalMesh,
            internalCage,
            options,
            result.triangleExclusion,
            result,
            activeVertexDomains.empty() ? nullptr : &activeVertexDomains);
    }
    return result;
}

inline CageBuildResult separateDeformingRegionsForKeyframes(
    const TriangleMesh& referenceMesh,
    const std::vector<TriangleMesh>& sampledKeyframes,
    const TetCageMesh& cage,
    const DeformationRegionSeparationOptions& separationOptions,
    const CageBuildOptions& finalizationOptions)
{
    detail::validateTriangleMesh(referenceMesh);
    if (!separationOptions.enabled)
        return buildBindingsForCage(referenceMesh, cage, finalizationOptions);
    if (sampledKeyframes.empty())
        throw std::runtime_error(
            "Deformation-region separation requires at least one animated matching-topology keyframe.");
    if (finalizationOptions.singleTet.enabled)
        throw std::runtime_error(
            "Deformation-region separation is incompatible with exact single-tetrahedron mode.");
    if (finalizationOptions.keepEmptyTets)
        throw std::runtime_error(
            "Deformation-region separation requires empty-tet culling (keepEmptyTets must be false).");
    detail::validateTetCageIndexCount(cage);

    for (const TriangleMesh& keyframe : sampledKeyframes)
    {
        detail::validateTriangleMesh(keyframe);
        if (keyframe.positions.size() != referenceMesh.positions.size() ||
            keyframe.indices != referenceMesh.indices)
        {
            throw std::runtime_error(
                "Deformation-region keyframes must match the reference vertex count and triangle topology.");
        }
    }

    TriangleExclusionResult exclusion;
    if (!finalizationOptions.triangleExclusion.empty())
    {
        exclusion = resolveTriangleExclusion(
            referenceMesh, finalizationOptions.triangleExclusion);
        if (!cage.sourceTriangleExcluded.empty() &&
            cage.sourceTriangleExcluded != exclusion.sourceTriangleExcluded)
        {
            throw std::runtime_error(
                "Deformation-region exclusion input does not match the mask attached to the cage.");
        }
    }
    else if (!cage.sourceTriangleExcluded.empty())
    {
        exclusion = resolveTriangleExclusion(referenceMesh, cage.sourceTriangleExcluded);
    }
    else
    {
        exclusion = resolveTriangleExclusion(
            referenceMesh, finalizationOptions.triangleExclusion);
    }

    const TriangleMesh activeReference = makeActiveTriangleMesh(referenceMesh, exclusion);
    const std::size_t totalFrameCount = sampledKeyframes.size() + 1u;
    std::size_t retainedFrameCount = totalFrameCount;
    if (separationOptions.maxMotionSamples > 0)
    {
        retainedFrameCount = std::min<std::size_t>(
            totalFrameCount,
            static_cast<std::size_t>(separationOptions.maxMotionSamples));
        if (totalFrameCount > 1u) retainedFrameCount = std::max<std::size_t>(2u, retainedFrameCount);
    }
    std::vector<std::size_t> retainedFrames;
    retainedFrames.reserve(retainedFrameCount);
    if (retainedFrameCount == 1u)
    {
        retainedFrames.push_back(0u);
    }
    else
    {
        for (std::size_t sample = 0; sample < retainedFrameCount; ++sample)
        {
            const std::size_t frame =
                (sample * (totalFrameCount - 1u) + (retainedFrameCount - 1u) / 2u) /
                (retainedFrameCount - 1u);
            if (retainedFrames.empty() || retainedFrames.back() != frame)
                retainedFrames.push_back(frame);
        }
    }

    detail::region_separation::Input separationInput;
    separationInput.cageVertices = detail::toVec3Vector(cage.vertices);
    separationInput.cageTets.reserve(cage.tetrahedra.size() / 4u);
    for (std::size_t base = 0; base < cage.tetrahedra.size(); base += 4u)
    {
        detail::core::IndexTet tet;
        for (int corner = 0; corner < 4; ++corner)
        {
            const int vertex = cage.tetrahedra[base + static_cast<std::size_t>(corner)];
            if (vertex < 0 || static_cast<std::size_t>(vertex) >= cage.vertices.size())
                throw std::runtime_error(
                    "Deformation-region cage tetrahedron references an invalid vertex.");
            tet.v[static_cast<std::size_t>(corner)] = static_cast<std::uint32_t>(vertex);
        }
        separationInput.cageTets.push_back(tet);
    }
    separationInput.sourceRestPositions = detail::toVec3Vector(activeReference.positions);
    separationInput.sourceTriangleIndices = activeReference.indices;
    separationInput.options = separationOptions;
    separationInput.threadCount = finalizationOptions.threadCount;
    separationInput.sourceMotionFrames.reserve(retainedFrames.size());
    for (std::size_t retainedFrame : retainedFrames)
    {
        if (retainedFrame == 0u)
        {
            separationInput.sourceMotionFrames.push_back(
                detail::toVec3Vector(activeReference.positions));
        }
        else
        {
            const TriangleMesh activeFrame = makeActiveTriangleMesh(
                sampledKeyframes[retainedFrame - 1u], exclusion);
            separationInput.sourceMotionFrames.push_back(
                detail::toVec3Vector(activeFrame.positions));
        }
    }

    detail::region_separation::Output separated =
        detail::region_separation::run(separationInput);
    detail::Cage internalCage;
    internalCage.vertices = std::move(separated.cageVertices);
    internalCage.tets = std::move(separated.cageTets);
    internalCage.nx = cage.nx;
    internalCage.ny = cage.ny;
    internalCage.nz = cage.nz;
    internalCage.bounds = detail::computeMeshBounds(
        detail::toInternalMesh(activeReference));
    const std::size_t separatedTetCount = internalCage.tets.size();

    CageBuildResult result;
    result.triangleExclusion = exclusion;
    result.deformationRegionSeparationStats = separated.stats;
    result.cullStats.inputVertices = cage.vertices.size();
    result.cullStats.inputTets = cage.tetrahedra.size() / 4u;

    const detail::ObjMesh internalReference = detail::toInternalMesh(activeReference);
    if (finalizationOptions.compaction.enabled)
    {
        if (finalizationOptions.compaction.storePreCompactionCage)
        {
            result.preCompactionCage = detail::toPublicCage(internalCage);
            result.compactionStats.hasPreCompactionCage = true;
        }
        result.compactionStats = detail::compactCageGeometry(
            internalCage,
            internalReference,
            finalizationOptions.compaction,
            finalizationOptions.threadCount,
            &separated.vertexSplitRoots);
        result.compactionStats.hasPreCompactionCage =
            finalizationOptions.compaction.storePreCompactionCage;
        if (internalCage.tets.size() != separatedTetCount)
        {
            throw std::runtime_error(
                "Rest-cage compaction unexpectedly changed the separated tetrahedron count.");
        }
    }

    detail::region_separation::refreshCutFaceMetadata(
        internalCage.tets,
        separated.vertexSplitRoots,
        separated.cutFaces);
    separated.tetClippingSourceTriangles =
        detail::region_separation::buildLocalClippingSourceTriangleDomains(
            internalCage.tets,
            separated.tetSourceTriangles);
    result.deformationRegionSeparationStats.
        localClippingDomainTriangleReferenceCount = 0u;
    for (const std::vector<int>& domain : separated.tetClippingSourceTriangles)
    {
        result.deformationRegionSeparationStats.
            localClippingDomainTriangleReferenceCount += domain.size();
    }

    std::vector<std::vector<int>> activeVertexDomains;
    detail::region_separation::rebuildVertexDomainsAfterCompaction(
        internalCage.tets,
        internalCage.vertices.size(),
        separated.tetSourceTriangles,
        separated.tetRegions,
        separated.vertexRegions,
        activeVertexDomains,
        result.deformationRegionSeparationStats.finalRegionCount);
    result.tetDeformationRegion = separated.tetRegions;
    result.vertexDeformationRegion = separated.vertexRegions;
    result.vertexDeformationSplitRoot = separated.vertexSplitRoots;
    result.deformationRegionCutFaces = separated.cutFaces;

    result.cage = detail::toPublicCage(internalCage);
    result.cage.deformationRegionVertexSplitRoot =
        result.vertexDeformationSplitRoot;
    result.cage.deformationRegionCutFaces =
        result.deformationRegionCutFaces;
    result.cullStats.outputVertices = result.cage.vertices.size();
    result.cullStats.outputTets = result.cage.tetrahedra.size() / 4u;
    if (result.triangleExclusion.anyExclusion)
    {
        result.cage.sourceTriangleExcluded = result.triangleExclusion.sourceTriangleExcluded;
        if (!result.preCompactionCage.vertices.empty())
            result.preCompactionCage.sourceTriangleExcluded =
                result.triangleExclusion.sourceTriangleExcluded;
    }

    auto mapDomainToOriginal = [&](const std::vector<int>& activeDomain)
    {
        std::vector<int> original;
        original.reserve(activeDomain.size());
        for (int activeTriangle : activeDomain)
        {
            if (activeTriangle < 0 ||
                static_cast<std::size_t>(activeTriangle) >=
                    exclusion.activeSourceTriangleOriginalIndices.size())
            {
                throw std::runtime_error(
                    "Deformation-region ownership contains an invalid active triangle ID.");
            }
            original.push_back(exclusion.activeSourceTriangleOriginalIndices[
                static_cast<std::size_t>(activeTriangle)]);
        }
        std::sort(original.begin(), original.end());
        original.erase(std::unique(original.begin(), original.end()), original.end());
        return original;
    };
    auto packDomains = [](const std::vector<std::vector<int>>& domains,
                          std::vector<int>& offsets,
                          std::vector<int>& indices)
    {
        offsets.reserve(domains.size() + 1u);
        offsets.push_back(0);
        for (const std::vector<int>& domain : domains)
        {
            indices.insert(indices.end(), domain.begin(), domain.end());
            if (indices.size() > static_cast<std::size_t>(std::numeric_limits<int>::max()))
                throw std::runtime_error(
                    "Deformation-region ownership CSR exceeds signed index capacity.");
            offsets.push_back(static_cast<int>(indices.size()));
        }
    };
    std::vector<std::vector<int>> originalVertexDomains(activeVertexDomains.size());
    for (std::size_t vertex = 0; vertex < activeVertexDomains.size(); ++vertex)
        originalVertexDomains[vertex] = mapDomainToOriginal(activeVertexDomains[vertex]);
    std::vector<std::vector<int>> originalTetDomains(separated.tetSourceTriangles.size());
    for (std::size_t tet = 0; tet < separated.tetSourceTriangles.size(); ++tet)
        originalTetDomains[tet] = mapDomainToOriginal(separated.tetSourceTriangles[tet]);
    std::vector<std::vector<int>> originalTetClippingDomains(
        separated.tetClippingSourceTriangles.size());
    for (std::size_t tet = 0; tet < separated.tetClippingSourceTriangles.size(); ++tet)
    {
        originalTetClippingDomains[tet] =
            mapDomainToOriginal(separated.tetClippingSourceTriangles[tet]);
    }
    packDomains(
        originalVertexDomains,
        result.cage.vertexSourceTriangleOffsets,
        result.cage.vertexSourceTriangleIndices);
    packDomains(
        originalTetDomains,
        result.cage.tetSourceTriangleOffsets,
        result.cage.tetSourceTriangleIndices);
    packDomains(
        originalTetClippingDomains,
        result.cage.tetClippingSourceTriangleOffsets,
        result.cage.tetClippingSourceTriangleIndices);

    if (finalizationOptions.buildBindings)
    {
        detail::buildPublicBindings(
            internalReference,
            internalCage,
            finalizationOptions,
            result.triangleExclusion,
            result,
            &activeVertexDomains);
    }
    return result;
}

// Reports inverted/collapsed tets and simple shape-quality metrics.
// referenceCageVertices may be empty. If present, volume ratios are measured against the reference
// cage.
inline TetQualityStats computeTetQualityStats(
    const TetCageMesh& cage,
    const std::vector<vec3f>& cageVertices,
    const std::vector<vec3f>* referenceCageVertices = nullptr)
{
    detail::validateTetCageIndexCount(cage);
    if (cageVertices.size() != cage.vertices.size())
    {
        throw std::runtime_error("computeTetQualityStats cage vertex count mismatch.");
    }
    if (referenceCageVertices && referenceCageVertices->size() != cage.vertices.size())
    {
        throw std::runtime_error("computeTetQualityStats reference cage vertex count mismatch.");
    }

    TetQualityStats stats;
    stats.tetCount = cage.tetrahedra.size() / 4u;
    stats.minSignedVolume6 = std::numeric_limits<double>::infinity();
    stats.minAbsVolume6 = std::numeric_limits<double>::infinity();
    stats.maxAbsVolume6 = 0.0;
    stats.minVolumeRatioToReference = std::numeric_limits<double>::infinity();
    stats.minAltitudeOverMaxEdge = std::numeric_limits<double>::infinity();
    stats.maxEdgeLength = 0.0;

    auto get = [&](const std::vector<vec3f>& verts, int idx) -> detail::Vec3
    {
        if (idx < 0 || static_cast<std::size_t>(idx) >= verts.size())
        {
            throw std::runtime_error("TetCageMesh.tetrahedra references a vertex outside the cage.");
        }
        const vec3f& p = verts[static_cast<std::size_t>(idx)];
        return detail::Vec3(p.x, p.y, p.z);
    };

    for (std::size_t i = 0; i < cage.tetrahedra.size(); i += 4u)
    {
        const int ia = cage.tetrahedra[i + 0u];
        const int ib = cage.tetrahedra[i + 1u];
        const int ic = cage.tetrahedra[i + 2u];
        const int id = cage.tetrahedra[i + 3u];
        const detail::Vec3 a = get(cageVertices, ia);
        const detail::Vec3 b = get(cageVertices, ib);
        const detail::Vec3 c = get(cageVertices, ic);
        const detail::Vec3 d = get(cageVertices, id);
        const double vol6 = detail::signedTetVolume6(a, b, c, d);
        const double absVol6 = std::abs(vol6);
        stats.minSignedVolume6 = std::min(stats.minSignedVolume6, vol6);
        stats.minAbsVolume6 = std::min(stats.minAbsVolume6, absVol6);
        stats.maxAbsVolume6 = std::max(stats.maxAbsVolume6, absVol6);
        if (vol6 <= 0.0) ++stats.invertedTetCount;
        if (!(absVol6 > 1.0e-30) || !std::isfinite(absVol6)) ++stats.degenerateTetCount;
        stats.minAltitudeOverMaxEdge = std::min(stats.minAltitudeOverMaxEdge, detail::minAltitudeOverMaxEdge(std::array<detail::Vec3, 4>{a, b, c, d}));
        const double maxEdge = std::max({ detail::norm(b - a), detail::norm(c - a), detail::norm(d - a), detail::norm(c - b), detail::norm(d - b), detail::norm(d - c) });
        stats.maxEdgeLength = std::max(stats.maxEdgeLength, maxEdge);
        if (referenceCageVertices)
        {
            const detail::Vec3 ra = get(*referenceCageVertices, ia);
            const detail::Vec3 rb = get(*referenceCageVertices, ib);
            const detail::Vec3 rc = get(*referenceCageVertices, ic);
            const detail::Vec3 rd = get(*referenceCageVertices, id);
            const double refVol6 = std::abs(detail::signedTetVolume6(ra, rb, rc, rd));
            if (refVol6 > 1.0e-30)
            {
                stats.minVolumeRatioToReference = std::min(stats.minVolumeRatioToReference, absVol6 / refVol6);
            }
        }
    }
    if (stats.tetCount == 0u)
    {
        stats.minSignedVolume6 = stats.minAbsVolume6 = stats.maxAbsVolume6 = 0.0;
        stats.minVolumeRatioToReference = 1.0;
        stats.minAltitudeOverMaxEdge = 1.0;
    }
    if (!std::isfinite(stats.minVolumeRatioToReference)) stats.minVolumeRatioToReference = 1.0;
    if (!std::isfinite(stats.minAltitudeOverMaxEdge)) stats.minAltitudeOverMaxEdge = 0.0;
    return stats;
}

// Validates that generated cage keyframes remain non-inverted and sufficiently well shaped.
// The first cage argument supplies the reference topology and rest volume ratios; each frame vector
// is one cage vertex array with the same vertex count.
inline AnimatedTetQualityStats computeAnimatedTetQualityStats(
    const TetCageMesh& cage,
    const std::vector<std::vector<vec3f>>& cageKeyframeVertices)
{
    AnimatedTetQualityStats out;
    out.perFrame.reserve(cageKeyframeVertices.size());
    out.aggregate.tetCount = cage.tetrahedra.size() / 4u;
    out.aggregate.minSignedVolume6 = std::numeric_limits<double>::infinity();
    out.aggregate.minAbsVolume6 = std::numeric_limits<double>::infinity();
    out.aggregate.maxAbsVolume6 = 0.0;
    out.aggregate.minVolumeRatioToReference = std::numeric_limits<double>::infinity();
    out.aggregate.minAltitudeOverMaxEdge = std::numeric_limits<double>::infinity();
    const std::vector<vec3f>* reference = cageKeyframeVertices.empty() ? nullptr : &cageKeyframeVertices.front();
    for (const std::vector<vec3f>& frame : cageKeyframeVertices)
    {
        TetQualityStats s = computeTetQualityStats(cage, frame, reference);
        out.perFrame.push_back(s);
        out.aggregate.invertedTetCount += s.invertedTetCount;
        out.aggregate.degenerateTetCount += s.degenerateTetCount;
        out.aggregate.minSignedVolume6 = std::min(out.aggregate.minSignedVolume6, s.minSignedVolume6);
        out.aggregate.minAbsVolume6 = std::min(out.aggregate.minAbsVolume6, s.minAbsVolume6);
        out.aggregate.maxAbsVolume6 = std::max(out.aggregate.maxAbsVolume6, s.maxAbsVolume6);
        out.aggregate.minVolumeRatioToReference = std::min(out.aggregate.minVolumeRatioToReference, s.minVolumeRatioToReference);
        out.aggregate.minAltitudeOverMaxEdge = std::min(out.aggregate.minAltitudeOverMaxEdge, s.minAltitudeOverMaxEdge);
        out.aggregate.maxEdgeLength = std::max(out.aggregate.maxEdgeLength, s.maxEdgeLength);
    }
    if (out.perFrame.empty())
    {
        out.aggregate.minSignedVolume6 = out.aggregate.minAbsVolume6 = out.aggregate.maxAbsVolume6 = 0.0;
        out.aggregate.minVolumeRatioToReference = 1.0;
        out.aggregate.minAltitudeOverMaxEdge = 1.0;
    }
    if (!std::isfinite(out.aggregate.minVolumeRatioToReference)) out.aggregate.minVolumeRatioToReference = 1.0;
    if (!std::isfinite(out.aggregate.minAltitudeOverMaxEdge)) out.aggregate.minAltitudeOverMaxEdge = 0.0;
    return out;
}

// Array-based overload of augmented clipping for engines that do not use TriangleMesh.
inline std::vector<ClippedTetMesh> clipSurfaceToAugmentedTets(
    const TriangleMesh& sourceMesh,
    const TetCageMesh& cage,
    const ClipOptions& options)
{
    detail::validateTriangleMesh(sourceMesh);
    detail::validateTetCageIndexCount(cage);
    if (options.outwardPlaneOffset < 0.0f)
        throw std::runtime_error("ClipOptions.outwardPlaneOffset must be non-negative.");
    if (options.threadCount < 0)
        throw std::runtime_error("ClipOptions.threadCount must be non-negative.");
#if defined(TETCAGEAPI_ENABLE_OMM)
    detail::validateOpacityMicromapClipOptions(options.opacityMicromaps);

    // Normalize OMM input once in the original source-triangle domain before
    // exclusion compacts the active clipping mesh. Excluded source triangles
    // are still validated but naturally emit no child primitives.
    const detail::ResolvedOpacityMicromapInput resolvedOpacityMicromaps =
        detail::resolveOpacityMicromapInput(
            options.sourceOpacityMicromaps,
            sourceMesh.indices.size() / 3u);
#endif

    TriangleExclusionResult exclusion;
    TriangleMesh activeMeshStorage;
    const TriangleMesh* clippingMesh = &sourceMesh;
    if (!cage.sourceTriangleExcluded.empty())
    {
        exclusion = resolveTriangleExclusion(sourceMesh, cage.sourceTriangleExcluded);
        activeMeshStorage = makeActiveTriangleMesh(sourceMesh, exclusion);
        clippingMesh = &activeMeshStorage;
    }
    const TriangleMesh& activeSourceMesh = *clippingMesh;

    const std::size_t tetCount = cage.tetrahedra.size() / 4u;
    const detail::ComponentSourceTriangleFilter sourceTriangleFilter =
        detail::makeComponentSourceTriangleFilter(
            cage,
            sourceMesh.indices.size() / 3u,
            cage.sourceTriangleExcluded.empty() ? nullptr : &exclusion);
    detail::ObjMesh internalMesh = detail::toInternalMesh(activeSourceMesh);
    detail::TriangleBVH triangleBVH(internalMesh);
    const std::vector<std::size_t> offsets =
        detail::attributeOffsets(activeSourceMesh.attributes);

    auto makeEmptyClippedMesh = [&](std::size_t tetIndex) -> ClippedTetMesh
    {
        ClippedTetMesh clipped;
        clipped.tetIndex = static_cast<int>(tetIndex);
#if defined(TETCAGEAPI_ENABLE_OMM)
        clipped.opacityMicromaps.enabled = resolvedOpacityMicromaps.enabled;
#endif
        clipped.mesh.attributes.reserve(activeSourceMesh.attributes.size());
        for (const VertexAttribute& attr : activeSourceMesh.attributes)
        {
            VertexAttribute outAttr;
            outAttr.name = attr.name;
            outAttr.components = attr.components;
            outAttr.postClip = attr.postClip;
            clipped.mesh.attributes.push_back(std::move(outAttr));
        }
        return clipped;
    };

    std::vector<ClippedTetMesh> perTet(tetCount);
#if defined(TETCAGEAPI_ENABLE_OMM)
    std::vector<detail::PerTetOpacityMicromapWork> perTetOmmWork(tetCount);
#endif
    std::vector<unsigned char> keep(tetCount, 0u);

    // Geometry clipping is parallel per tet. When OMM input is enabled, workers
    // record lightweight child tasks and defer payload generation to the bounded
    // post-pass below.
    detail::parallelForRanges(
        tetCount,
        options.threadCount,
        [&](std::size_t begin, std::size_t end)
        {
            std::vector<int> candidateTriangles;
            std::vector<detail::ClipVertexWithAttributes> poly;
            std::vector<detail::ClipVertexWithAttributes> tmp;

            for (std::size_t tetIndex = begin; tetIndex < end; ++tetIndex)
            {
                const std::array<detail::Vec3, 4> tv =
                    detail::tetPositionsFromPublic(cage, tetIndex);
                const double edgeLen = std::max(detail::maxTetEdgeLength(tv), 1e-30);
                const double clipEps = std::max(edgeLen * 1e-12, 1e-15);
                const double areaEps = std::max(edgeLen * edgeLen * 1e-18, 1e-30);
                const std::array<detail::ClipPlane, 4> planes =
                    detail::makeTetClipPlanes(
                        tv,
                        static_cast<double>(options.outwardPlaneOffset));

                detail::AABB queryBounds;
                if (!detail::computeClipPlaneTetBounds(planes, queryBounds))
                {
                    queryBounds = detail::computeTetBounds(tv);
                    const double pad = std::max(
                        static_cast<double>(options.outwardPlaneOffset),
                        edgeLen * 1e-6);
                    queryBounds.min = queryBounds.min - detail::Vec3(pad, pad, pad);
                    queryBounds.max = queryBounds.max + detail::Vec3(pad, pad, pad);
                }

                triangleBVH.collectOverlappingTriangles(
                    queryBounds,
                    candidateTriangles,
                    clipEps);
#if defined(TETCAGEAPI_ENABLE_OMM)
                // Stable source order fixes first-occurrence OMM serialization
                // independently of BVH traversal details.
                if (resolvedOpacityMicromaps.enabled)
                    std::sort(candidateTriangles.begin(), candidateTriangles.end());
#endif

                ClippedTetMesh clipped = makeEmptyClippedMesh(tetIndex);
#if defined(TETCAGEAPI_ENABLE_OMM)
                detail::PerTetOpacityMicromapWork& ommWork = perTetOmmWork[tetIndex];
#endif

                for (int activeTriangleIndex : candidateTriangles)
                {
                    if (!sourceTriangleFilter.permits(
                            tetIndex, activeTriangleIndex))
                    {
                        continue;
                    }
                    const std::size_t triBase =
                        static_cast<std::size_t>(activeTriangleIndex) * 3u;
                    const int ia = activeSourceMesh.indices[triBase + 0u];
                    const int ib = activeSourceMesh.indices[triBase + 1u];
                    const int ic = activeSourceMesh.indices[triBase + 2u];

#if defined(TETCAGEAPI_ENABLE_OMM)
                    const int corner0 = resolvedOpacityMicromaps.enabled ? 0 : -1;
                    const int corner1 = resolvedOpacityMicromaps.enabled ? 1 : -1;
                    const int corner2 = resolvedOpacityMicromaps.enabled ? 2 : -1;
                    detail::ClipVertexWithAttributes a =
                        detail::makeClipVertex(activeSourceMesh, offsets, ia, corner0);
                    detail::ClipVertexWithAttributes b =
                        detail::makeClipVertex(activeSourceMesh, offsets, ib, corner1);
                    detail::ClipVertexWithAttributes c =
                        detail::makeClipVertex(activeSourceMesh, offsets, ic, corner2);
#else
                    detail::ClipVertexWithAttributes a =
                        detail::makeClipVertex(activeSourceMesh, offsets, ia);
                    detail::ClipVertexWithAttributes b =
                        detail::makeClipVertex(activeSourceMesh, offsets, ib);
                    detail::ClipVertexWithAttributes c =
                        detail::makeClipVertex(activeSourceMesh, offsets, ic);
#endif

                    if (options.outputSourceTriangleBarycentrics2D)
                    {
                        a.trackSourceBarycentrics = b.trackSourceBarycentrics = c.trackSourceBarycentrics = true;
                        a.sourceBarycentric = detail::Vec3(1.0, 0.0, 0.0);
                        b.sourceBarycentric = detail::Vec3(0.0, 1.0, 0.0);
                        c.sourceBarycentric = detail::Vec3(0.0, 0.0, 1.0);
                    }

                    if (!detail::clipPositionedTriangleToPlanes(
                            a, b, c, planes, clipEps,
                            [](const detail::ClipVertexWithAttributes& p0,
                               const detail::ClipVertexWithAttributes& p1,
                               double t)
                            {
                                return detail::interpolateClipVertex(p0, p1, t);
                            },
                            poly, tmp))
                        continue;
#if defined(TETCAGEAPI_ENABLE_OMM)
                    if (resolvedOpacityMicromaps.enabled)
                        detail::canonicalizeIdentityClippedTriangle(poly);
#endif
                    if (detail::positionedPolygonDoubledArea(poly) <= areaEps)
                        continue;

                    const int baseIndex = static_cast<int>(clipped.mesh.positions.size());
                    for (const detail::ClipVertexWithAttributes& vertex : poly)
                    {
                        detail::appendClippedVertex(
                            vertex,
                            activeSourceMesh.attributes,
                            offsets,
                            clipped.mesh);
                        if (options.outputSourceTriangleBarycentrics2D)
                            clipped.sourceTriangleBarycentrics2D.push_back({{
                                static_cast<float>(vertex.sourceBarycentric.y),
                                static_cast<float>(vertex.sourceBarycentric.z) }});
#if defined(TETCAGEAPI_ENABLE_OMM)
                        if (resolvedOpacityMicromaps.enabled &&
                            options.opacityMicromaps.outputSourceTriangleBarycentrics)
                        {
                            clipped.sourceTriangleBarycentrics.push_back(
                                detail::toVec3f(vertex.sourceBarycentric));
                        }
#endif
                    }

                    const int originalSourceTriangleIndex =
                        cage.sourceTriangleExcluded.empty()
                            ? activeTriangleIndex
                            : exclusion.activeSourceTriangleOriginalIndices[
                                  static_cast<std::size_t>(activeTriangleIndex)];
#if defined(TETCAGEAPI_ENABLE_OMM)
                    if (originalSourceTriangleIndex < 0 ||
                        static_cast<std::size_t>(originalSourceTriangleIndex) >=
                            resolvedOpacityMicromaps.sourceTriangles.size())
                    {
                        throw std::runtime_error(
                            "Internal clipped source triangle mapping is out of range");
                    }

                    const detail::ResolvedSourceTriangleOpacity* assignment =
                        resolvedOpacityMicromaps.enabled
                            ? &resolvedOpacityMicromaps.sourceTriangles[
                                  static_cast<std::size_t>(originalSourceTriangleIndex)]
                            : nullptr;
#endif

                    for (std::size_t fan = 1u; fan + 1u < poly.size(); ++fan)
                    {
#if defined(TETCAGEAPI_ENABLE_OMM)
                        const std::size_t triangleOrdinal =
                            clipped.sourceTriangleForTriangle.size();
#endif
                        clipped.mesh.indices.push_back(baseIndex);
                        clipped.mesh.indices.push_back(
                            baseIndex + static_cast<int>(fan));
                        clipped.mesh.indices.push_back(
                            baseIndex + static_cast<int>(fan + 1u));
                        clipped.sourceTriangleForTriangle.push_back(
                            originalSourceTriangleIndex);

#if defined(TETCAGEAPI_ENABLE_OMM)
                        if (assignment && assignment->usesOpacityMicromap)
                        {
                            detail::PendingClippedOpacityMicromapTask task;
                            task.triangleOrdinal = triangleOrdinal;
                            task.originalSourceTriangle = originalSourceTriangleIndex;
                            task.childSourceBarycentrics[0] = poly[0].sourceBarycentric;
                            task.childSourceBarycentrics[1] = poly[fan].sourceBarycentric;
                            task.childSourceBarycentrics[2] = poly[fan + 1u].sourceBarycentric;
                            task.estimatedWorkingSetBytes =
                                detail::estimateClippedTriangleOpacityMicromapWorkingSetBytes(
                                    *assignment,
                                    resolvedOpacityMicromaps,
                                    task.childSourceBarycentrics,
                                    options.opacityMicromaps);
                            ommWork.tasks.push_back(task);
                        }
#endif
                    }
                    ++clipped.fragmentCount;
                }

#if defined(TETCAGEAPI_ENABLE_OMM)
                ommWork.logicalReferences.assign(
                    clipped.sourceTriangleForTriangle.size(),
                    std::numeric_limits<std::int32_t>::min());
#endif
                if (options.includeEmptyTets || !clipped.mesh.indices.empty())
                    keep[tetIndex] = 1u;
                detail::reuseClippedSurfaceVertices(clipped);
                perTet[tetIndex] = std::move(clipped);
            }
        });

#if defined(TETCAGEAPI_ENABLE_OMM)
    if (resolvedOpacityMicromaps.enabled)
    {
        // Flatten in canonical tet then local-primitive order.
        std::vector<detail::FlattenedClippedOpacityMicromapTask> flattenedTasks;
        std::size_t totalTaskCount = 0u;
        for (const detail::PerTetOpacityMicromapWork& work : perTetOmmWork)
            totalTaskCount += work.tasks.size();
        flattenedTasks.reserve(totalTaskCount);
        for (std::size_t tetIndex = 0; tetIndex < tetCount; ++tetIndex)
        {
            const auto& tasks = perTetOmmWork[tetIndex].tasks;
            for (std::size_t localTaskIndex = 0; localTaskIndex < tasks.size(); ++localTaskIndex)
                flattenedTasks.push_back({ tetIndex, localTaskIndex });
        }

        const unsigned int workerCount = detail::normalizedThreadCount(
            options.threadCount,
            std::max<std::size_t>(flattenedTasks.size(), 1u));
        const std::size_t maximumTasksPerBatch = std::max<std::size_t>(
            1u,
            static_cast<std::size_t>(workerCount) * 2u);
        const std::size_t workingSetCap =
            options.opacityMicromaps.maximumParallelRebakeWorkingSetBytes;
        const std::size_t isolatedThreshold =
            workingSetCap == 0u
                ? std::numeric_limits<std::size_t>::max()
                : std::max<std::size_t>(1u, workingSetCap / workerCount);

        // Phases 3-5: form bounded contiguous batches, classify in parallel,
        // then commit in stable flattened order. A batch containing one regular
        // child gives that child the full worker budget for cell-level parallelism.
        std::size_t batchBegin = 0u;
        while (batchBegin < flattenedTasks.size())
        {
            std::size_t batchEnd = batchBegin;
            std::size_t estimatedBytes = 0u;
            while (batchEnd < flattenedTasks.size() &&
                   batchEnd - batchBegin < maximumTasksPerBatch)
            {
                const auto flat = flattenedTasks[batchEnd];
                const auto& task =
                    perTetOmmWork[flat.tetIndex].tasks[flat.localTaskIndex];
                const std::size_t estimate = task.estimatedWorkingSetBytes;
                if (batchEnd > batchBegin)
                {
                    if (estimate > isolatedThreshold) break;
                    if (workingSetCap != 0u &&
                        estimatedBytes > workingSetCap -
                            std::min(estimate, workingSetCap))
                        break;
                    if (workingSetCap != 0u && estimatedBytes + estimate > workingSetCap)
                        break;
                }
                estimatedBytes = estimate >
                    std::numeric_limits<std::size_t>::max() - estimatedBytes
                        ? std::numeric_limits<std::size_t>::max()
                        : estimatedBytes + estimate;
                ++batchEnd;
                if (estimate > isolatedThreshold) break;
            }
            if (batchEnd == batchBegin) ++batchEnd;

            const std::size_t batchCount = batchEnd - batchBegin;
            std::vector<detail::GeneratedOpacityMicromap> generated(batchCount);
            std::size_t regularTaskCount = 0u;
            std::size_t onlyRegularTask = 0u;
            for (std::size_t i = 0; i < batchCount; ++i)
            {
                const auto flat = flattenedTasks[batchBegin + i];
                const auto& task =
                    perTetOmmWork[flat.tetIndex].tasks[flat.localTaskIndex];
                const auto& assignment = resolvedOpacityMicromaps.sourceTriangles[
                    static_cast<std::size_t>(task.originalSourceTriangle)];
                if (assignment.ommIndexOrSpecial >= 0)
                {
                    ++regularTaskCount;
                    onlyRegularTask = i;
                }
            }

            auto generateTask = [&](std::size_t batchIndex, int internalThreadCount)
            {
                const auto flat = flattenedTasks[batchBegin + batchIndex];
                const auto& task =
                    perTetOmmWork[flat.tetIndex].tasks[flat.localTaskIndex];
                const auto& assignment = resolvedOpacityMicromaps.sourceTriangles[
                    static_cast<std::size_t>(task.originalSourceTriangle)];
                generated[batchIndex] =
                    detail::generateClippedTriangleOpacityMicromap(
                        assignment,
                        resolvedOpacityMicromaps,
                        task.childSourceBarycentrics,
                        options.opacityMicromaps,
                        internalThreadCount);
            };

            if (regularTaskCount <= 1u)
            {
                for (std::size_t i = 0; i < batchCount; ++i)
                    generateTask(i, i == onlyRegularTask && regularTaskCount == 1u
                        ? options.threadCount
                        : 1);
            }
            else
            {
                detail::parallelForRanges(
                    batchCount,
                    options.threadCount,
                    [&](std::size_t begin, std::size_t end)
                    {
                        for (std::size_t i = begin; i < end; ++i)
                            generateTask(i, 1);
                    });
            }

            // Stable serial commit controls first-occurrence deduplication,
            // descriptor offsets, local array indices, and diagnostics.
            for (std::size_t i = 0; i < batchCount; ++i)
            {
                const auto flat = flattenedTasks[batchBegin + i];
                const auto& task =
                    perTetOmmWork[flat.tetIndex].tasks[flat.localTaskIndex];
                detail::PerTetOpacityMicromapWork& work =
                    perTetOmmWork[flat.tetIndex];
                ClippedTetMesh& clipped = perTet[flat.tetIndex];
                detail::GeneratedOpacityMicromap& child = generated[i];
                const auto committed = work.deduplicator.commit(
                    child,
                    clipped.opacityMicromaps.array);
                if (task.triangleOrdinal >= work.logicalReferences.size())
                    throw std::runtime_error("Internal OMM task triangle ordinal is out of range");
                work.logicalReferences[task.triangleOrdinal] = committed.first;

                ++clipped.opacityMicromaps.ommTriangleCount;
                clipped.opacityMicromaps.unknownMicrotriangleCount +=
                    child.unknownMicrotriangleCount;
                clipped.opacityMicromaps.conservativeFallbackMicrotriangleCount +=
                    child.conservativeFallbackMicrotriangleCount;
                if (child.promotedToFourState)
                    ++clipped.opacityMicromaps.promotedToFourStateCount;
                if (child.special)
                    ++clipped.opacityMicromaps.specialReferenceCount;
                else if (committed.second)
                    ++clipped.opacityMicromaps.deduplicatedReferenceCount;
            }
            batchBegin = batchEnd;
        }

        // Phase 6: rebuild deterministic local histograms and partition shared
        // mini-mesh triangles into ordinary and OMM-enabled geometry parts.
        for (std::size_t tetIndex = 0; tetIndex < tetCount; ++tetIndex)
        {
            ClippedTetMesh& clipped = perTet[tetIndex];
            detail::PerTetOpacityMicromapWork& work = perTetOmmWork[tetIndex];
            detail::MiniMeshOmmDeduplicator::rebuildHistogram(
                clipped.opacityMicromaps.array);
            clipped.opacityMicromaps.generatedNonuniformOmmCount =
                clipped.opacityMicromaps.array.descs.size();

            const std::size_t triangleCount =
                clipped.sourceTriangleForTriangle.size();
            if (clipped.mesh.indices.size() != triangleCount * 3u)
                throw std::runtime_error("Internal clipped mesh triangle metadata is inconsistent");
            for (std::size_t triangleOrdinal = 0; triangleOrdinal < triangleCount; ++triangleOrdinal)
            {
                const int sourceTriangle =
                    clipped.sourceTriangleForTriangle[triangleOrdinal];
                if (sourceTriangle < 0 ||
                    static_cast<std::size_t>(sourceTriangle) >=
                        resolvedOpacityMicromaps.sourceTriangles.size())
                    throw std::runtime_error("Clipped source triangle ID is outside resolved OMM input");
                const auto& assignment = resolvedOpacityMicromaps.sourceTriangles[
                    static_cast<std::size_t>(sourceTriangle)];
                const std::size_t indexBase = triangleOrdinal * 3u;

                if (assignment.usesOpacityMicromap)
                {
                    const std::int32_t logicalReference =
                        work.logicalReferences[triangleOrdinal];
                    if (logicalReference == std::numeric_limits<std::int32_t>::min())
                        throw std::runtime_error("OMM-enabled child triangle has no committed logical reference");
                    std::size_t partIndex = clipped.opacityMicromaps.ommGeometryParts.size();
                    for (std::size_t i = 0; i < clipped.opacityMicromaps.ommGeometryParts.size(); ++i)
                    {
                        const auto& part = clipped.opacityMicromaps.ommGeometryParts[i];
                        if (part.sourceGeometryID == assignment.sourceGeometryID &&
                            part.fallbackGeometryOpaque == assignment.fallbackGeometryOpaque)
                        {
                            partIndex = i;
                            break;
                        }
                    }
                    if (partIndex == clipped.opacityMicromaps.ommGeometryParts.size())
                    {
                        ClippedTetOmmGeometryPart part;
                        part.sourceGeometryID = assignment.sourceGeometryID;
                        part.fallbackGeometryOpaque = assignment.fallbackGeometryOpaque;
                        clipped.opacityMicromaps.ommGeometryParts.push_back(std::move(part));
                    }
                    auto& part = clipped.opacityMicromaps.ommGeometryParts[partIndex];
                    part.triangleIndices.insert(
                        part.triangleIndices.end(),
                        clipped.mesh.indices.begin() + static_cast<std::ptrdiff_t>(indexBase),
                        clipped.mesh.indices.begin() + static_cast<std::ptrdiff_t>(indexBase + 3u));
                    part.sourceTriangleForTriangle.push_back(sourceTriangle);
                    part.logicalOmmReferences.push_back(logicalReference);
                }
                else
                {
                    std::size_t partIndex = clipped.opacityMicromaps.ordinaryGeometryParts.size();
                    for (std::size_t i = 0; i < clipped.opacityMicromaps.ordinaryGeometryParts.size(); ++i)
                    {
                        const auto& part = clipped.opacityMicromaps.ordinaryGeometryParts[i];
                        if (part.sourceGeometryID == assignment.sourceGeometryID &&
                            part.geometryOpaque == assignment.fallbackGeometryOpaque)
                        {
                            partIndex = i;
                            break;
                        }
                    }
                    if (partIndex == clipped.opacityMicromaps.ordinaryGeometryParts.size())
                    {
                        ClippedTetOrdinaryGeometryPart part;
                        part.sourceGeometryID = assignment.sourceGeometryID;
                        part.geometryOpaque = assignment.fallbackGeometryOpaque;
                        clipped.opacityMicromaps.ordinaryGeometryParts.push_back(std::move(part));
                    }
                    auto& part = clipped.opacityMicromaps.ordinaryGeometryParts[partIndex];
                    part.triangleIndices.insert(
                        part.triangleIndices.end(),
                        clipped.mesh.indices.begin() + static_cast<std::ptrdiff_t>(indexBase),
                        clipped.mesh.indices.begin() + static_cast<std::ptrdiff_t>(indexBase + 3u));
                    part.sourceTriangleForTriangle.push_back(sourceTriangle);
                }
            }
            for (ClippedTetOmmGeometryPart& part : clipped.opacityMicromaps.ommGeometryParts)
                part.recommendedIndexFormat =
                    chooseOpacityMicromapIndexFormat(part.logicalOmmReferences);
        }
    }
#endif

    if (options.includeEmptyTets)
        return perTet;

    std::vector<ClippedTetMesh> result;
    result.reserve(std::min<std::size_t>(tetCount, 1024u));
    for (std::size_t tetIndex = 0; tetIndex < tetCount; ++tetIndex)
    {
        if (keep[tetIndex]) result.push_back(std::move(perTet[tetIndex]));
    }
    return result;
}

// Clips the source surface into per-tet mini-meshes for export or rendering.
// The optional outward plane offset creates augmented clipping planes without changing the cage
// itself. When deformation-region clipping CSR is present, each tet may import
// only its exact source ownership plus the exact ownership of its current
// full-index-shared face neighbors. This non-transitive one-ring preserves
// ordinary padding without crossing a copied local cut, even if its two sides
// reconnect elsewhere in the cage.
inline std::vector<ClippedTetMesh> clipSurfaceToAugmentedTets(
    const std::vector<vec3f>& positions,
    const std::vector<int>& triangleIndices,
    const std::vector<VertexAttribute>& attributes,
    const TetCageMesh& cage,
    const ClipOptions& options)
{
    TriangleMesh mesh;
    mesh.positions = positions;
    mesh.indices = triangleIndices;
    mesh.attributes = attributes;
    return clipSurfaceToAugmentedTets(mesh, cage, options);
}


// Clips frame-0 source triangles against the non-augmented cage. Every emitted vertex stores tet
// barycentrics plus its exact source-triangle correspondence for later keyframes, diagnostics, and
// cage optimization. Local per-tet ownership is honored when the cage carries
// deformation-region clipping CSR metadata.
inline EmbeddedTetSurface buildEmbeddedSurfaceSamples(
    const TriangleMesh& sourceMesh,
    const TetCageMesh& cage,
    int threadCount = 0)
{
    if (cage.sourceTriangleExcluded.empty())
    {
        const detail::ComponentSourceTriangleFilter sourceTriangleFilter =
            detail::makeComponentSourceTriangleFilter(
                cage,
                sourceMesh.indices.size() / 3u,
                nullptr);
        return detail::buildEmbeddedSurfaceSamplesInternal(
            sourceMesh,
            cage,
            threadCount,
            sourceTriangleFilter.enabled() ? &sourceTriangleFilter : nullptr);
    }

    const TriangleExclusionResult exclusion = resolveTriangleExclusion(
        sourceMesh,
        cage.sourceTriangleExcluded);
    const TriangleMesh activeMesh = makeActiveTriangleMesh(sourceMesh, exclusion);
    const detail::ComponentSourceTriangleFilter sourceTriangleFilter =
        detail::makeComponentSourceTriangleFilter(
            cage,
            sourceMesh.indices.size() / 3u,
            &exclusion);
    EmbeddedTetSurface embedded = detail::buildEmbeddedSurfaceSamplesInternal(
        activeMesh,
        cage,
        threadCount,
        sourceTriangleFilter.enabled() ? &sourceTriangleFilter : nullptr);

    for (EmbeddedTetMesh& tetMesh : embedded.tetMeshes)
    {
        for (EmbeddedTetVertex& vertex : tetMesh.vertices)
        {
            if (vertex.sourceTriangleIndex < 0 ||
                static_cast<std::size_t>(vertex.sourceTriangleIndex) >=
                    exclusion.activeSourceTriangleOriginalIndices.size())
            {
                throw std::runtime_error(
                    "Embedded surface contains a compact source triangle index outside the resolved active domain.");
            }
            vertex.sourceTriangleIndex = exclusion.activeSourceTriangleOriginalIndices[
                static_cast<std::size_t>(vertex.sourceTriangleIndex)];
        }
    }
    return embedded;
}

// Array-based convenience overload for buildEmbeddedSurfaceSamples(...).
inline EmbeddedTetSurface buildEmbeddedSurfaceSamples(
    const std::vector<vec3f>& positions,
    const std::vector<int>& triangleIndices,
    const std::vector<VertexAttribute>& attributes,
    const TetCageMesh& cage,
    int threadCount = 0)
{
    TriangleMesh mesh;
    mesh.positions = positions;
    mesh.indices = triangleIndices;
    mesh.attributes = attributes;
    return buildEmbeddedSurfaceSamples(mesh, cage, threadCount);
}

// Measures reconstruction distances for one cage pose by comparing tet-recombined embedded
// samples with their exact corresponding points on the target keyframe.
inline EmbeddedSurfaceDistanceStats computeEmbeddedSurfaceDistanceStats(
    const TriangleMesh& targetKeyframeMesh,
    const EmbeddedTetSurface& embeddedSurface,
    const std::vector<vec3f>& cageVertices,
    int threadCount = 0)
{
    detail::validateTriangleMesh(targetKeyframeMesh);
    detail::ObjMesh targetInternal = detail::toInternalMesh(targetKeyframeMesh);
    return detail::computeEmbeddedSurfaceDistanceStatsInternal(
        targetInternal,
        embeddedSurface,
        cageVertices,
        threadCount);
}

// Measures how well a cage pose reconstructs the embedded source surface for a keyframe.
// The metric is the distance between tet-recombined samples and linked high-resolution keyframe
// points.
inline EmbeddedSurfaceDistanceStats computeEmbeddedSurfaceDistanceStats(
    const std::vector<vec3f>& targetPositions,
    const std::vector<int>& targetTriangleIndices,
    const std::vector<VertexAttribute>& targetAttributes,
    const EmbeddedTetSurface& embeddedSurface,
    const std::vector<vec3f>& cageVertices,
    int threadCount = 0)
{
    TriangleMesh mesh;
    mesh.positions = targetPositions;
    mesh.indices = targetTriangleIndices;
    mesh.attributes = targetAttributes;
    return computeEmbeddedSurfaceDistanceStats(mesh, embeddedSurface, cageVertices, threadCount);
}


// Computes the same correspondence-based reconstruction metric independently for every tet. The
// result is indexed by tet index; tets without embedded surface samples report sampleCount == 0.
inline EmbeddedSurfacePerTetDistanceStats computeEmbeddedSurfacePerTetDistanceStats(
    const TriangleMesh& targetKeyframeMesh,
    const EmbeddedTetSurface& embeddedSurface,
    const std::vector<vec3f>& cageVertices,
    int threadCount = 0)
{
    detail::validateTriangleMesh(targetKeyframeMesh);
    detail::ObjMesh targetInternal = detail::toInternalMesh(targetKeyframeMesh);
    return detail::computeEmbeddedSurfacePerTetDistanceStatsInternal(
        targetInternal,
        embeddedSurface,
        cageVertices,
        threadCount);
}

// Same as the TriangleMesh overload, but accepts positions, indices, and attributes separately.
// This overload keeps the API friendly to engines with custom mesh containers.
inline EmbeddedSurfacePerTetDistanceStats computeEmbeddedSurfacePerTetDistanceStats(
    const std::vector<vec3f>& targetPositions,
    const std::vector<int>& targetTriangleIndices,
    const std::vector<VertexAttribute>& targetAttributes,
    const EmbeddedTetSurface& embeddedSurface,
    const std::vector<vec3f>& cageVertices,
    int threadCount = 0)
{
    TriangleMesh mesh;
    mesh.positions = targetPositions;
    mesh.indices = targetTriangleIndices;
    mesh.attributes = targetAttributes;
    return computeEmbeddedSurfacePerTetDistanceStats(mesh, embeddedSurface, cageVertices, threadCount);
}

// Merges per-tet sample-count-weighted distance statistics in frame order.
// Reused by adaptive keyframe construction and sample-side CSV reporting.
inline void mergeEmbeddedSurfacePerTetDistanceStats(
    std::vector<EmbeddedSurfaceDistanceStats>& aggregate,
    const std::vector<EmbeddedSurfaceDistanceStats>& frameStats)
{
    if (aggregate.empty())
    {
        aggregate.resize(frameStats.size());
    }
    if (aggregate.size() != frameStats.size())
    {
        throw std::runtime_error("Cannot merge per-tet reconstruction errors: tet counts differ.");
    }

    for (std::size_t i = 0; i < frameStats.size(); ++i)
    {
        const EmbeddedSurfaceDistanceStats& frame = frameStats[i];
        if (frame.sampleCount == 0u)
        {
            continue;
        }

        EmbeddedSurfaceDistanceStats& dst = aggregate[i];
        if (dst.sampleCount == 0u)
        {
            dst = frame;
            continue;
        }

        const double oldCount = static_cast<double>(dst.sampleCount);
        const double addCount = static_cast<double>(frame.sampleCount);
        const double newCount = oldCount + addCount;
        const double sumDistance = dst.averageDistance * oldCount + frame.averageDistance * addCount;
        const double sumSquared = dst.meanSquaredDistance * oldCount + frame.meanSquaredDistance * addCount;

        dst.sampleCount += frame.sampleCount;
        dst.minDistance = std::min(dst.minDistance, frame.minDistance);
        dst.maxDistance = std::max(dst.maxDistance, frame.maxDistance);
        dst.averageDistance = sumDistance / newCount;
        dst.meanSquaredDistance = sumSquared / newCount;
        dst.rmsDistance = std::sqrt(std::max(0.0, dst.meanSquaredDistance));
    }
}

namespace detail { namespace keyframe_adaptive {
using Vec3d = core::Vec3;
using core::dot;
using core::cross;

// Keep the original reciprocal-multiply normalization and threshold exactly.
inline bool normalize(Vec3d& v)
{
    const double n = std::sqrt(std::max(0.0, dot(v, v)));
    if (!(n > 1.0e-30) || !std::isfinite(n)) return false;
    v = v * (1.0 / n);
    return true;
}

inline Vec3d toVec3d(const vec3f& p) { return {p.x, p.y, p.z}; }

inline Vec3d recombineEmbeddedVertex(
    const EmbeddedTetVertex& v,
    const std::vector<vec3f>& cageVertices)
{
    Vec3d out{};
    const double b[4] = { v.barycentric.x, v.barycentric.y, v.barycentric.z, v.barycentric.w };
    for (int k = 0; k < 4; ++k)
    {
        const int ci = v.cageVertex[static_cast<std::size_t>(k)];
        if (ci < 0 || static_cast<std::size_t>(ci) >= cageVertices.size())
        {
            throw std::runtime_error("Embedded vertex references a cage vertex outside the cage.");
        }
        out = out + toVec3d(cageVertices[static_cast<std::size_t>(ci)]) * b[k];
    }
    return out;
}

inline std::vector<double> computePerTetNormalScores(
    const TriangleMesh& targetMesh,
    const EmbeddedTetSurface& embedded,
    const std::vector<vec3f>& cageVertices)
{
    std::vector<double> sums(embedded.tetMeshes.size(), 0.0);
    std::vector<std::size_t> counts(embedded.tetMeshes.size(), 0u);
    for (std::size_t ti = 0; ti < embedded.tetMeshes.size(); ++ti)
    {
        const EmbeddedTetMesh& tm = embedded.tetMeshes[ti];
        for (std::size_t j = 0; j + 2u < tm.indices.size(); j += 3u)
        {
            const int ia = tm.indices[j + 0u];
            const int ib = tm.indices[j + 1u];
            const int ic = tm.indices[j + 2u];
            if (ia < 0 || ib < 0 || ic < 0 ||
                static_cast<std::size_t>(ia) >= tm.vertices.size() ||
                static_cast<std::size_t>(ib) >= tm.vertices.size() ||
                static_cast<std::size_t>(ic) >= tm.vertices.size())
            {
                continue;
            }
            const EmbeddedTetVertex& va = tm.vertices[static_cast<std::size_t>(ia)];
            const int sourceTri = va.sourceTriangleIndex;
            if (sourceTri < 0 || static_cast<std::size_t>(sourceTri) * 3u + 2u >= targetMesh.indices.size())
            {
                continue;
            }
            const Vec3d p0 = recombineEmbeddedVertex(va, cageVertices);
            const Vec3d p1 = recombineEmbeddedVertex(tm.vertices[static_cast<std::size_t>(ib)], cageVertices);
            const Vec3d p2 = recombineEmbeddedVertex(tm.vertices[static_cast<std::size_t>(ic)], cageVertices);
            Vec3d cageN = cross(p1 - p0, p2 - p0);
            if (!normalize(cageN)) continue;
            const int ta = targetMesh.indices[static_cast<std::size_t>(sourceTri) * 3u + 0u];
            const int tb = targetMesh.indices[static_cast<std::size_t>(sourceTri) * 3u + 1u];
            const int tc = targetMesh.indices[static_cast<std::size_t>(sourceTri) * 3u + 2u];
            if (ta < 0 || tb < 0 || tc < 0 ||
                static_cast<std::size_t>(ta) >= targetMesh.positions.size() ||
                static_cast<std::size_t>(tb) >= targetMesh.positions.size() ||
                static_cast<std::size_t>(tc) >= targetMesh.positions.size())
            {
                continue;
            }
            Vec3d targetN = cross(toVec3d(targetMesh.positions[static_cast<std::size_t>(tb)]) - toVec3d(targetMesh.positions[static_cast<std::size_t>(ta)]),
                                  toVec3d(targetMesh.positions[static_cast<std::size_t>(tc)]) - toVec3d(targetMesh.positions[static_cast<std::size_t>(ta)]));
            if (!normalize(targetN)) continue;
            sums[ti] += 1.0 - std::abs(std::max(-1.0, std::min(1.0, dot(cageN, targetN))));
            ++counts[ti];
        }
    }
    for (std::size_t i = 0; i < sums.size(); ++i)
    {
        if (counts[i] > 0u) sums[i] /= static_cast<double>(counts[i]);
    }
    return sums;
}

struct AggregatedError
{
    std::vector<EmbeddedSurfaceDistanceStats> perTet;
    std::vector<double> normalScorePerTet;
    std::size_t sampleCount = 0;
    double meanSquaredDistance = 0.0;
    double rmsDistance = 0.0;
    double maxDistance = 0.0;
};

inline AggregatedError evaluateBindingCageErrors(
    const AdaptiveKeyframeRefinementOptions& opt,
    const KeyframeMeshSequence& sequence,
    const CageBuildOptions& bindingOptions,
    const TriangleMesh& sourceMesh,
    const CageBuildResult& build)
{
    if (build.bindings.empty())
    {
        throw std::runtime_error("Adaptive cage refinement requires deformation bindings. Build the initial cage with buildBindings enabled.");
    }

    const EmbeddedTetSurface embedded = buildEmbeddedSurfaceSamples(
        sourceMesh,
        build.cage,
        bindingOptions.threadCount);

    std::vector<EmbeddedSurfaceDistanceStats> aggregate;
    std::vector<double> normalScoreSums;
    std::vector<std::size_t> normalScoreCounts;
    for (std::size_t i = 0u; i < sequence.frameCount; ++i)
    {
        const TriangleMesh& keyframeMesh = sequence.frame(i);
        if (keyframeMesh.positions.size() != sourceMesh.positions.size() ||
            keyframeMesh.indices != sourceMesh.indices)
            throw std::runtime_error("Adaptive keyframe topology mismatch at later-frame index " + std::to_string(i));
        std::size_t fallbackCount = 0u;
        const std::vector<vec3f> cageVertices = deformCageVertices(
            keyframeMesh,
            build.bindings,
            DeformOptions{bindingOptions.unitTriangleNormal, bindingOptions.threadCount},
            &fallbackCount);
        const EmbeddedSurfacePerTetDistanceStats perTet =
            computeEmbeddedSurfacePerTetDistanceStats(
                keyframeMesh,
                embedded,
                cageVertices,
                bindingOptions.threadCount);
        mergeEmbeddedSurfacePerTetDistanceStats(aggregate, perTet.perTet);

        if (opt.normalWeight > 0.0)
        {
            const std::vector<double> normalScores = computePerTetNormalScores(keyframeMesh, embedded, cageVertices);
            if (normalScores.size() > normalScoreSums.size()) normalScoreSums.resize(normalScores.size(), 0.0);
            if (normalScores.size() > normalScoreCounts.size()) normalScoreCounts.resize(normalScores.size(), 0u);
            for (std::size_t t = 0; t < normalScores.size(); ++t)
            {
                normalScoreSums[t] += normalScores[t];
                ++normalScoreCounts[t];
            }
        }
    }

    AggregatedError out;
    out.perTet = std::move(aggregate);
    out.normalScorePerTet.resize(out.perTet.size(), 0.0);
    for (std::size_t t = 0; t < out.normalScorePerTet.size() && t < normalScoreSums.size(); ++t)
    {
        if (normalScoreCounts[t] > 0u)
        {
            out.normalScorePerTet[t] = normalScoreSums[t] / static_cast<double>(normalScoreCounts[t]);
        }
    }
    double sumSquared = 0.0;
    for (const EmbeddedSurfaceDistanceStats& s : out.perTet)
    {
        out.sampleCount += s.sampleCount;
        sumSquared += s.meanSquaredDistance * static_cast<double>(s.sampleCount);
        out.maxDistance = std::max(out.maxDistance, s.maxDistance);
    }
    if (out.sampleCount > 0u)
    {
        out.meanSquaredDistance = sumSquared / static_cast<double>(out.sampleCount);
        out.rmsDistance = std::sqrt(std::max(0.0, out.meanSquaredDistance));
    }
    return out;
}


inline std::vector<unsigned char> chooseTetsToSplit(
    const AdaptiveKeyframeRefinementOptions& opt,
    const AggregatedError& errors,
    std::size_t tetCount)
{
    std::vector<unsigned char> split(tetCount, 0u);
    if (errors.perTet.empty() || tetCount == 0u)
    {
        return split;
    }

    struct Candidate
    {
        std::size_t tet = 0u;
        double score = 0.0;
    };
    std::vector<Candidate> candidates;
    candidates.reserve(errors.perTet.size());
    for (std::size_t t = 0; t < errors.perTet.size() && t < tetCount; ++t)
    {
        const EmbeddedSurfaceDistanceStats& s = errors.perTet[t];
        if (s.sampleCount == 0u)
        {
            continue;
        }
        bool aboveThreshold = false;
        if (opt.targetRms > 0.0 && s.rmsDistance > opt.targetRms)
        {
            aboveThreshold = true;
        }
        if (opt.targetMax > 0.0 && s.maxDistance > opt.targetMax)
        {
            aboveThreshold = true;
        }
        const double normalScore = (t < errors.normalScorePerTet.size()) ? errors.normalScorePerTet[t] : 0.0;
        const double combinedError = s.meanSquaredDistance + opt.normalWeight * normalScore;
        const double score = combinedError * std::sqrt(static_cast<double>(std::max<std::size_t>(1u, s.sampleCount)));
        if (aboveThreshold || (opt.targetRms <= 0.0 && opt.targetMax <= 0.0))
        {
            candidates.push_back(Candidate{ t, score });
        }
    }

    std::sort(candidates.begin(), candidates.end(), [](const Candidate& a, const Candidate& b)
    {
        return a.score > b.score;
    });

    std::size_t desired = candidates.size();
    if (opt.splitTopFraction > 0.0 && opt.splitTopFraction < 1.0)
    {
        desired = std::max<std::size_t>(1u, static_cast<std::size_t>(std::ceil(static_cast<double>(candidates.size()) * opt.splitTopFraction)));
    }
    if (opt.maxSplitTetsPerPass > 0)
    {
        desired = std::min<std::size_t>(desired, static_cast<std::size_t>(opt.maxSplitTetsPerPass));
    }
    desired = std::min<std::size_t>(desired, candidates.size());

    for (std::size_t i = 0; i < desired; ++i)
    {
        split[candidates[i].tet] = 1u;
    }
    return split;
}


} } // namespace detail::keyframe_adaptive

// Runs error-driven one-to-four refinement on an already built reference cage.
// The build is passed by value so callers can retain it or move it without an
// extra cage copy. Binding mode/normal convention/threading come from buildOptions.
// Rebinding never reruns compaction, and the original cull/compaction snapshot
// survives every pass. Final augmented clipping/position optimization stay later.
inline AdaptiveKeyframeRefinementResult refineCageForKeyframes(
    const TriangleMesh& sourceMesh, CageBuildResult initialBuild,
    const KeyframeMeshSequence& keyframes, const CageBuildOptions& buildOptions,
    const AdaptiveKeyframeRefinementOptions& options = {})
{
    if (options.maxPasses < 0 || !std::isfinite(options.targetRms) || options.targetRms < 0.0 ||
        !std::isfinite(options.targetMax) || options.targetMax < 0.0 ||
        !std::isfinite(options.splitTopFraction) || options.splitTopFraction < 0.0 || options.splitTopFraction > 1.0 ||
        !std::isfinite(options.normalWeight) || options.normalWeight < 0.0)
        throw std::runtime_error("Invalid adaptive keyframe refinement limits, targets or normal weight");
    AdaptiveKeyframeRefinementResult out;
    out.build = std::move(initialBuild);
    if (options.maxPasses == 0) return out;
    if (keyframes.frameCount == 0)
    { out.stop = AdaptiveKeyframeRefinementStop::NoKeyframes; return out; }
    if (buildOptions.singleTet.enabled)
    { out.stop = AdaptiveKeyframeRefinementStop::SingleTetrahedron; return out; }
    if (!keyframes.frame) throw std::runtime_error("Adaptive keyframe refinement requires a frame evaluator");
    CageBuildOptions bindingOptions = buildOptions;
    bindingOptions.keepEmptyTets = true;
    bindingOptions.compaction.enabled = false;
    bindingOptions.singleTet.enabled = false;
    bindingOptions.buildBindings = true;
    const auto observe = [&](AdaptiveKeyframeRefinementEvent event, const AdaptiveKeyframeRefinementPass& pass)
    { if (options.observe) options.observe(event, pass); };
    observe(AdaptiveKeyframeRefinementEvent::Started, {});
    out.stop = AdaptiveKeyframeRefinementStop::PassLimit;
    for (int pass = 0; pass < options.maxPasses; ++pass)
    {
        auto errors = detail::keyframe_adaptive::evaluateBindingCageErrors(options, keyframes, bindingOptions, sourceMesh, out.build);
        AdaptiveKeyframeRefinementPass stats;
        stats.passIndex = static_cast<std::size_t>(pass);
        stats.inputVertexCount = stats.outputVertexCount = out.build.cage.vertices.size();
        stats.inputTetCount = stats.outputTetCount = out.build.cage.tetrahedra.size() / 4u;
        stats.sampleCount = errors.sampleCount;
        stats.meanSquaredDistance = errors.meanSquaredDistance;
        stats.rmsDistance = errors.rmsDistance; stats.maxDistance = errors.maxDistance;
        observe(AdaptiveKeyframeRefinementEvent::Evaluated, stats);
        const bool rmsOk = options.targetRms > 0.0 && errors.rmsDistance <= options.targetRms;
        const bool maxOk = options.targetMax > 0.0 && errors.maxDistance <= options.targetMax;
        const bool hasTarget = options.targetRms > 0.0 || options.targetMax > 0.0;
        if (hasTarget && (options.targetRms <= 0.0 || rmsOk) && (options.targetMax <= 0.0 || maxOk))
        {
            out.stop = AdaptiveKeyframeRefinementStop::ErrorTargetReached;
            out.passes.push_back(stats); break;
        }
        const auto split = detail::keyframe_adaptive::chooseTetsToSplit(options, errors, stats.inputTetCount);
        stats.selectedTetCount = static_cast<std::size_t>(std::count(split.begin(), split.end(), static_cast<unsigned char>(1u)));
        if (stats.selectedTetCount == 0u)
        {
            out.stop = AdaptiveKeyframeRefinementStop::NoEligibleTets;
            out.passes.push_back(stats); break;
        }
        observe(AdaptiveKeyframeRefinementEvent::SplitSelected, stats);
        auto refined = refineCageBySplittingTets(out.build.cage, split);
        auto next = buildBindingsForCage(sourceMesh, refined, bindingOptions);
        next.cullStats = out.build.cullStats;
        next.compactionStats = out.build.compactionStats;
        next.preCompactionCage = std::move(out.build.preCompactionCage);
        out.build = std::move(next);
        stats.outputVertexCount = out.build.cage.vertices.size();
        stats.outputTetCount = out.build.cage.tetrahedra.size() / 4u;
        observe(AdaptiveKeyframeRefinementEvent::Refined, stats);
        out.passes.push_back(stats);
    }
    return out;
}

// Refines one already-deformed cage keyframe with the portable CPU optimizer. Tet connectivity and
// embedded correspondences remain fixed; the loss combines source-correspondence error with anchor,
// edge-length, volume, and Laplacian regularization.
inline OptimizedCageKeyframe optimizeCageForKeyframe(
    const TriangleMesh& targetKeyframeMesh,
    const TetCageMesh& cageTopology,
    const EmbeddedTetSurface& embeddedSurface,
    const std::vector<vec3f>& initialCageVertices,
    const CageOptimizationOptions& options)
{
    detail::validateTriangleMesh(targetKeyframeMesh);
    detail::ObjMesh targetInternal = detail::toInternalMesh(targetKeyframeMesh);

    detail::ObjMesh activeScaleInternal;
    const detail::ObjMesh* learningRateScaleMesh = nullptr;
    if (!cageTopology.sourceTriangleExcluded.empty())
    {
        const TriangleExclusionResult exclusion = resolveTriangleExclusion(
            targetKeyframeMesh,
            cageTopology.sourceTriangleExcluded);
        const TriangleMesh activeTarget = makeActiveTriangleMesh(
            targetKeyframeMesh,
            exclusion);
        activeScaleInternal = detail::toInternalMesh(activeTarget);
        learningRateScaleMesh = &activeScaleInternal;
    }

    return detail::optimizeCageForKeyframeInternal(
        targetInternal,
        cageTopology,
        embeddedSurface,
        initialCageVertices,
        options,
        learningRateScaleMesh);
}

// Refines one binding-mode cage keyframe with the portable CPU optimizer.
// The target surface correspondence comes from embedded source-triangle barycentrics, not
// closest-point search.
inline OptimizedCageKeyframe optimizeCageForKeyframe(
    const std::vector<vec3f>& targetPositions,
    const std::vector<int>& targetTriangleIndices,
    const std::vector<VertexAttribute>& targetAttributes,
    const TetCageMesh& cageTopology,
    const EmbeddedTetSurface& embeddedSurface,
    const std::vector<vec3f>& initialCageVertices,
    const CageOptimizationOptions& options)
{
    TriangleMesh mesh;
    mesh.positions = targetPositions;
    mesh.indices = targetTriangleIndices;
    mesh.attributes = targetAttributes;
    return optimizeCageForKeyframe(mesh, cageTopology, embeddedSurface, initialCageVertices, options);
}

// Refines independent cage keyframes in parallel. Each per-keyframe optimizer runs single-threaded
// inside this batch helper to avoid nested oversubscription; call optimizeCageForKeyframe(...) in a
// sequential loop when intra-keyframe sample parallelism is preferable.
inline std::vector<OptimizedCageKeyframe> optimizeCageKeyframes(
    const std::vector<TriangleMesh>& targetKeyframeMeshes,
    const TetCageMesh& cageTopology,
    const EmbeddedTetSurface& embeddedSurface,
    const std::vector<std::vector<vec3f>>& initialCageVerticesPerKeyframe,
    const CageOptimizationOptions& options)
{
    if (targetKeyframeMeshes.size() != initialCageVerticesPerKeyframe.size())
    {
        throw std::runtime_error("optimizeCageKeyframes requires one initial cage vertex array per target keyframe.");
    }
    if (options.threadCount < 0)
    {
        throw std::runtime_error("CageOptimizationOptions::threadCount must be non-negative.");
    }

    const std::size_t count = targetKeyframeMeshes.size();
    std::vector<OptimizedCageKeyframe> out(count);

    detail::parallelForRanges(
        count,
        options.threadCount,
        [&](std::size_t begin, std::size_t end)
        {
            for (std::size_t i = begin; i < end; ++i)
            {
                CageOptimizationOptions perFrame = options;
                perFrame.randomSeed = options.randomSeed +
                    static_cast<std::uint32_t>(i * 1664525u + 1013904223u);

                // This batch helper parallelizes across keyframes. Keep each
                // per-keyframe optimization single-threaded to avoid nested
                // oversubscription. Call optimizeCageForKeyframe directly in a
                // sequential loop if you prefer intra-keyframe sample parallelism.
                if (count > 1u)
                {
                    perFrame.threadCount = 1;
                }

                out[i] = optimizeCageForKeyframe(
                    targetKeyframeMeshes[i],
                    cageTopology,
                    embeddedSurface,
                    initialCageVerticesPerKeyframe[i],
                    perFrame);
            }
        });

    return out;
}




// Formats public binding records as deterministic diagnostic text. Applications normally keep the
// binding vector in memory and pass it directly to deformCageVertices(...).
inline std::string makeBindingReport(const std::vector<CageBinding>& bindings)
{
    std::ostringstream out;
    out << "# Binding records for TetCageBuilder\n";
    out << "# triangle row:\n";
    out << "#   vertex_index_zero_based triangle triangle_index_zero_based u v w\n";
    out << "# pca row:\n";
    out << "#   vertex_index_zero_based pca neighbor_count nearest_vertex_indices[neighbor_count] "
        << "local_x local_y local_z reference_projection_axis0[neighbor_count] "
        << "reference_projection_axis1[neighbor_count] reference_projection_axis2[neighbor_count] "
        << "fallback_triangle fallback_u fallback_v fallback_w\n";
    out << std::setprecision(17);

    for (std::size_t i = 0; i < bindings.size(); ++i)
    {
        const CageBinding& b = bindings[i];
        if (b.mode == BindingMode::Pca)
        {
            const std::size_t neighborCount = b.pca.sourceVertexIndices.size();
            out << i << " pca " << neighborCount;
            for (int index : b.pca.sourceVertexIndices)
            {
                out << ' ' << index;
            }
            out << ' ' << b.pca.localCoordinates[0] << ' ' << b.pca.localCoordinates[1] << ' ' << b.pca.localCoordinates[2];
            for (int axis = 0; axis < 3; ++axis)
            {
                const std::vector<double>& axisPattern = b.pca.referenceProjections[static_cast<std::size_t>(axis)];
                for (std::size_t j = 0; j < axisPattern.size(); ++j)
                {
                    out << ' ' << axisPattern[j];
                }
            }
            out << ' ' << b.triangle.sourceTriangleIndex << ' ' << b.triangle.u << ' ' << b.triangle.v << ' ' << b.triangle.normalOffset << '\n';
        }
        else
        {
            out << i << " triangle " << b.triangle.sourceTriangleIndex << ' '
                << b.triangle.u << ' ' << b.triangle.v << ' ' << b.triangle.normalOffset << '\n';
        }
    }

    return out.str();
}

} // namespace TetCageAPI
