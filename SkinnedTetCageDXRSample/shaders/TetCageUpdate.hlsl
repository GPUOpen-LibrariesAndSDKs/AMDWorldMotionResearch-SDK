// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

// TetCageUpdate.hlsl
//
// GPU-side animation update for the skinned tet-cage DXR sample.
// The CPU samples glTF animation curves into current/previous bone matrices.
// This compute file performs three ordered pieces of per-frame work:
//   1. Skin the shared bind-space tet-cage vertices for current/previous poses.
//   2. Classify each non-empty tet and build its TLAS instance descriptor. The
//      slider-controlled selector remains the strict te > threshold rule. An
//      optional safety selector also chooses the dynamic path for current or
//      previous tets that are inverted, non-finite, too small relative to their
//      reference volume, or too poorly shaped. A copied-surface safety audit can also
//      force both sides of an unsafe copied cage face to this direct path. The
//      slider's exact zero endpoint disables all of these selectors for a pure
//      tet-only diagnostic. A conservative CPU selector guarantees that every
//      selected BLAS is updated whenever direct mode is active.
//   3. Skin only clipped mini-mesh vertices whose classified render mode is
//      dynamic. On a loader-proven shared surface edge, overwrite the dynamic
//      side's current and previous positions with its own reference coordinate
//      evaluated by the owning tet-affine map, but only when the connected
//      neighbor's final mode is affine. The affine side already evaluates the
//      same point through its static BLAS/TLAS transform. This is a one-sided positional constraint,
//      not a blend or snap to a cage corner, and
//      dynamic/dynamic borders remain fully skinned.

struct Constants
{
    uint vertexCount;
    uint instanceCount;
    uint boneCount;
    uint microVertexCount;

    float reconstructionErrorThreshold; // Model-space te threshold.
    uint dynamicFallbackEnabled;
    uint tetQualityFallbackEnabled;
    uint skinningModel; // 0=LBS, 1=rigid DQS, 2=uniform-scale DQS.
    float minimumTetVolumeRatio;
    float minimumTetShapeRatio;
    float minimumDqRealNorm; // DQS cancellation threshold.
    uint pad2;
};

// referenceBone is the persisted cage DQS hemisphere reference. For clipped
// micro vertices it is deterministically derived once from their fixed weights
// on the CPU. Keeping it in this existing SRV avoids a second metadata binding.
struct InfluenceRange
{
    uint offset;
    uint count;
    uint referenceBone;
    uint pad0;
};
struct InfluenceItem { uint boneID; float weight; uint pad0; uint pad1; };
struct BoneMatrix { float4 c0; float4 c1; float4 c2; float4 c3; };

struct TetData
{
    uint4 vertexIndex;
    float4 invReferenceRow0; // xyz row 0 of inverse reference basis; w = signed determinant
    float4 invReferenceRow1;
    float4 invReferenceRow2;
};

struct InstanceInfo
{
    uint tetIndex;
    uint blasAddressLow;
    uint blasAddressHigh;
    uint dynamicBlasAddressLow;
    uint dynamicBlasAddressHigh;
    uint pad0;
    uint pad1;
    uint pad2;
};

struct TlasInstanceDesc
{
    float4 row0;
    float4 row1;
    float4 row2;
    uint instanceIDAndMask;
    uint hitGroupIndexAndFlags;
    uint blasAddressLow;
    uint blasAddressHigh;
};

ConstantBuffer<Constants> gConstants : register(b0);
StructuredBuffer<float3> gRestVertices : register(t0);
StructuredBuffer<InfluenceRange> gInfluenceRanges : register(t1);
StructuredBuffer<InfluenceItem> gInfluences : register(t2);
StructuredBuffer<BoneMatrix> gBoneMatrices : register(t3);
StructuredBuffer<TetData> gTets : register(t4);
StructuredBuffer<InstanceInfo> gInstanceInfos : register(t5);
StructuredBuffer<BoneMatrix> gPrevBoneMatrices : register(t6);
StructuredBuffer<float3> gMicroBindWorldVertices : register(t7);
// Low 28 bits are the owning tet; high four bits identify loader-proven shared
// source-surface border edges on faces opposite tet vertices 0..3. The bits are
// deliberately narrower than cage adjacency and exclude unmatched/exterior
// edges and unrelated coincident surfaces.
StructuredBuffer<uint> gMicroVertexTetAndFaceMask : register(t8);
// Neighbor tet across faces 0..3, or 0xffffffff at the cage exterior.
StructuredBuffer<uint4> gTetFaceNeighbors : register(t9);
StructuredBuffer<float3> gMicroRestNormals : register(t10);
StructuredBuffer<InfluenceRange> gMicroInfluenceRanges : register(t11);
StructuredBuffer<InfluenceItem> gMicroInfluences : register(t12);
// Per-tet direct reconstruction error from builder `te` records. The current
// builder defines this as the maximum per-frame area-weighted RMS distance. The
// CPU substitutes +INF for tets eligible for its copied-surface safety audit;
// the original finite `te` data remains unchanged for UI/reporting. The global
// dynamicFallbackEnabled bit suspends +INF at slider zero; the distinct negative
// adaptive marker always requires direct skinning.
StructuredBuffer<float> gTetReconstructionErrors : register(t13);
// Conservative CPU quality candidates. The shader repeats the exact quality
// test and can only select quality fallback when this candidate bit is nonzero.
StructuredBuffer<uint> gCpuTetQualityCandidates : register(t14);
// Exported clipped tangents. xyz is transformed with the exact same per-vertex
// deformation selected for the dynamic BLAS position. Source w is not
// interpolated; triangle handedness is qualified separately by tf.
StructuredBuffer<float4> gMicroRestTangents : register(t15);
// Static-BLAS local coordinates measured from affine-reference tet v0.
// Builder output uses rest geometry for this basis.
StructuredBuffer<float3> gMicroReferenceLocalVertices : register(t16);

RWStructuredBuffer<float3> gSkinnedVertices : register(u0);
RWStructuredBuffer<TlasInstanceDesc> gInstanceDescs : register(u1);
RWStructuredBuffer<float3> gPrevSkinnedVertices : register(u2);
RWStructuredBuffer<float3> gSkinnedMicroVertices : register(u4);
RWStructuredBuffer<float3> gPrevSkinnedMicroVertices : register(u5);
RWStructuredBuffer<float3> gSkinnedMicroNormals : register(u6);
RWStructuredBuffer<uint> gTetRenderModes : register(u7); // 0 = affine tet instance, 1 = dynamically skinned mini-mesh
RWStructuredBuffer<float4> gSkinnedMicroTangents : register(u8);


// BEGIN TET_CAGE_RUNTIME_DQS_MATRIX_HELPERS
// DQS uses the existing current/previous BoneMatrix SRVs.  Each rigid matrix is
// converted to a dual quaternion in the compute shader, so LBS descriptor and
// root-signature layouts remain byte-for-byte compatible.
// Matches the host RuntimeSkinningModel::DualQuaternion value.
static const uint TET_CAGE_SKINNING_MODEL_DQS = 1u;
static const uint TET_CAGE_SKINNING_MODEL_DQS_SCALE = 2u;
bool tetUsesDqs() { return gConstants.skinningModel == TET_CAGE_SKINNING_MODEL_DQS ||
    gConstants.skinningModel == TET_CAGE_SKINNING_MODEL_DQS_SCALE; }

// TET_CAGE_DQS_STRICT_RIGID_MATRIX_CHECK
// The asset builder rejects scale, shear, reflection, and non-affine bone
// transforms. Repeat the proper-rigid 3x3 check in the shader so stale or
// hand-authored assets fail closed even when CPU quality fallback is disabled.
static const float TET_CAGE_DQS_RIGIDITY_TOLERANCE = 1.0e-3f;

float4 tetDqQuatMul(float4 a, float4 b)
{
    return float4(
        a.w * b.xyz + b.w * a.xyz + cross(a.xyz, b.xyz),
        a.w * b.w - dot(a.xyz, b.xyz));
}

float4 tetDqQuatConjugate(float4 q)
{
    return float4(-q.xyz, q.w);
}

float4 tetDqRotationQuaternion(BoneMatrix m)
{
    // BoneMatrix stores affine columns.  The source loader rejects non-rigid
    // transforms for DQS assets, so this routine only extracts a unit rotation.
    const float r00 = m.c0.x; const float r01 = m.c1.x; const float r02 = m.c2.x;
    const float r10 = m.c0.y; const float r11 = m.c1.y; const float r12 = m.c2.y;
    const float r20 = m.c0.z; const float r21 = m.c1.z; const float r22 = m.c2.z;

    float4 q;
    const float trace = r00 + r11 + r22;
    if (trace > 0.0f)
    {
        const float s = sqrt(max(trace + 1.0f, 0.0f)) * 2.0f;
        q = float4((r21 - r12) / s, (r02 - r20) / s,
                   (r10 - r01) / s, 0.25f * s);
    }
    else if (r00 > r11 && r00 > r22)
    {
        const float s = sqrt(max(1.0f + r00 - r11 - r22, 0.0f)) * 2.0f;
        q = float4(0.25f * s, (r01 + r10) / s,
                   (r02 + r20) / s, (r21 - r12) / s);
    }
    else if (r11 > r22)
    {
        const float s = sqrt(max(1.0f + r11 - r00 - r22, 0.0f)) * 2.0f;
        q = float4((r01 + r10) / s, 0.25f * s,
                   (r12 + r21) / s, (r02 - r20) / s);
    }
    else
    {
        const float s = sqrt(max(1.0f + r22 - r00 - r11, 0.0f)) * 2.0f;
        q = float4((r02 + r20) / s, (r12 + r21) / s,
                   0.25f * s, (r10 - r01) / s);
    }
    const float qLen = length(q);
    return qLen > 1.0e-20f ? q / qLen : float4(0.0f, 0.0f, 0.0f, 1.0f);
}

bool tetDqFromBoneMatrix(BoneMatrix m, out float4 realQ, out float4 dualQ, out float uniformScale)
{
    realQ = 0.0f;
    dualQ = 0.0f;
    uniformScale = 1.0f;
    if (gConstants.skinningModel == TET_CAGE_SKINNING_MODEL_DQS_SCALE)
    {
        float det = dot(m.c0.xyz, cross(m.c1.xyz, m.c2.xyz));
        if (!isfinite(det) || det <= 1.0e-36f) return false;
        uniformScale = pow(det, 1.0f / 3.0f);
        m.c0.xyz /= uniformScale;
        m.c1.xyz /= uniformScale;
        m.c2.xyz /= uniformScale;
    }
    const float3 c0 = m.c0.xyz;
    const float3 c1 = m.c1.xyz;
    const float3 c2 = m.c2.xyz;
    const float determinant = dot(c0, cross(c1, c2));
    const float rotationError = max(
        max(abs(length(c0) - 1.0f), abs(length(c1) - 1.0f)),
        max(
            max(abs(length(c2) - 1.0f), abs(dot(c0, c1))),
            max(max(abs(dot(c0, c2)), abs(dot(c1, c2))),
                abs(determinant - 1.0f) / 3.0f)));
    const float affineError = max(
        max(abs(m.c0.w), abs(m.c1.w)),
        max(abs(m.c2.w), abs(m.c3.w - 1.0f)));
    const float rigidityError = max(rotationError, affineError);
    if (!all(isfinite(m.c0)) || !all(isfinite(m.c1)) ||
        !all(isfinite(m.c2)) || !all(isfinite(m.c3)) ||
        !isfinite(rigidityError) ||
        rigidityError > TET_CAGE_DQS_RIGIDITY_TOLERANCE)
    {
        return false;
    }
    realQ = tetDqRotationQuaternion(m);
    const float4 translationQ = float4(m.c3.xyz, 0.0f);
    dualQ = 0.5f * tetDqQuatMul(translationQ, realQ);
    return all(isfinite(realQ)) && all(isfinite(dualQ));
}

uint tetDqReferenceBoneCage(InfluenceRange range)
{
    return range.referenceBone < gConstants.boneCount
        ? range.referenceBone : 0u;
}

uint tetDqReferenceBoneMicro(InfluenceRange range)
{
    return range.referenceBone < gConstants.boneCount
        ? range.referenceBone : 0u;
}

BoneMatrix tetDqLoadBoneMatrix(uint boneID, bool previous)
{
    if (previous)
        return gPrevBoneMatrices[boneID];
    return gBoneMatrices[boneID];
}

bool tetDqNormalizeBlend(inout float4 realQ, inout float4 dualQ, float weightSum)
{
    const float realLength = length(realQ);
    const float relativeLength = realLength / max(abs(weightSum), 1.0e-20f);
    const float threshold = max(gConstants.minimumDqRealNorm, 1.0e-8f);
    if (!isfinite(realLength) || relativeLength < threshold)
        return false;
    realQ /= realLength;
    dualQ /= realLength;
    // Projection keeps the normalized dual quaternion rigid after interpolation.
    dualQ -= realQ * dot(realQ, dualQ);
    return all(isfinite(realQ)) && all(isfinite(dualQ));
}

bool tetDqBlendCage(InfluenceRange range, bool previous,
                    out float4 realQ, out float4 dualQ, out float uniformScale)
{
    realQ = 0.0f;
    dualQ = 0.0f;
    uniformScale = 1.0f;
    if (range.count == 0u)
    {
        // Explicit static rows use identity DQS, for points and directions.
        realQ = float4(0.0f, 0.0f, 0.0f, 1.0f);
        return true;
    }
    const uint referenceBone = tetDqReferenceBoneCage(range);
    const BoneMatrix referenceMatrix =
        tetDqLoadBoneMatrix(referenceBone, previous);
    float4 referenceReal, referenceDual;
    float referenceScale;
    if (!tetDqFromBoneMatrix(
            referenceMatrix, referenceReal, referenceDual, referenceScale))
        return false;
    float weightSum = 0.0f;
    float scaleSum = 0.0f;
    [loop] for (uint i = 0u; i < range.count; ++i)
    {
        InfluenceItem item = gInfluences[range.offset + i];
        if (!isfinite(item.weight) || item.weight < 0.0f ||
            item.boneID >= gConstants.boneCount)
            return false;
        if (item.weight == 0.0f)
            continue;
        const BoneMatrix boneMatrix =
            tetDqLoadBoneMatrix(item.boneID, previous);
        float4 r, d;
        float scale;
        if (!tetDqFromBoneMatrix(boneMatrix, r, d, scale))
            return false;
        const float signValue = dot(r, referenceReal) < 0.0f ? -1.0f : 1.0f;
        realQ += item.weight * signValue * r;
        dualQ += item.weight * signValue * d;
        weightSum += item.weight;
        scaleSum += item.weight * scale;
    }
    if (weightSum == 0.0f)
    {
        realQ = float4(0.0f, 0.0f, 0.0f, 1.0f);
        return true;
    }
    uniformScale = scaleSum / weightSum;
    return tetDqNormalizeBlend(realQ, dualQ, weightSum);
}

bool tetDqBlendMicro(InfluenceRange range, bool previous,
                     out float4 realQ, out float4 dualQ, out float uniformScale)
{
    realQ = 0.0f;
    dualQ = 0.0f;
    uniformScale = 1.0f;
    if (range.count == 0u)
    {
        // Explicit static rows use identity DQS, for points and directions.
        realQ = float4(0.0f, 0.0f, 0.0f, 1.0f);
        return true;
    }
    const uint referenceBone = tetDqReferenceBoneMicro(range);
    const BoneMatrix referenceMatrix =
        tetDqLoadBoneMatrix(referenceBone, previous);
    float4 referenceReal, referenceDual;
    float referenceScale;
    if (!tetDqFromBoneMatrix(
            referenceMatrix, referenceReal, referenceDual, referenceScale))
        return false;
    float weightSum = 0.0f;
    float scaleSum = 0.0f;
    [loop] for (uint i = 0u; i < range.count; ++i)
    {
        InfluenceItem item = gMicroInfluences[range.offset + i];
        if (!isfinite(item.weight) || item.weight < 0.0f ||
            item.boneID >= gConstants.boneCount)
            return false;
        if (item.weight == 0.0f)
            continue;
        const BoneMatrix boneMatrix =
            tetDqLoadBoneMatrix(item.boneID, previous);
        float4 r, d;
        float scale;
        if (!tetDqFromBoneMatrix(boneMatrix, r, d, scale))
            return false;
        const float signValue = dot(r, referenceReal) < 0.0f ? -1.0f : 1.0f;
        realQ += item.weight * signValue * r;
        dualQ += item.weight * signValue * d;
        weightSum += item.weight;
        scaleSum += item.weight * scale;
    }
    if (weightSum == 0.0f)
    {
        realQ = float4(0.0f, 0.0f, 0.0f, 1.0f);
        return true;
    }
    uniformScale = scaleSum / weightSum;
    return tetDqNormalizeBlend(realQ, dualQ, weightSum);
}

float3 tetDqInvalidVector()
{
    const float qnan = asfloat(0x7fc00000u);
    return float3(qnan, qnan, qnan);
}

float3 tetDqTransformPoint(float3 p, float4 realQ, float4 dualQ)
{
    const float4 rotated = tetDqQuatMul(
        tetDqQuatMul(realQ, float4(p, 0.0f)), tetDqQuatConjugate(realQ));
    const float3 translation =
        2.0f * tetDqQuatMul(dualQ, tetDqQuatConjugate(realQ)).xyz;
    return rotated.xyz + translation;
}

float3 tetDqRotateDirection(float3 v, float4 realQ)
{
    return tetDqQuatMul(
        tetDqQuatMul(realQ, float4(v, 0.0f)), tetDqQuatConjugate(realQ)).xyz;
}

float3 tetDqSkinCagePoint(float3 p, InfluenceRange range, bool previous)
{
    float4 r, d;
        float scale;
    return tetDqBlendCage(range, previous, r, d, scale)
        ? tetDqTransformPoint(p * scale, r, d) : tetDqInvalidVector();
}

float3 tetDqSkinMicroPoint(float3 p, InfluenceRange range, bool previous)
{
    float4 r, d;
        float scale;
    return tetDqBlendMicro(range, previous, r, d, scale)
        ? tetDqTransformPoint(p * scale, r, d) : tetDqInvalidVector();
}

float3 tetDqSkinMicroDirection(float3 v, InfluenceRange range)
{
    float4 r, d;
        float scale;
    if (!tetDqBlendMicro(range, false, r, d, scale))
        return tetDqInvalidVector();
    return tetDqRotateDirection(v, r);
}
// END TET_CAGE_RUNTIME_DQS_MATRIX_HELPERS

#include "../../shaders/shared/TetCageBonePoint.hlsli"
#include "../../shaders/shared/TetCageBoneMatrix.hlsli"


#include "../../shaders/shared/TetCageUpdateMath.hlsli"


float3 skinPointCurrent(float3 rest, InfluenceRange range)
{
    // TET_CAGE_RUNTIME_DQS_DISPATCH
    if (tetUsesDqs())
        return tetDqSkinCagePoint(rest, range, false);

    float3 skinned = 0.0;
    float usedWeight = 0.0;
    for (uint i = 0; i < range.count; ++i)
    {
        const InfluenceItem inf = gInfluences[range.offset + i];
        if (inf.weight <= 0.0 || inf.boneID >= gConstants.boneCount) continue;
        skinned += transformPoint(gBoneMatrices[inf.boneID], rest) * inf.weight;
        usedWeight += inf.weight;
    }
    return (usedWeight > 1.0e-20) ? (skinned / usedWeight) : rest;
}

float3 skinPointPrevious(float3 rest, InfluenceRange range)
{
    // TET_CAGE_RUNTIME_DQS_DISPATCH
    if (tetUsesDqs())
        return tetDqSkinCagePoint(rest, range, true);

    float3 skinned = 0.0;
    float usedWeight = 0.0;
    for (uint i = 0; i < range.count; ++i)
    {
        const InfluenceItem inf = gInfluences[range.offset + i];
        if (inf.weight <= 0.0 || inf.boneID >= gConstants.boneCount) continue;
        skinned += transformPoint(gPrevBoneMatrices[inf.boneID], rest) * inf.weight;
        usedWeight += inf.weight;
    }
    return (usedWeight > 1.0e-20) ? (skinned / usedWeight) : rest;
}

float3 skinMicroPointCurrent(float3 rest, InfluenceRange range)
{
    // TET_CAGE_RUNTIME_DQS_DISPATCH
    if (tetUsesDqs())
        return tetDqSkinMicroPoint(rest, range, false);

    float3 skinned = 0.0;
    float usedWeight = 0.0;
    for (uint i = 0; i < range.count; ++i)
    {
        const InfluenceItem inf = gMicroInfluences[range.offset + i];
        if (inf.weight <= 0.0 || inf.boneID >= gConstants.boneCount) continue;
        skinned += transformPoint(gBoneMatrices[inf.boneID], rest) * inf.weight;
        usedWeight += inf.weight;
    }
    return (usedWeight > 1.0e-20) ? (skinned / usedWeight) : rest;
}

float3 skinMicroPointPrevious(float3 rest, InfluenceRange range)
{
    // TET_CAGE_RUNTIME_DQS_DISPATCH
    if (tetUsesDqs())
        return tetDqSkinMicroPoint(rest, range, true);

    float3 skinned = 0.0;
    float usedWeight = 0.0;
    for (uint i = 0; i < range.count; ++i)
    {
        const InfluenceItem inf = gMicroInfluences[range.offset + i];
        if (inf.weight <= 0.0 || inf.boneID >= gConstants.boneCount) continue;
        skinned += transformPoint(gPrevBoneMatrices[inf.boneID], rest) * inf.weight;
        usedWeight += inf.weight;
    }
    return (usedWeight > 1.0e-20) ? (skinned / usedWeight) : rest;
}

float3 skinMicroNormalCurrent(float3 normal, InfluenceRange range)
{
    // TET_CAGE_RUNTIME_DQS_DISPATCH
    if (tetUsesDqs())
        return tetDqSkinMicroDirection(normal, range);

    float3 n = 0.0;
    float usedWeight = 0.0;
    for (uint i = 0; i < range.count; ++i)
    {
        const InfluenceItem inf = gMicroInfluences[range.offset + i];
        if (inf.weight <= 0.0 || inf.boneID >= gConstants.boneCount) continue;
        n += transformNormalUpper3x3(gBoneMatrices[inf.boneID], normal) * inf.weight;
        usedWeight += inf.weight;
    }
    return normalizeSafe((usedWeight > 1.0e-20) ? (n / usedWeight) : normal, float3(0.0, 1.0, 0.0));
}

float3 skinMicroDirectionCurrent(float3 direction, InfluenceRange range)
{
    // TET_CAGE_RUNTIME_DQS_DISPATCH
    if (tetUsesDqs())
        return tetDqSkinMicroDirection(direction, range);

    float3 transformed = 0.0;
    float usedWeight = 0.0;
    for (uint i = 0; i < range.count; ++i)
    {
        const InfluenceItem inf = gMicroInfluences[range.offset + i];
        if (inf.weight <= 0.0 || inf.boneID >= gConstants.boneCount) continue;
        transformed += transformNormalUpper3x3(
            gBoneMatrices[inf.boneID], direction) * inf.weight;
        usedWeight += inf.weight;
    }
    transformed = usedWeight > 1.0e-20
        ? transformed / usedWeight
        : direction;
    return normalizeSafe(transformed, float3(1.0, 0.0, 0.0));
}


float3 tetBarycentric123(TetData tet, float3 referenceLocal)
{
    // referenceLocal is pReference - v0Reference. The CPU stores the inverse
    // reference basis as
    // three row vectors in TetData.  Multiplying a column vector by that matrix
    // must therefore use row dot-products.  BuildInstanceDescsCS below also
    // forms column vectors from the same rows, but only for the different
    // operation A * inverse(M).  Keeping these two cases separate avoids the
    // common row/column transposition bug that would snap dynamic border
    // vertices to the wrong affine location.
    const float3 invRow0 = tet.invReferenceRow0.xyz;
    const float3 invRow1 = tet.invReferenceRow1.xyz;
    const float3 invRow2 = tet.invReferenceRow2.xyz;
    return float3(
        dot(invRow0, referenceLocal),
        dot(invRow1, referenceLocal),
        dot(invRow2, referenceLocal));
}

float3 applyTetAffine(TetData tet, float3 a0, float3 c0, float3 c1, float3 c2, float3 referenceLocal)
{
    const float3 b123 = tetBarycentric123(tet, referenceLocal);
    return a0 + c0 * b123.x + c1 * b123.y + c2 * b123.z;
}

float3 applyTetAffineDirection(
    TetData tet,
    float3 c0,
    float3 c1,
    float3 c2,
    float3 restDirection)
{
    const float3 coordinates = tetBarycentric123(tet, restDirection);
    return normalizeSafe(
        c0 * coordinates.x + c1 * coordinates.y + c2 * coordinates.z,
        float3(1.0, 0.0, 0.0));
}

float3 applyTetAffineNormal(
    TetData tet,
    float3 c0,
    float3 c1,
    float3 c2,
    float3 restNormal)
{
    // L = animatedBasis * inverse(referenceBasis). Build its columns from the
    // stored inverse-reference rows, then apply inverse-transpose via cofactors.
    const float3 column0 =
        c0 * tet.invReferenceRow0.x +
        c1 * tet.invReferenceRow1.x +
        c2 * tet.invReferenceRow2.x;
    const float3 column1 =
        c0 * tet.invReferenceRow0.y +
        c1 * tet.invReferenceRow1.y +
        c2 * tet.invReferenceRow2.y;
    const float3 column2 =
        c0 * tet.invReferenceRow0.z +
        c1 * tet.invReferenceRow1.z +
        c2 * tet.invReferenceRow2.z;
    const float determinant = dot(column0, cross(column1, column2));
    if (abs(determinant) <= 1.0e-20)
        return normalizeSafe(restNormal, float3(0.0, 1.0, 0.0));

    float3 transformed =
        cross(column1, column2) * restNormal.x +
        cross(column2, column0) * restNormal.y +
        cross(column0, column1) * restNormal.z;
    // Cofactors contain det(L); correct orientation for an inverted affine map.
    if (determinant < 0.0) transformed = -transformed;
    return normalizeSafe(transformed, float3(0.0, 1.0, 0.0));
}

static const uint InvalidTetIndex = 0xffffffffu;
static const uint PackedTetIndexMask = 0x0fffffffu;


bool poseRequiresTetQualityFallback(
    TetData tet,
    float3 v0,
    float3 v1,
    float3 v2,
    float3 v3)
{
    if (!finiteFloat3(v0) || !finiteFloat3(v1) ||
        !finiteFloat3(v2) || !finiteFloat3(v3))
    {
        return true;
    }

    const float referenceDeterminant = tet.invReferenceRow0.w;
    if (!isfinite(referenceDeterminant) || abs(referenceDeterminant) <= 1.0e-30)
        return true;

    const float animatedDeterminant = determinantFromColumns(v1 - v0, v2 - v0, v3 - v0);
    if (!isfinite(animatedDeterminant) ||
        animatedDeterminant * referenceDeterminant <= 0.0)
    {
        return true;
    }

    const float volumeRatio = abs(animatedDeterminant) / abs(referenceDeterminant);
    if (!isfinite(volumeRatio) ||
        volumeRatio <= gConstants.minimumTetVolumeRatio)
    {
        return true;
    }

    const float shapeRatio = minimumTetAltitudeOverMaximumEdge(v0, v1, v2, v3);
    return !isfinite(shapeRatio) ||
        shapeRatio <= gConstants.minimumTetShapeRatio;
}

bool qualityFallbackForTet(uint tetIndex, TetData tet)
{
    if (gConstants.tetQualityFallbackEnabled == 0u ||
        gCpuTetQualityCandidates[tetIndex] == 0u)
    {
        return false;
    }

    const float3 c0 = gSkinnedVertices[tet.vertexIndex.x];
    const float3 c1 = gSkinnedVertices[tet.vertexIndex.y];
    const float3 c2 = gSkinnedVertices[tet.vertexIndex.z];
    const float3 c3 = gSkinnedVertices[tet.vertexIndex.w];
    const float3 p0 = gPrevSkinnedVertices[tet.vertexIndex.x];
    const float3 p1 = gPrevSkinnedVertices[tet.vertexIndex.y];
    const float3 p2 = gPrevSkinnedVertices[tet.vertexIndex.z];
    const float3 p3 = gPrevSkinnedVertices[tet.vertexIndex.w];

    return poseRequiresTetQualityFallback(tet, c0, c1, c2, c3) ||
        poseRequiresTetQualityFallback(tet, p0, p1, p2, p3);
}

bool classifyDynamicMiniMesh(uint tetIndex, TetData tet)
{
    // The host allocates/updates the dynamic BLAS for every adaptive-required
    // mini-mesh. Negative private error markers bypass optional slider gating.
    if (gTetReconstructionErrors[tetIndex] < 0.0f)
        return true;
    if (gConstants.dynamicFallbackEnabled == 0u)
        return false;

    const bool errorFallback =
        gTetReconstructionErrors[tetIndex] > gConstants.reconstructionErrorThreshold;
    return errorFallback || qualityFallbackForTet(tetIndex, tet);
}

bool usesDynamicMiniMesh(uint tetIndex)
{
    return gTetRenderModes[tetIndex] != 0u;
}

bool hasAffineNeighborAcrossMarkedFace(uint tetIndex, uint sharedFaceMask)
{
    // One vertex can lie on an edge/corner incident to several marked faces.
    // Any actually connected affine neighbor must win so that the direct copy
    // reaches every affine continuation. A zero mask or exterior face cannot
    // trigger a snap.
    const uint4 neighbors = gTetFaceNeighbors[tetIndex];
    [unroll]
    for (uint face = 0u; face < 4u; ++face)
    {
        if ((sharedFaceMask & (1u << face)) == 0u) continue;
        const uint neighborTet = neighbors[face];
        if (neighborTet == InvalidTetIndex) continue;
        if (!usesDynamicMiniMesh(neighborTet)) return true;
    }
    return false;
}

[numthreads(128, 1, 1)]
void SkinCageCS(uint3 dispatchThreadID : SV_DispatchThreadID)
{
    const uint vertexID = dispatchThreadID.x;
    if (vertexID >= gConstants.vertexCount) return;
    const float3 rest = gRestVertices[vertexID];
    const InfluenceRange range = gInfluenceRanges[vertexID];
    gSkinnedVertices[vertexID] = skinPointCurrent(rest, range);
    gPrevSkinnedVertices[vertexID] = skinPointPrevious(rest, range);
}

[numthreads(128, 1, 1)]
void SkinMicroMeshesCS(uint3 dispatchThreadID : SV_DispatchThreadID)
{
    const uint vid = dispatchThreadID.x;
    if (vid >= gConstants.microVertexCount) return;

    const uint packedTetAndFaceMask = gMicroVertexTetAndFaceMask[vid];
    const uint tetIndex = packedTetAndFaceMask & PackedTetIndexMask;

    // Affine tets use the static reference-pose BLAS. Their closest-hit motion is
    // reconstructed by solving the current DXR world-space hit against the
    // current skinned cage tet and reusing that 4D coordinate in the previous
    // cage pose, so these dynamic scratch values are never referenced. Avoid
    // all mini-mesh influence, position, and normal work for such vertices.
    if (!usesDynamicMiniMesh(tetIndex)) return;

    const uint sharedFaceMask = packedTetAndFaceMask >> 28u;
    const TetData tet = gTets[tetIndex];
    const float3 bindWorld = gMicroBindWorldVertices[vid];
    const float3 referenceLocal = gMicroReferenceLocalVertices[vid];
    const InfluenceRange range = gMicroInfluenceRanges[vid];
    const float3 restNormal = gMicroRestNormals[vid];
    const float4 restTangent = gMicroRestTangents[vid];

    const float3 a0 = gSkinnedVertices[tet.vertexIndex.x];
    const float3 a1 = gSkinnedVertices[tet.vertexIndex.y];
    const float3 a2 = gSkinnedVertices[tet.vertexIndex.z];
    const float3 a3 = gSkinnedVertices[tet.vertexIndex.w];
    const float3 p0 = gPrevSkinnedVertices[tet.vertexIndex.x];
    const float3 p1 = gPrevSkinnedVertices[tet.vertexIndex.y];
    const float3 p2 = gPrevSkinnedVertices[tet.vertexIndex.z];
    const float3 p3 = gPrevSkinnedVertices[tet.vertexIndex.w];

    float3 cur = skinMicroPointCurrent(bindWorld, range);
    float3 prv = skinMicroPointPrevious(bindWorld, range);
    float3 currentNormal = skinMicroNormalCurrent(restNormal, range);
    float3 currentTangent = skinMicroDirectionCurrent(restTangent.xyz, range);

    // The CPU preclassifies only actual cross-tet continuation edges, using
    // classification-only geometric welding, source-triangle identity,
    // reciprocal cage-face adjacency, and positive projected segment overlap.
    // Use the final gTetRenderModes written before this dispatch. Keep
    // dynamic/dynamic interfaces fully skinned. Snap only the dynamic side of
    // an interface whose neighbor uses the affine static-BLAS path.
    const bool snappedToAffine =
        hasAffineNeighborAcrossMarkedFace(tetIndex, sharedFaceMask);
    if (snappedToAffine)
    {
        // referenceLocal is this fragment vertex's reference-space position
        // relative to reference tet v0. applyTetAffine recovers b1..b3 with the
        // inverse reference basis and evaluates that same point in the current
        // or previous cage tet. The affine neighbor transforms its static-BLAS
        // copy by the identical map, so these writes close the mixed border
        // exactly. Do not average cur/prv with the direct LBS/DQS result.
        const float3 currentEdge0 = a1 - a0;
        const float3 currentEdge1 = a2 - a0;
        const float3 currentEdge2 = a3 - a0;
        cur = applyTetAffine(
            tet, a0, currentEdge0, currentEdge1, currentEdge2, referenceLocal);
        prv = applyTetAffine(
            tet, p0, p1 - p0, p2 - p0, p3 - p0, referenceLocal);
        currentNormal = applyTetAffineNormal(
            tet, currentEdge0, currentEdge1, currentEdge2, restNormal);
        currentTangent = applyTetAffineDirection(
            tet, currentEdge0, currentEdge1, currentEdge2, restTangent.xyz);
    }

    // Match glTF's current-pose tangent preparation at the vertex as well as
    // the second interpolation/world-space Gram-Schmidt step in closest-hit.
    currentTangent -= currentNormal * dot(currentNormal, currentTangent);
    const float3 tangentHelper = abs(currentNormal.y) < 0.9
        ? float3(0.0, 1.0, 0.0)
        : float3(1.0, 0.0, 0.0);
    const float3 tangentFallback = normalizeSafe(
        cross(tangentHelper, currentNormal),
        float3(1.0, 0.0, 0.0));
    currentTangent = normalizeSafe(currentTangent, tangentFallback);

    gSkinnedMicroVertices[vid] = cur;
    gPrevSkinnedMicroVertices[vid] = prv;
    gSkinnedMicroNormals[vid] = currentNormal;
    // w is a per-vertex deformation-mode flag, not handedness: if any corner
    // of a triangle was snapped, closest-hit rebuilds one geometric current-pose
    // UV frame for the whole triangle. This handles partial snapping and
    // negative affine determinants without interpolating/voting tangent signs.
    gSkinnedMicroTangents[vid] = float4(
        currentTangent,
        snappedToAffine ? 1.0 : 0.0);
}

[numthreads(128, 1, 1)]
void BuildInstanceDescsCS(uint3 dispatchThreadID : SV_DispatchThreadID)
{
    const uint instanceID = dispatchThreadID.x;
    if (instanceID >= gConstants.instanceCount) return;

    const InstanceInfo info = gInstanceInfos[instanceID];
    const TetData tet = gTets[info.tetIndex];
    // The slider remains a pure te threshold. The optional quality safety path
    // is evaluated independently from the current and previous skinned cage
    // poses. Host setup guarantees a dynamic address for mandatory adaptive
    // markers; dynamicFallbackEnabled gates only optional selectors;
    // the CPU candidate gate guarantees that every quality-selected BLAS is in
    // the selective CPU update set.
    const bool dynamicMesh = classifyDynamicMiniMesh(info.tetIndex, tet);
    gTetRenderModes[info.tetIndex] = dynamicMesh ? 1u : 0u;

    TlasInstanceDesc desc;

    if (dynamicMesh)
    {
        desc.row0 = float4(1.0, 0.0, 0.0, 0.0);
        desc.row1 = float4(0.0, 1.0, 0.0, 0.0);
        desc.row2 = float4(0.0, 0.0, 1.0, 0.0);
        desc.instanceIDAndMask = packInstanceIDAndMask(info.tetIndex, 0xffu);
        // No FORCE_OPAQUE: MaterialAnyHit must run to reject back faces of
        // single-sided GLB materials for primary and shadow visibility. Flags
        // 0x3 explicitly disable fixed-function triangle culling (bit 0) and
        // declare the builder's preserved glTF counter-clockwise BLAS winding
        // (bit 1); neither changes with TLAS transform parity.
        desc.hitGroupIndexAndFlags = packHitGroupAndFlags(0u, 0x3u);
        desc.blasAddressLow = info.dynamicBlasAddressLow;
        desc.blasAddressHigh = info.dynamicBlasAddressHigh;
        gInstanceDescs[instanceID] = desc;
        return;
    }

    const float3 a0 = gSkinnedVertices[tet.vertexIndex.x];
    const float3 a1 = gSkinnedVertices[tet.vertexIndex.y];
    const float3 a2 = gSkinnedVertices[tet.vertexIndex.z];
    const float3 a3 = gSkinnedVertices[tet.vertexIndex.w];

    const float3 c0 = a1 - a0;
    const float3 c1 = a2 - a0;
    const float3 c2 = a3 - a0;
    const float detA = determinantFromColumns(c0, c1, c2);
    const float referenceDetAbs = max(abs(tet.invReferenceRow0.w), 1.0e-30);
    const bool usable = abs(detA) > referenceDetAbs * 1.0e-10;

    const float3 invCol0 = float3(tet.invReferenceRow0.x, tet.invReferenceRow1.x, tet.invReferenceRow2.x);
    const float3 invCol1 = float3(tet.invReferenceRow0.y, tet.invReferenceRow1.y, tet.invReferenceRow2.y);
    const float3 invCol2 = float3(tet.invReferenceRow0.z, tet.invReferenceRow1.z, tet.invReferenceRow2.z);
    const float3 row0 = float3(c0.x, c1.x, c2.x);
    const float3 row1 = float3(c0.y, c1.y, c2.y);
    const float3 row2 = float3(c0.z, c1.z, c2.z);

    desc.row0 = float4(dot(row0, invCol0), dot(row0, invCol1), dot(row0, invCol2), a0.x);
    desc.row1 = float4(dot(row1, invCol0), dot(row1, invCol1), dot(row1, invCol2), a0.y);
    desc.row2 = float4(dot(row2, invCol0), dot(row2, invCol1), dot(row2, invCol2), a0.z);
    desc.instanceIDAndMask = packInstanceIDAndMask(info.tetIndex, usable ? 0xffu : 0x00u);
    desc.hitGroupIndexAndFlags = packHitGroupAndFlags(0u, 0x3u);
    desc.blasAddressLow = info.blasAddressLow;
    desc.blasAddressHigh = info.blasAddressHigh;
    gInstanceDescs[instanceID] = desc;
}
