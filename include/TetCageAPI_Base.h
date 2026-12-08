// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib

#pragma once

// Portable shared records, math, geometry, clipping, threading and numerical foundations.
// Include TetCageAPI.h so feature selection and dependency ordering are shared.
#if !defined(TETCAGEAPI_INTERNAL_INCLUDE_ACTIVE)
#error "Include TetCageAPI.h instead of this companion header"
#endif

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <map>
#include <mutex>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <thread>
#include <type_traits>
#include <unordered_map>
#include <utility>
#include <vector>

// Shared portable numerical acceptance and constrained-residual foundations.
// The comparison harness reuses these helpers through TetCageAPI.h; their
// namespace is implementation detail, not an additional public API.
// Shared fold-first ordering used by the SkeletonAdaptive API and the
// TetGICage reference builder. Geometry, bindings, and pose evaluation remain
// builder-owned; this small core defines the common acceptance contract.
#include <functional>
namespace TetCageFoldRepairCore
{
struct Score
{
    std::size_t foldedTets = 0;
    double secondary = 0.0; // reconstruction error or binding drift
};

inline bool better(Score candidate, Score incumbent)
{
    return candidate.foldedTets < incumbent.foldedTets ||
        (candidate.foldedTets == incumbent.foldedTets && candidate.secondary < incumbent.secondary);
}

inline bool foldCountWorse(std::size_t candidate, std::size_t incumbent)
{
    return candidate > incumbent;
}
}

// Constrained residual solve in the final allowed support.

namespace TetCageFoldRepairCore { namespace ConstrainedResidual {
using Point = std::array<double,3>;
using Tet = std::array<std::uint32_t,4>;
inline Point add(Point a,const Point& b) { for(int k=0;k<3;++k)a[k]+=b[k];return a; }
inline Point sub(Point a,const Point& b) { for(int k=0;k<3;++k)a[k]-=b[k];return a; }
inline Point mul(Point a,double s) { for(double& x:a)x*=s;return a; }
inline double dot(const Point& a,const Point& b) { return a[0]*b[0]+a[1]*b[1]+a[2]*b[2]; }
inline Point cross(const Point& a,const Point& b) { return {a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]}; }

// Support is fixed before optimization. Each variable names one allowed bone
// in one row, so the solve cannot exceed capacity or introduce a forbidden bone.
struct Problem {
    std::vector<Point> rest;
    std::vector<Tet> tets;
    std::vector<std::size_t> offsets;
    std::vector<double> weights;
    std::vector<Point> transformed; // pose-major, then flat binding variable
    std::size_t poses=0;
};
struct Options {
    int iterations=128;
    double margin=0.01;
    double displacementWeight=0.001;
    std::function<void()> checkpoint;
};
struct Evaluation {
    double loss=0,drift=0,minimumRatio=std::numeric_limits<double>::infinity();
    std::size_t folds=0,pairs=0;
    std::vector<double> weights,gradient;
};
struct Result {
    std::vector<double> weights;
    std::size_t before=0,after=0;
    int iterations=0,evaluations=0;
    double minimumRatio=0,displacement=0;
};
inline std::vector<Point> pose(const Problem& p,const std::vector<double>& w) {
    const std::size_t nv=p.rest.size(),nw=w.size();
    std::vector<Point> out(nv*p.poses,Point{});
    for(std::size_t f=0;f<p.poses;++f)for(std::size_t v=0;v<nv;++v) {
        if(p.offsets[v]==p.offsets[v+1])out[f*nv+v]=p.rest[v];
        for(std::size_t i=p.offsets[v];i<p.offsets[v+1];++i)
            out[f*nv+v]=add(out[f*nv+v],mul(p.transformed[f*nw+i],w[i]));
    }
    return out;
}
// The optimization, simplex Jacobian and line search are shared. A skinning
// model supplies actual posed points and the transpose of its weight Jacobian.
struct LinearSkinning {
    void validate(const Problem& p) const {
        if((p.weights.size() && p.poses>std::numeric_limits<std::size_t>::max()/p.weights.size()) ||
            p.transformed.size()!=p.poses*p.weights.size())
            throw std::runtime_error("Invalid constrained residual repair dimensions");
        for(const auto& point:p.transformed)for(double x:point)if(!std::isfinite(x))
            throw std::runtime_error("Invalid constrained residual posed point");
    }
    bool pose(const Problem& p,const std::vector<double>& weights,std::vector<Point>& points) const {
        points=ConstrainedResidual::pose(p,weights);return true;
    }
    bool accumulateRow(const Problem& p,const std::vector<double>&,std::size_t v,
        const std::vector<Point>& upstream,std::vector<double>& gradient) const {
        for(std::size_t i=p.offsets[v];i<p.offsets[v+1];++i)
            for(std::size_t f=0;f<p.poses;++f)
                gradient[i]+=dot(upstream[f*p.rest.size()+v],p.transformed[f*p.weights.size()+i]);
        return true;
    }
};
template<class Skinning>
inline Evaluation evaluate(const Problem& p,const Options& o,const std::vector<double>& u,
    const std::vector<Point>& baseline,const std::vector<double>& determinants,double scale,Skinning& skinning) {
    Evaluation e;
    const std::size_t nv=p.rest.size(),nw=u.size();
    e.weights.resize(nw);e.gradient.assign(nw,0);
    std::vector<double> sums(nv);
    for(std::size_t v=0;v<nv;++v) {
        for(std::size_t i=p.offsets[v];i<p.offsets[v+1];++i)sums[v]+=u[i];
        if(p.offsets[v]==p.offsets[v+1]) { sums[v]=1;continue; }
        if(!(sums[v]>1e-12)) { e.loss=std::numeric_limits<double>::infinity();return e; }
        for(std::size_t i=p.offsets[v];i<p.offsets[v+1];++i)e.weights[i]=u[i]/sums[v];
    }
    std::vector<Point> points;
    if(!skinning.pose(p,e.weights,points)) { e.loss=std::numeric_limits<double>::infinity();return e; }
    std::vector<Point> gradients(points.size(),Point{});
    std::vector<unsigned char> folded(p.tets.size(),0);
    for(std::size_t f=0;f<p.poses;++f) for(std::size_t ti=0;ti<p.tets.size();++ti) {
        const auto& t=p.tets[ti];
        const auto a=sub(points[f*nv+t[1]],points[f*nv+t[0]]);
        const auto b=sub(points[f*nv+t[2]],points[f*nv+t[0]]);
        const auto c=sub(points[f*nv+t[3]],points[f*nv+t[0]]);
        const double ratio=dot(a,cross(b,c))/determinants[ti];
        e.minimumRatio=std::min(e.minimumRatio,ratio);
        if(ratio<=0) { folded[ti]=1;++e.pairs; }
        if(ratio>=o.margin)continue;
        const double h=o.margin-ratio,k=-2*h/determinants[ti];
        e.loss+=h*h;
        const Point g1=mul(cross(b,c),k),g2=mul(cross(c,a),k),g3=mul(cross(a,b),k);
        gradients[f*nv+t[0]]=sub(gradients[f*nv+t[0]],add(add(g1,g2),g3));
        gradients[f*nv+t[1]]=add(gradients[f*nv+t[1]],g1);
        gradients[f*nv+t[2]]=add(gradients[f*nv+t[2]],g2);
        gradients[f*nv+t[3]]=add(gradients[f*nv+t[3]],g3);
    }
    e.folds=std::accumulate(folded.begin(),folded.end(),std::size_t{});
    for(std::size_t k=0;k<points.size();++k) {
        const Point delta=mul(sub(points[k],baseline[k]),1/scale);
        e.drift+=dot(delta,delta);
        e.loss+=o.displacementWeight*dot(delta,delta);
        gradients[k]=add(gradients[k],mul(delta,2*o.displacementWeight/scale));
    }
    for(std::size_t v=0;v<nv;++v) {
        if(!skinning.accumulateRow(p,e.weights,v,gradients,e.gradient))
        { e.loss=std::numeric_limits<double>::infinity();return e; }
        double weighted=0;
        for(std::size_t i=p.offsets[v];i<p.offsets[v+1];++i) {
            weighted+=e.gradient[i]*e.weights[i];
        }
        for(std::size_t i=p.offsets[v];i<p.offsets[v+1];++i)
            e.gradient[i]=(e.gradient[i]-weighted)/sums[v];
    }
    return e;
}
inline Evaluation evaluate(const Problem& p,const Options& o,const std::vector<double>& u,
    const std::vector<Point>& baseline,const std::vector<double>& determinants,double scale) {
    LinearSkinning skinning;return evaluate(p,o,u,baseline,determinants,scale,skinning);
}
inline double inner(const std::vector<double>& a,const std::vector<double>& b) {
    double d=0;for(std::size_t i=0;i<a.size();++i)d+=a[i]*b[i];return d;
}
template<class Skinning>
inline Result solve(const Problem& p,const Options& o,Skinning& skinning) {
    Result result;result.weights=p.weights;
    if(o.iterations<0 || !std::isfinite(o.margin) || o.margin<=0 || o.margin>1 ||
        !std::isfinite(o.displacementWeight) || o.displacementWeight<0)
        throw std::runtime_error("Invalid constrained residual repair options");
    if(p.offsets.size()!=p.rest.size()+1 || p.offsets.empty() || p.offsets.front()!=0 ||
        p.offsets.back()!=p.weights.size() || !std::is_sorted(p.offsets.begin(),p.offsets.end()) ||
        (p.rest.size() && p.poses>std::numeric_limits<std::size_t>::max()/p.rest.size()))
        throw std::runtime_error("Invalid constrained residual repair dimensions");
    for(double w:p.weights)if(!std::isfinite(w)||w<0)
        throw std::runtime_error("Invalid constrained residual binding weight");
    for(const auto& point:p.rest)for(double x:point)if(!std::isfinite(x))
        throw std::runtime_error("Invalid constrained residual rest point");
    skinning.validate(p);
    for(const auto& tet:p.tets)for(auto v:tet)if(v>=p.rest.size())
        throw std::runtime_error("Invalid constrained residual tet index");
    if(p.rest.empty()||p.poses==0||p.weights.empty()||o.iterations<=0)return result;
    std::vector<Point> baseline;
    if(!skinning.pose(p,p.weights,baseline))
        throw std::runtime_error("Invalid constrained residual entry skinning");
    Point lo=p.rest[0],hi=lo;
    for(const auto& v:p.rest)for(int k=0;k<3;++k) { lo[k]=std::min(lo[k],v[k]);hi[k]=std::max(hi[k],v[k]); }
    double scale=std::max({hi[0]-lo[0],hi[1]-lo[1],hi[2]-lo[2],1e-10});
    std::vector<double> determinants;
    for(const auto& t:p.tets)determinants.push_back(dot(sub(p.rest[t[1]],p.rest[t[0]]),cross(sub(p.rest[t[2]],p.rest[t[0]]),sub(p.rest[t[3]],p.rest[t[0]]))));
    for(double d:determinants)if(!std::isfinite(d)||std::abs(d)<1e-300)
        throw std::runtime_error("Degenerate constrained residual rest tet");
    auto u=p.weights;
    auto state=evaluate(p,o,u,baseline,determinants,scale,skinning);++result.evaluations;
    result.before=result.after=state.folds;result.minimumRatio=state.minimumRatio;
    double bestDrift=state.drift;
    std::vector<std::vector<double>> ss,ys;
    std::vector<double> rho;
    const double stoppingMargin=0.5*o.margin;
    for(int it=0;it<o.iterations && (result.after>0 || result.minimumRatio<stoppingMargin);++it) {
        if(o.checkpoint)o.checkpoint();
        std::vector<double> direction=state.gradient,alpha(ss.size());
        // Limited-memory inverse Hessian, with projected bound handling.
        for(std::size_t k=ss.size();k-->0;) {
            alpha[k]=rho[k]*inner(ss[k],direction);
            for(std::size_t i=0;i<u.size();++i)direction[i]-=alpha[k]*ys[k][i];
        }
        double h=1;
        if(!ss.empty())h=inner(ss.back(),ys.back())/inner(ys.back(),ys.back());
        for(double& x:direction)x*=h;
        for(std::size_t k=0;k<ss.size();++k) {
            const double beta=rho[k]*inner(ys[k],direction);
            for(std::size_t i=0;i<u.size();++i)direction[i]+=ss[k][i]*(alpha[k]-beta);
        }
        for(std::size_t i=0;i<u.size();++i) {
            direction[i]=-direction[i];
            if((u[i]<=0&&direction[i]<0)||(u[i]>=1&&direction[i]>0))direction[i]=0;
        }
        if(!(inner(direction,state.gradient)<-1e-25)) {
            ss.clear();ys.clear();rho.clear();
            for(std::size_t i=0;i<u.size();++i)direction[i]=(u[i]<=0&&state.gradient[i]>0)?0:-state.gradient[i];
        }
        Evaluation candidate;
        std::vector<double> next(u.size());
        bool accepted=false;
        double step=1;
        for(int trial=0;trial<40;++trial,step*=.5) {
            double slope=0;
            for(std::size_t i=0;i<u.size();++i) { next[i]=std::clamp(u[i]+step*direction[i],0.0,1.0);slope+=state.gradient[i]*(next[i]-u[i]); }
            candidate=evaluate(p,o,next,baseline,determinants,scale,skinning);++result.evaluations;
            if(std::isfinite(candidate.loss)&&slope<0&&candidate.loss<=state.loss+1e-4*slope) { accepted=true;break; }
        }
        if(!accepted)break;
        ++result.iterations;
        std::vector<double> ds(u.size()),dy(u.size());
        for(std::size_t i=0;i<u.size();++i) { ds[i]=next[i]-u[i];dy[i]=candidate.gradient[i]-state.gradient[i]; }
        const double sy=inner(ds,dy);
        if(sy>1e-15*std::sqrt(inner(ds,ds)*inner(dy,dy))) {
            if(ss.size()==12) { ss.erase(ss.begin());ys.erase(ys.begin());rho.erase(rho.begin()); }
            ss.push_back(std::move(ds));ys.push_back(std::move(dy));rho.push_back(1/sy);
        }
        u=std::move(next);state=std::move(candidate);
        // Keep an exportable best state even if continuation later regresses.
        const bool strengthenZero = state.folds==0 && result.after==0 &&
            result.minimumRatio<stoppingMargin && state.minimumRatio>result.minimumRatio;
        if(state.folds<result.after || strengthenZero || (state.folds==result.after &&
            state.drift<bestDrift && (result.after!=0 || state.minimumRatio>=std::min(stoppingMargin,result.minimumRatio)))) {
            result.weights=state.weights;result.after=state.folds;bestDrift=state.drift;
            result.minimumRatio=state.minimumRatio;result.displacement=std::sqrt(state.drift/(3*baseline.size()));
        }
    }
    return result;
}
inline Result solve(const Problem& p,const Options& o=Options{}) {
    LinearSkinning skinning;return solve(p,o,skinning);
}
}

} // namespace TetCageFoldRepairCore

// The persisted DQS asset contract is platform-neutral.  Keep it available to
// CPU-only skinned consumers even though the optional optimizer backend below
// remains guarded by D3D12_GPU_SUPPORT.
namespace tet_cage_dqs {

struct Vec3d {
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline Vec3d operator+(const Vec3d& a, const Vec3d& b) noexcept {
    return {a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Vec3d operator-(const Vec3d& a, const Vec3d& b) noexcept {
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Vec3d operator*(const Vec3d& a, double s) noexcept {
    return {a.x * s, a.y * s, a.z * s};
}

inline Vec3d operator/(const Vec3d& a, double s) {
    if (s == 0.0) {
        throw std::invalid_argument("Vec3d division by zero");
    }
    return {a.x / s, a.y / s, a.z / s};
}

inline double dot(const Vec3d& a, const Vec3d& b) noexcept {
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

inline Vec3d cross(const Vec3d& a, const Vec3d& b) noexcept {
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    };
}

inline double lengthSquared(const Vec3d& v) noexcept {
    return dot(v, v);
}

inline double length(const Vec3d& v) noexcept {
    return std::sqrt(lengthSquared(v));
}

struct Quatd {
    double w = 1.0;
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;
};

inline Quatd operator+(const Quatd& a, const Quatd& b) noexcept {
    return {a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z};
}

inline Quatd operator-(const Quatd& a, const Quatd& b) noexcept {
    return {a.w - b.w, a.x - b.x, a.y - b.y, a.z - b.z};
}

inline Quatd operator-(const Quatd& q) noexcept {
    return {-q.w, -q.x, -q.y, -q.z};
}

inline Quatd operator*(const Quatd& q, double s) noexcept {
    return {q.w * s, q.x * s, q.y * s, q.z * s};
}

inline Quatd operator/(const Quatd& q, double s) {
    if (s == 0.0) {
        throw std::invalid_argument("Quatd division by zero");
    }
    return {q.w / s, q.x / s, q.y / s, q.z / s};
}

inline Quatd operator*(const Quatd& a, const Quatd& b) noexcept {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
    };
}

inline double dot(const Quatd& a, const Quatd& b) noexcept {
    return a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
}

inline double lengthSquared(const Quatd& q) noexcept {
    return dot(q, q);
}

inline double length(const Quatd& q) noexcept {
    return std::sqrt(lengthSquared(q));
}

inline Quatd conjugate(const Quatd& q) noexcept {
    return {q.w, -q.x, -q.y, -q.z};
}

inline Quatd normalized(const Quatd& q, double minimumNorm = 1.0e-15) {
    const double n = length(q);
    if (!std::isfinite(n) || n < minimumNorm) {
        throw std::invalid_argument("Cannot normalize a degenerate quaternion");
    }
    return q / n;
}

inline Vec3d rotate(const Quatd& unitQuaternion, const Vec3d& point) noexcept {
    const Vec3d u{unitQuaternion.x, unitQuaternion.y, unitQuaternion.z};
    const double s = unitQuaternion.w;
    return u * (2.0 * dot(u, point))
        + point * (s * s - dot(u, u))
        + cross(u, point) * (2.0 * s);
}

struct DualQuatd {
    Quatd real{};
    Quatd dual{0.0, 0.0, 0.0, 0.0};
};

inline DualQuatd operator-(const DualQuatd& dq) noexcept {
    return {-dq.real, -dq.dual};
}

inline DualQuatd operator+(const DualQuatd& a, const DualQuatd& b) noexcept {
    return {a.real + b.real, a.dual + b.dual};
}

inline DualQuatd operator*(const DualQuatd& dq, double s) noexcept {
    return {dq.real * s, dq.dual * s};
}

struct RigidMatrixOptions {
    bool rejectNonRigidMatrices = true;
    double rigidityTolerance = 1.0e-5;
};

struct BlendOptions {
    double minimumNormalizedRealNorm = 1.0e-8;
    double minimumWeightSum = 1.0e-12;
};

enum class ErrorCode {
    None,
    InvalidInput,
    InvalidBoneIndex,
    NonFiniteValue,
    NonRigidMatrix,
    InsufficientWeight,
    DegenerateRealBlend,
    ParseFailure,
};

struct Status {
    ErrorCode code = ErrorCode::None;
    std::string message;

    explicit operator bool() const noexcept {
        return code == ErrorCode::None;
    }

    static Status success() {
        return {};
    }

    static Status failure(ErrorCode codeValue, std::string text) {
        return {codeValue, std::move(text)};
    }
};

struct BlendResult {
    Status status{};
    DualQuatd dualQuaternion{};
    std::size_t referenceInfluence = 0;
    std::uint32_t referenceBone = 0;
    double normalizedRealNorm = 0.0;
};

enum class SkinningModelTag {
    LinearBlendMatrices,
    DualQuaternion,
    DualQuaternionUniformScale,
};

struct AssetMetadata {
    SkinningModelTag requiredSkinningModel = SkinningModelTag::LinearBlendMatrices;
    double minimumNormalizedRealNorm = 1.0e-8;
    std::vector<std::uint32_t> vertexReferenceBones;
};

inline bool isFinite(const Vec3d& v) noexcept {
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

inline bool isFinite(const Quatd& q) noexcept {
    return std::isfinite(q.w) && std::isfinite(q.x)
        && std::isfinite(q.y) && std::isfinite(q.z);
}

inline bool isFinite(const DualQuatd& dq) noexcept {
    return isFinite(dq.real) && isFinite(dq.dual);
}

inline double determinant3x3(const std::array<double, 16>& m) noexcept {
    return m[0] * (m[5] * m[10] - m[6] * m[9])
        - m[1] * (m[4] * m[10] - m[6] * m[8])
        + m[2] * (m[4] * m[9] - m[5] * m[8]);
}

inline Status validateRigidRowMajorMatrix(
    const std::array<double, 16>& m,
    const RigidMatrixOptions& options = {}) {
    for (double v : m) {
        if (!std::isfinite(v)) {
            return Status::failure(ErrorCode::NonFiniteValue, "Bone matrix contains a non-finite value");
        }
    }
    if (!options.rejectNonRigidMatrices) {
        return Status::success();
    }

    const double tol = std::max(options.rigidityTolerance, 0.0);
    if (std::abs(m[12]) > tol || std::abs(m[13]) > tol
        || std::abs(m[14]) > tol || std::abs(m[15] - 1.0) > tol) {
        return Status::failure(ErrorCode::NonRigidMatrix, "Bone matrix has a non-affine final row");
    }

    const Vec3d row0{m[0], m[1], m[2]};
    const Vec3d row1{m[4], m[5], m[6]};
    const Vec3d row2{m[8], m[9], m[10]};
    if (std::abs(lengthSquared(row0) - 1.0) > tol
        || std::abs(lengthSquared(row1) - 1.0) > tol
        || std::abs(lengthSquared(row2) - 1.0) > tol
        || std::abs(dot(row0, row1)) > tol
        || std::abs(dot(row0, row2)) > tol
        || std::abs(dot(row1, row2)) > tol
        || std::abs(determinant3x3(m) - 1.0) > 4.0 * tol) {
        return Status::failure(ErrorCode::NonRigidMatrix, "Bone matrix is not a proper rigid transform");
    }
    return Status::success();
}

inline Quatd quaternionFromRotationRows(const std::array<double, 16>& m) {
    Quatd q{};
    const double trace = m[0] + m[5] + m[10];
    if (trace > 0.0) {
        const double s = std::sqrt(trace + 1.0) * 2.0;
        q.w = 0.25 * s;
        q.x = (m[9] - m[6]) / s;
        q.y = (m[2] - m[8]) / s;
        q.z = (m[4] - m[1]) / s;
    } else if (m[0] > m[5] && m[0] > m[10]) {
        const double s = std::sqrt(1.0 + m[0] - m[5] - m[10]) * 2.0;
        q.w = (m[9] - m[6]) / s;
        q.x = 0.25 * s;
        q.y = (m[1] + m[4]) / s;
        q.z = (m[2] + m[8]) / s;
    } else if (m[5] > m[10]) {
        const double s = std::sqrt(1.0 + m[5] - m[0] - m[10]) * 2.0;
        q.w = (m[2] - m[8]) / s;
        q.x = (m[1] + m[4]) / s;
        q.y = 0.25 * s;
        q.z = (m[6] + m[9]) / s;
    } else {
        const double s = std::sqrt(1.0 + m[10] - m[0] - m[5]) * 2.0;
        q.w = (m[4] - m[1]) / s;
        q.x = (m[2] + m[8]) / s;
        q.y = (m[6] + m[9]) / s;
        q.z = 0.25 * s;
    }
    q = normalized(q);

    // Canonicalize matrix-converted bone quaternions. Runtime blending still
    // aligns every influence to the persisted per-vertex reference bone.
    if (q.w < 0.0 || (q.w == 0.0 && (q.x < 0.0
        || (q.x == 0.0 && (q.y < 0.0 || (q.y == 0.0 && q.z < 0.0)))))) {
        q = -q;
    }
    return q;
}

inline DualQuatd dualQuaternionFromRigidRowMajorMatrix(
    const std::array<double, 16>& m,
    const RigidMatrixOptions& options,
    Status* statusOut = nullptr) {
    const Status validation = validateRigidRowMajorMatrix(m, options);
    if (!validation) {
        if (statusOut != nullptr) {
            *statusOut = validation;
        }
        return {};
    }

    const Quatd rotation = quaternionFromRotationRows(m);
    const Quatd translation{0.0, m[3], m[7], m[11]};
    const DualQuatd result{rotation, (translation * rotation) * 0.5};
    if (statusOut != nullptr) {
        *statusOut = Status::success();
    }
    return result;
}

inline DualQuatd normalizedRigidDualQuaternion(
    const DualQuatd& dq,
    double minimumRealNorm,
    Status* statusOut = nullptr) {
    const double n = length(dq.real);
    if (!std::isfinite(n) || n < minimumRealNorm) {
        const Status failure = Status::failure(
            ErrorCode::DegenerateRealBlend,
            "Blended dual quaternion has a degenerate real part");
        if (statusOut != nullptr) {
            *statusOut = failure;
        }
        return {};
    }

    Quatd real = dq.real / n;
    Quatd dual = dq.dual / n;
    dual = dual - real * dot(real, dual);
    const DualQuatd result{real, dual};
    if (!isFinite(result)) {
        const Status failure = Status::failure(
            ErrorCode::NonFiniteValue,
            "Normalized dual quaternion is non-finite");
        if (statusOut != nullptr) {
            *statusOut = failure;
        }
        return {};
    }
    if (statusOut != nullptr) {
        *statusOut = Status::success();
    }
    return result;
}

inline Vec3d translation(const DualQuatd& normalizedDq) noexcept {
    const Quatd t = (normalizedDq.dual * conjugate(normalizedDq.real)) * 2.0;
    return {t.x, t.y, t.z};
}

inline Vec3d transformPoint(const DualQuatd& normalizedDq, const Vec3d& point) noexcept {
    return rotate(normalizedDq.real, point) + translation(normalizedDq);
}

inline std::size_t chooseReferenceInfluence(
    const std::vector<std::uint32_t>& boneIds,
    const std::vector<double>& weights) {
    if (boneIds.empty() || boneIds.size() != weights.size()) {
        throw std::invalid_argument("Reference-bone selection requires matching, non-empty arrays");
    }

    std::size_t best = 0;
    for (std::size_t i = 0; i < weights.size(); ++i) {
        if (!std::isfinite(weights[i])) {
            throw std::invalid_argument("Reference-bone selection received a non-finite weight");
        }
        if (weights[i] > weights[best]
            || (weights[i] == weights[best] && boneIds[i] < boneIds[best])) {
            best = i;
        }
    }
    return best;
}

inline BlendResult blendInfluences(
    const std::vector<DualQuatd>& boneDualQuaternions,
    const std::vector<std::uint32_t>& boneIds,
    const std::vector<double>& weights,
    std::size_t referenceInfluence,
    const BlendOptions& options = {}) {
    BlendResult out{};
    if (boneIds.empty() || boneIds.size() != weights.size()
        || referenceInfluence >= boneIds.size()) {
        out.status = Status::failure(ErrorCode::InvalidInput, "Invalid DQS influence arrays");
        return out;
    }
    if (boneIds[referenceInfluence] >= boneDualQuaternions.size()) {
        out.status = Status::failure(ErrorCode::InvalidBoneIndex, "DQS reference bone is out of range");
        return out;
    }

    const DualQuatd reference = boneDualQuaternions[boneIds[referenceInfluence]];
    if (!isFinite(reference)) {
        out.status = Status::failure(ErrorCode::NonFiniteValue, "DQS reference bone is non-finite");
        return out;
    }

    DualQuatd sum{{0.0, 0.0, 0.0, 0.0}, {0.0, 0.0, 0.0, 0.0}};
    double positiveWeightSum = 0.0;
    for (std::size_t i = 0; i < weights.size(); ++i) {
        const double weight = weights[i];
        if (!std::isfinite(weight) || weight < 0.0) {
            out.status = Status::failure(ErrorCode::InvalidInput, "DQS weights must be finite and non-negative");
            return out;
        }
        if (boneIds[i] >= boneDualQuaternions.size()) {
            out.status = Status::failure(ErrorCode::InvalidBoneIndex, "DQS bone index is out of range");
            return out;
        }
        DualQuatd candidate = boneDualQuaternions[boneIds[i]];
        if (!isFinite(candidate)) {
            out.status = Status::failure(ErrorCode::NonFiniteValue, "DQS bone transform is non-finite");
            return out;
        }
        if (dot(candidate.real, reference.real) < 0.0) {
            candidate = -candidate;
        }
        sum = sum + candidate * weight;
        positiveWeightSum += weight;
    }

    if (!std::isfinite(positiveWeightSum)
        || positiveWeightSum < options.minimumWeightSum) {
        out.status = Status::failure(ErrorCode::InsufficientWeight, "DQS influence weights have no usable mass");
        return out;
    }

    const double rawRealNorm = length(sum.real);
    const double normalizedRealNorm = rawRealNorm / positiveWeightSum;
    if (!std::isfinite(normalizedRealNorm)
        || normalizedRealNorm < options.minimumNormalizedRealNorm) {
        out.status = Status::failure(
            ErrorCode::DegenerateRealBlend,
            "DQS hemisphere-aligned real blend is too close to cancellation");
        out.normalizedRealNorm = normalizedRealNorm;
        return out;
    }

    Status normalization{};
    out.dualQuaternion = normalizedRigidDualQuaternion(
        sum,
        options.minimumNormalizedRealNorm * positiveWeightSum,
        &normalization);
    out.status = normalization;
    out.referenceInfluence = referenceInfluence;
    out.referenceBone = boneIds[referenceInfluence];
    out.normalizedRealNorm = normalizedRealNorm;
    return out;
}

inline BlendResult blendInfluences(
    const std::vector<DualQuatd>& boneDualQuaternions,
    const std::vector<std::uint32_t>& boneIds,
    const std::vector<double>& weights,
    const BlendOptions& options = {}) {
    try {
        return blendInfluences(
            boneDualQuaternions,
            boneIds,
            weights,
            chooseReferenceInfluence(boneIds, weights),
            options);
    } catch (const std::exception& e) {
        BlendResult result{};
        result.status = Status::failure(ErrorCode::InvalidInput, e.what());
        return result;
    }
}

inline std::vector<std::string> serializeMetadata(const AssetMetadata& metadata) {
    std::vector<std::string> lines;
    lines.reserve(metadata.vertexReferenceBones.size() + 2);
    lines.emplace_back(metadata.requiredSkinningModel == SkinningModelTag::DualQuaternionUniformScale
        ? "skm dual-quaternion-uniform-scale"
        : metadata.requiredSkinningModel == SkinningModelTag::DualQuaternion
            ? "skm dual-quaternion" : "skm linear-blend");
    {
        std::ostringstream line;
        line << std::setprecision(17)
             << "dqmin " << metadata.minimumNormalizedRealNorm;
        lines.push_back(line.str());
    }
    for (std::size_t vertex = 0; vertex < metadata.vertexReferenceBones.size(); ++vertex) {
        std::ostringstream line;
        line << "dqr " << (vertex + 1) << ' '
             << metadata.vertexReferenceBones[vertex];
        lines.push_back(line.str());
    }
    return lines;
}

inline Status parseMetadataLine(std::string_view input, AssetMetadata& metadata) {
    std::istringstream line{std::string(input)};
    std::string tag;
    line >> tag;
    if (tag.empty() || tag[0] == '#') {
        return Status::success();
    }
    if (tag == "skm") {
        std::string value;
        if (!(line >> value)) {
            return Status::failure(ErrorCode::ParseFailure, "Missing skm value");
        }
        if (value == "dual-quaternion-uniform-scale") {
            metadata.requiredSkinningModel = SkinningModelTag::DualQuaternionUniformScale;
        } else if (value == "dual-quaternion") {
            metadata.requiredSkinningModel = SkinningModelTag::DualQuaternion;
        } else if (value == "linear-blend") {
            metadata.requiredSkinningModel = SkinningModelTag::LinearBlendMatrices;
        } else {
            return Status::failure(ErrorCode::ParseFailure, "Unknown skm value: " + value);
        }
        return Status::success();
    }
    if (tag == "dqmin") {
        double value = 0.0;
        if (!(line >> value) || !std::isfinite(value) || value <= 0.0) {
            return Status::failure(ErrorCode::ParseFailure, "Invalid dqmin value");
        }
        metadata.minimumNormalizedRealNorm = value;
        return Status::success();
    }
    if (tag == "dqr") {
        std::size_t oneBasedVertex = 0;
        std::uint32_t bone = 0;
        if (!(line >> oneBasedVertex >> bone) || oneBasedVertex == 0) {
            return Status::failure(ErrorCode::ParseFailure, "Invalid dqr record");
        }
        if (metadata.vertexReferenceBones.size() < oneBasedVertex) {
            metadata.vertexReferenceBones.resize(oneBasedVertex, 0);
        }
        metadata.vertexReferenceBones[oneBasedVertex - 1] = bone;
        return Status::success();
    }
    return Status::failure(ErrorCode::ParseFailure, "Unknown DQS metadata tag: " + tag);
}

} // namespace tet_cage_dqs


#if defined(TETCAGEAPI_ENABLE_STATIC_KEYFRAME) || defined(TETCAGEAPI_ENABLE_SKINNED)
#include <memory>
#include <numeric>
#include <random>
#endif

#if defined(TETCAGEAPI_ENABLE_SKINNED)
#include <functional>
#include <iterator>
#include <queue>
#include <set>
#include <unordered_set>
#endif


namespace TetCageAPI
{
// Public float3 shared by both workflows for positions, directions, and compact output data.
struct vec3f
{
    float x = 0.0f;
    float y = 0.0f;
    float z = 0.0f;

    vec3f() = default;
    vec3f(float xx, float yy, float zz) : x(xx), y(yy), z(zz) {}
};

// Shared candidate policy for the optional rest-cage compaction passes.
// Candidate selection only controls which boundary vertices may attempt an
// inward move; every move is still validated for surface containment,
// ownership, tet orientation, volume, and shape quality.
enum class CompactionCandidateMode
{
    ConservativeContact,
    Boundary,
    BoundarySplit,
    BoundaryVertexEdgeSplit
};

// Shared construction strategy for the static/keyframe and skinned one-tet modes.
// Both workflows use this canonical spelling and the same implementation.
enum class SingleTetConstructionMethod
{
    Sphere,
    Pca,
    Optimize
};

// Exact Cartesian background-grid controls shared by both builder workflows.
// The requested counts are the total cell counts across the padded active-source
// AABB along source-space X, Y, and Z. Each rectangular cell is split into six
// tetrahedra. paddingFraction adds that fraction of the active-source AABB
// diagonal to both sides of every axis before the cell sizes are derived.
struct InitialGridOptions
{
    int cellsX = 16;
    int cellsY = 16;
    int cellsZ = 16;
    double paddingFraction = 0.05;
};

// Optional topology repair for articulated inputs whose reference pose places
// independently moving surface sheets close enough to share background-grid
// tetrahedra (for example, the two legs of a humanoid).  The pass uses local
// source-surface connectivity plus sampled relative motion; the skinned path
// may additionally use source bone-weight overlap.  Zero distance values select
// scale-aware defaults derived from the active source AABB.
//
// The pass is deliberately opt-in.  It can add cage vertices and tetrahedra,
// and it must run after ordinary error-driven topology refinement/cleanup but
// before rest-cage compaction and animation binding/weight optimization.
struct DeformationRegionSeparationOptions
{
    bool enabled = false;

    // Mixed tets undergo conforming, patch-directed edge bisection for at most
    // this many passes. A mixed tet contains two significant, locally
    // disconnected source patches whose sampled motions are incompatible.
    int maxRefinementPasses = 6;

    // 0 derives a small scale-aware floor from the active source bounds; the
    // pass count remains the primary automatic refinement limit.
    double minEdgeLength = 0.0;

    // Maximum area-weighted RMS residual after fitting one common rigid motion
    // to two clipped patches. 0 uses 0.25% of the active-source diagonal.
    double motionThreshold = 0.0;

    // sourceWeldTolerance serves two distinct weld maps. The hard
    // source-continuation guard joins authored indices and rest-position-
    // coincident UV/material seam copies using this tolerance alone, so a seam
    // cannot be opened merely because its duplicate vertices have slightly
    // different weights or trajectories. Motion-patch classification uses the
    // same rest tolerance plus sourceWeldMotionTolerance and therefore joins
    // seam copies only when their sampled trajectories also agree. Zero values
    // select small scale-aware tolerances.
    double sourceWeldTolerance = 0.0;
    double sourceWeldMotionTolerance = 0.0;

    // When source feature weights are available (bone weights in the skinned
    // workflow), overlap is sum(min(weightA, weightB)).  Low overlap is used as
    // supporting evidence rather than overriding matching animated motion.
    double featureOverlapThreshold = 0.20;

    // Ignore tiny local clipped components below this fraction of a tet's
    // total clipped source area.  This suppresses sliver/noise-driven cuts.
    double minPatchAreaFraction = 0.01;

    // At most this many evenly distributed poses, including the reference pose,
    // are retained for topology classification. 0 uses every supplied pose; a
    // positive value must be at least 2 so the reference and animated evidence
    // can both be retained.
    int maxMotionSamples = 16;

    bool verbose = true;
};

// Diagnostics emitted by the shared deformation-region separation core.
// Unresolved mixed tets are retained conservatively and reported rather than
// being silently assigned to one region.
struct DeformationRegionSeparationStats
{
    bool enabled = false;
    std::size_t sampledMotionFrames = 0;
    // Number of representative vertices in the motion-consistent weld map;
    // this is not the separate rest-only seam-guard representative count.
    std::size_t sourceWeldedVertexCount = 0;
    std::size_t initialMixedTetCount = 0;
    std::size_t finalMixedTetCount = 0;
    std::size_t refinementPassesExecuted = 0;
    std::size_t mixedTetsSubdivided = 0;
    std::size_t emptyChildrenRemoved = 0;
    // Actual incompatible full-face interfaces opened after MUST-LINK conflict
    // suppression. This count equals cutInterfaceCount.
    std::size_t unsupportedFacesCut = 0;
    // Shared cage faces whose two incident tets contain the same or
    // source-adjacent surface support.  These faces are hard MUST-LINK
    // constraints during the vertex-star partition and therefore cannot be
    // opened by a collateral copy assignment.
    std::size_t sourceContinuationMustLinkFaceCount = 0;
    // Shared faces retained conservatively because at least one incident tet
    // is mixed or has ambiguous/empty source ownership.
    std::size_t conservativeMustLinkFaceCount = 0;
    // Number of vertex-local MUST-LINK groups that also contained at least one
    // proven cannot-link pair.  Such groups remain joined rather than opening
    // a potentially visible source-surface seam.
    std::size_t mustLinkConflictCount = 0;
    std::size_t unresolvedCannotLinkPairCount = 0;
    std::size_t originalVerticesSplit = 0;
    std::size_t splitCopiesCreated = 0;
    // Number of full-face incompatible interfaces represented in the
    // persistent cut-face metadata after conservative conflict handling.
    std::size_t cutInterfaceCount = 0;
    // Total number of active source-triangle references stored by the final
    // per-tet exact-plus-one-face-neighbor clipping domains.
    std::size_t localClippingDomainTriangleReferenceCount = 0;
    // Global vertex-connected cage-component count retained for diagnostics.
    // It may be one when locally separated limbs reconnect through a torso and
    // is never used as the final augmented-clipping ownership domain.
    std::size_t finalRegionCount = 0;
};

// Persistent description of one full-face deformation-region cut. Tet order is
// unchanged by the supported post-separation compaction passes. splitRootVertices
// identify the three pre-cut cage vertices; tetAVertices/tetBVertices contain
// the corresponding final (possibly copied) indices on each side. This lets
// consumers distinguish an intentional empty-space interface from an accidental
// geometric coincidence without reconstructing lineage from floating point
// positions.
struct DeformationRegionCutFace
{
    int tetA = -1;
    int tetB = -1;
    std::array<int, 3> splitRootVertices{{ -1, -1, -1 }};
    std::array<int, 3> tetAVertices{{ -1, -1, -1 }};
    std::array<int, 3> tetBVertices{{ -1, -1, -1 }};
};

} // namespace TetCageAPI

namespace TetCageAPI
{
namespace vertex_reuse
{
// Exact, deterministic vertex reuse shared by the two clipping adapters and
// application vertex packing. This never performs a positional tolerance weld.
// Hash and Equal receive original vertex indices; Equal must compare every
// attribute, deformation binding and ownership field that affects rendering.
// Equal payloads must have equal hashes. Hash collisions are checked with Equal.
// Callbacks and their referenced input must remain valid and immutable during
// makeExactVertexRemap. No callback or input reference is retained afterward.
inline std::uint32_t exactFloatWord(float value)
{
    std::uint32_t word = 0;
    std::memcpy(&word, &value, sizeof(word));
    return word;
}
inline void hashExactWord(std::uint64_t& hash, std::uint32_t word)
{
    hash = (hash ^ word) * UINT64_C(1099511628211);
}
struct ExactVertexRemap
{
    std::vector<int> oldToNew; // One new local index for each original vertex.
    std::vector<std::size_t> first; // Original representatives, in ascending order.
};
template<class Hash, class Equal>
inline ExactVertexRemap makeExactVertexRemap(std::size_t count, Hash hash, Equal equal)
{
    if (count > static_cast<std::size_t>(std::numeric_limits<int>::max()))
        throw std::runtime_error("Exact vertex reuse exceeds the local index range");
    ExactVertexRemap out;
    out.oldToNew.resize(count);
    out.first.reserve(count);
    const std::size_t end = std::numeric_limits<std::size_t>::max();
    std::vector<std::size_t> next(count, end);
    std::unordered_map<std::uint64_t, std::size_t> heads;
    heads.reserve(count);
    for (std::size_t i = 0; i < count; ++i)
    {
        auto entry = heads.emplace(hash(i), end).first;
        std::size_t candidate = entry->second;
        while (candidate != end && !equal(candidate, i)) candidate = next[candidate];
        if (candidate == end)
        {
            out.oldToNew[i] = static_cast<int>(out.first.size());
            out.first.push_back(i);
            next[i] = entry->second;
            entry->second = i;
        }
        else out.oldToNew[i] = out.oldToNew[candidate];
    }
    return out;
}
template<class T>
inline void compactExactVertexTuples(std::vector<T>& values,
    const std::vector<std::size_t>& first, std::size_t stride = 1u)
{
    // Preconditions: first comes from makeExactVertexRemap for this input;
    // values contains count * stride entries, and stride is positive. Reuse the
    // same remap for every parallel attribute array and remap triangle indices
    // through oldToNew. Storage shrinks in place; no additional payload is copied.
    // First representatives are ascending, so writes never destroy unread data.
    for (std::size_t i = 0; i < first.size(); ++i)
        for (std::size_t c = 0; c < stride; ++c)
            values[i * stride + c] = values[first[i] * stride + c];
    values.resize(first.size() * stride);
}
} // namespace vertex_reuse

namespace detail
{
namespace core
{
// The clipping adapters share the public packing primitives above. Internal
// aliases keep their geometry code independent of application-side naming.
using vertex_reuse::exactFloatWord;
using vertex_reuse::hashExactWord;
using vertex_reuse::ExactVertexRemap;
using vertex_reuse::makeExactVertexRemap;
using vertex_reuse::compactExactVertexTuples;

// =============================================================================
// Shared numeric, geometry, threading, and accelerator primitives
// =============================================================================

// Internal double-precision 3D vector used by robust geometric routines.
// The public API is float-based, but clipping, plane tests, and barycentric solves are more stable
// in double precision.
struct Vec3
{
    double x = 0.0;
    double y = 0.0;
    double z = 0.0;

    Vec3() = default;
    Vec3(double xx, double yy, double zz) : x(xx), y(yy), z(zz) {}

    Vec3 operator+(const Vec3& rhs) const { return { x + rhs.x, y + rhs.y, z + rhs.z }; }
    Vec3 operator-(const Vec3& rhs) const { return { x - rhs.x, y - rhs.y, z - rhs.z }; }
    Vec3 operator*(double s) const { return { x * s, y * s, z * s }; }
    Vec3 operator/(double s) const { return { x / s, y / s, z / s }; }

    Vec3& operator+=(const Vec3& rhs)
    {
        x += rhs.x;
        y += rhs.y;
        z += rhs.z;
        return *this;
    }
    Vec3& operator-=(const Vec3& rhs)
    {
        x -= rhs.x;
        y -= rhs.y;
        z -= rhs.z;
        return *this;
    }
};

// Converts a public float vector to the internal double-precision representation.
inline Vec3 toVec3(const vec3f& p)
{
    return Vec3(static_cast<double>(p.x), static_cast<double>(p.y), static_cast<double>(p.z));
}

// Converts an internal double-precision vector to the public float representation.
inline vec3f toVec3f(const Vec3& p)
{
    return vec3f(static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z));
}

// Converts an entire public vertex array to double precision.
inline std::vector<Vec3> toVec3Vector(const std::vector<vec3f>& vertices)
{
    std::vector<Vec3> out;
    out.reserve(vertices.size());
    for (const vec3f& p : vertices) out.push_back(toVec3(p));
    return out;
}

// Converts an internal double-precision vertex array back to public storage.
inline std::vector<vec3f> toVec3fVector(const std::vector<Vec3>& vertices)
{
    std::vector<vec3f> out;
    out.reserve(vertices.size());
    for (const Vec3& p : vertices) out.push_back(toVec3f(p));
    return out;
}

// Renormalizes source-triangle barycentrics after repeated clipping interpolation.
inline Vec3 normalizeSourceBarycentric(const Vec3& value)
{
    const double sum = value.x + value.y + value.z;
    if (!std::isfinite(sum) || std::fabs(sum) <= 1.0e-30) return value;

    Vec3 result = value / sum;
    constexpr double epsilon = 1.0e-12;
    if (result.x < 0.0 && result.x > -epsilon) result.x = 0.0;
    if (result.y < 0.0 && result.y > -epsilon) result.y = 0.0;
    if (result.z < 0.0 && result.z > -epsilon) result.z = 0.0;

    const double correctedSum = result.x + result.y + result.z;
    return std::isfinite(correctedSum) && std::fabs(correctedSum) > 1.0e-30
        ? result / correctedSum
        : result;
}

#if defined(TETCAGEAPI_ENABLE_STATIC_KEYFRAME)
// Scalar-left multiplication is used by the static/keyframe geometry formulas.
static Vec3 operator*(double s, const Vec3& v) { return v * s; }
#endif

// Computes the dot product of two internal vectors.
// A core primitive for projections, distances, barycentric solves, and optimizer losses.
static double dot(const Vec3& a, const Vec3& b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}

// Computes the cross product of two internal vectors.
// Used for triangle normals, tet orientation, volume, and inverse-basis math.
static Vec3 cross(const Vec3& a, const Vec3& b)
{
    return {
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x
    };
}

// Returns squared vector length.
// Squared length avoids unnecessary square roots in distance comparisons and BVH pruning.
static double norm2(const Vec3& v) { return dot(v, v); }
// Returns Euclidean vector length.
// Used where an actual metric distance or normalization factor is required.
static double norm(const Vec3& v) { return std::sqrt(norm2(v)); }

// Checks whether an internal vector contains finite values.
// The API rejects unstable frames and optimizer results that produce NaN or infinity.
static bool isFinite(const Vec3& v)
{
    return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// Intersects three planes expressed as dot(normal, point) = offset.
// Static/keyframe and skinned clipping store planes differently, but share
// this numerical solve so singularity and finite-result handling stay aligned.
static bool intersectThreePlaneEquations(
    const Vec3& normal0,
    double offset0,
    const Vec3& normal1,
    double offset1,
    const Vec3& normal2,
    double offset2,
    Vec3& out)
{
    const Vec3 normal1CrossNormal2 = cross(normal1, normal2);
    const Vec3 normal2CrossNormal0 = cross(normal2, normal0);
    const Vec3 normal0CrossNormal1 = cross(normal0, normal1);
    const double denominator = dot(normal0, normal1CrossNormal2);
    if (std::fabs(denominator) <= 1.0e-30) return false;

    out = (normal1CrossNormal2 * offset0 +
           normal2CrossNormal0 * offset1 +
           normal0CrossNormal1 * offset2) / denominator;
    return isFinite(out);
}

// Normalizes a vector and reports whether the operation was stable.
// Small or non-finite vectors are rejected to avoid invalid frames and clipping planes.
static bool normalizeInPlace(Vec3& v, double eps = 1e-30)
{
    double len = norm(v);
    if (!std::isfinite(len) || len <= eps)
    {
        return false;
    }
    v = v / len;
    return true;
}

// Reads one vector component by axis index. Shared BVH builders and the
// static/keyframe vertex-neighbor tree use it for split-axis comparisons.
static double component(const Vec3& v, int axis)
{
    return axis == 0 ? v.x : (axis == 1 ? v.y : v.z);
}

#if defined(TETCAGEAPI_ENABLE_STATIC_KEYFRAME)
// Writes one vector component selected by axis index.
static void setComponent(Vec3& v, int axis, double value)
{
    if (axis == 0) v.x = value;
    else if (axis == 1) v.y = value;
    else v.z = value;
}

// Clamps a scalar to the [0,1] interval.
// Used by closest-point-on-segment and clipping interpolation helpers.
static double clamp01(double v)
{
    if (v < 0.0) return 0.0;
    if (v > 1.0) return 1.0;
    return v;
}


#endif // TETCAGEAPI_ENABLE_STATIC_KEYFRAME

// Generic Sutherland-Hodgman half-space clipping [SutherlandHodgman1974] used by the geometry-only,
// attributed, source-correspondence, and skinned mini-mesh paths. The caller
// supplies the signed-distance and interpolation rules for its vertex type.
template <class VertexT, class SignedDistanceFn, class InterpolateFn>
inline void clipPolygonAgainstHalfSpace(
    const std::vector<VertexT>& input,
    double epsilon,
    const SignedDistanceFn& signedDistance,
    const InterpolateFn& interpolate,
    std::vector<VertexT>& output)
{
    output.clear();
    if (input.empty()) return;

    VertexT previous = input.back();
    double previousDistance = signedDistance(previous);
    bool previousInside = previousDistance >= -epsilon;

    for (const VertexT& current : input)
    {
        const double currentDistance = signedDistance(current);
        const bool currentInside = currentDistance >= -epsilon;

        if (previousInside != currentInside)
        {
            const double denominator = previousDistance - currentDistance;
            if (std::fabs(denominator) > 1.0e-30)
            {
                const double t = std::max(0.0, std::min(1.0, previousDistance / denominator));
                output.push_back(interpolate(previous, current, t));
            }
        }
        if (currentInside) output.push_back(current);

        previous = current;
        previousDistance = currentDistance;
        previousInside = currentInside;
    }
}

// Clips one triangle against four half-spaces using the shared polygon clipper.
template <class VertexT, class PlaneT, class SignedDistanceFn, class InterpolateFn>
inline bool clipTriangleToHalfSpaces(
    const VertexT& a,
    const VertexT& b,
    const VertexT& c,
    const std::array<PlaneT, 4>& planes,
    double epsilon,
    const SignedDistanceFn& signedDistance,
    const InterpolateFn& interpolate,
    std::vector<VertexT>& polygon,
    std::vector<VertexT>& scratch)
{
    polygon.clear();
    scratch.clear();
    polygon.reserve(8);
    scratch.reserve(8);
    polygon.push_back(a);
    polygon.push_back(b);
    polygon.push_back(c);

    for (const PlaneT& plane : planes)
    {
        clipPolygonAgainstHalfSpace(
            polygon,
            epsilon,
            [&](const VertexT& vertex) { return signedDistance(plane, vertex); },
            interpolate,
            scratch);
        polygon.swap(scratch);
        if (polygon.size() < 3u) return false;
    }
    return true;
}

// Returns twice a polygon's 3D area using a fan about the first vertex.
template <class PolygonT, class PositionFn>
inline double polygonDoubledArea(
    const PolygonT& polygon,
    const PositionFn& position)
{
    if (polygon.size() < 3u) return 0.0;

    const Vec3 origin = position(polygon.front());
    Vec3 areaVector;
    for (std::size_t i = 1u; i + 1u < polygon.size(); ++i)
    {
        areaVector += cross(
            position(polygon[i]) - origin,
            position(polygon[i + 1u]) - origin);
    }
    return std::sqrt(dot(areaVector, areaVector));
}

// Converts a requested thread count into a safe worker count.
// The helper implements the API convention that 0 means automatic and 1 means single-threaded.
static unsigned int normalizedThreadCount(int requestedThreadCount, std::size_t itemCount)
{
    if (requestedThreadCount < 0)
    {
        throw std::runtime_error("Thread count must be non-negative. Use 0 for automatic thread count.");
    }

    if (itemCount <= 1u)
    {
        return 1u;
    }

    unsigned int requested = 0u;
    if (requestedThreadCount == 0)
    {
        requested = std::thread::hardware_concurrency();
        if (requested == 0u)
        {
            requested = 1u;
        }
    }
    else
    {
        requested = static_cast<unsigned int>(requestedThreadCount);
    }

    const std::size_t capped = std::min<std::size_t>(
        static_cast<std::size_t>(requested),
        itemCount);
    return static_cast<unsigned int>(std::max<std::size_t>(1u, capped));
}

// Joins every successfully launched child before its captured state leaves
// scope, including when a later std::thread constructor throws.
class ScopedThreadJoin
{
public:
    explicit ScopedThreadJoin(std::vector<std::thread>& threads) noexcept
        : threads_(threads) {}
    ScopedThreadJoin(const ScopedThreadJoin&) = delete;
    ScopedThreadJoin& operator=(const ScopedThreadJoin&) = delete;
    ~ScopedThreadJoin() { join(); }
    void join()
    {
        for (std::thread& thread : threads_)
            if (thread.joinable()) thread.join();
    }
private:
    std::vector<std::thread>& threads_;
};

// Runs irregular range work through a small dependency-free dynamic scheduler.
// Exceptions are captured on workers and rethrown on the calling thread.
template <typename RangeFunc>
static void parallelForRanges(
    std::size_t itemCount,
    int requestedThreadCount,
    const RangeFunc& rangeFunc)
{
    if (itemCount == 0u)
    {
        return;
    }

    const unsigned int threadCount = normalizedThreadCount(requestedThreadCount, itemCount);
    if (threadCount <= 1u)
    {
        rangeFunc(0u, itemCount);
        return;
    }

    const std::size_t chunkSize = std::max<std::size_t>(
        1u,
        itemCount / (static_cast<std::size_t>(threadCount) * 8u));

    std::atomic<std::size_t> nextBegin(0u);
    std::exception_ptr firstException;
    std::mutex exceptionMutex;

    auto worker = [&]()
    {
        for (;;)
        {
            const std::size_t begin = nextBegin.fetch_add(chunkSize, std::memory_order_relaxed);
            if (begin >= itemCount)
            {
                break;
            }

            const std::size_t end = std::min(begin + chunkSize, itemCount);
            try
            {
                rangeFunc(begin, end);
            }
            catch (...)
            {
                {
                    std::lock_guard<std::mutex> lock(exceptionMutex);
                    if (!firstException)
                    {
                        firstException = std::current_exception();
                    }
                }
                nextBegin.store(itemCount, std::memory_order_relaxed);
                break;
            }
        }
    };

    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(threadCount - 1u));
    ScopedThreadJoin joinWorkers(workers);
    for (unsigned int i = 1u; i < threadCount; ++i)
    {
        workers.emplace_back(worker);
    }

    worker();

    joinWorkers.join();

    if (firstException)
    {
        std::rethrow_exception(firstException);
    }
}

// Runs an item callback through parallelForRanges(...).
template <typename ItemFunc>
static void parallelFor(
    std::size_t itemCount,
    int requestedThreadCount,
    const ItemFunc& itemFunc)
{
    parallelForRanges(
        itemCount,
        requestedThreadCount,
        [&](std::size_t begin, std::size_t end)
        {
            for (std::size_t i = begin; i < end; ++i)
            {
                itemFunc(i);
            }
        });
}

// Internal axis-aligned bounding box used by BVH traversal, clipping broad phases, and cage bounds.
// AABB is a broad-phase helper: overlap tests may return candidates that exact clipping later
// rejects.
struct AABB
{
    Vec3 min;
    Vec3 max;

    AABB()
    {
        reset();
    }

    // Resets an AABB to an empty state.
    // After reset, the first expanded point becomes both the minimum and maximum corner.
    void reset()
    {
        const double inf = std::numeric_limits<double>::infinity();
        min = { inf, inf, inf };
        max = { -inf, -inf, -inf };
    }

    // Expands an AABB to include a point.
    // Used when building mesh bounds, triangle bounds, tet bounds, and accelerator nodes.
    void expand(const Vec3& p)
    {
        min.x = std::min(min.x, p.x);
        min.y = std::min(min.y, p.y);
        min.z = std::min(min.z, p.z);
        max.x = std::max(max.x, p.x);
        max.y = std::max(max.y, p.y);
        max.z = std::max(max.z, p.z);
    }

    // Expands an AABB to include another AABB.
    // Used when combining child BVH nodes and triangle candidate bounds.
    void expand(const AABB& b)
    {
        expand(b.min);
        expand(b.max);
    }

    // Returns the side lengths of an AABB.
    // The longest side determines median-split axes in the spatial accelerators.
    Vec3 extent() const
    {
        return max - min;
    }

    Vec3 size() const { return extent(); }
    Vec3 center() const { return (min + max) * 0.5; }
    bool valid() const
    {
        return min.x <= max.x && min.y <= max.y && min.z <= max.z;
    }
    void pad(double radius)
    {
        min -= Vec3(radius, radius, radius);
        max += Vec3(radius, radius, radius);
    }

    // Returns the axis with largest AABB extent.
    // Median BVH and k-d tree splits use this axis as a simple, robust heuristic.
    int longestAxis() const
    {
        Vec3 e = extent();
        if (e.x >= e.y && e.x >= e.z) return 0;
        if (e.y >= e.x && e.y >= e.z) return 1;
        return 2;
    }

    // Computes squared distance from a point to an AABB.
    // This is the lower bound used to prune exact nearest-triangle BVH traversal.
    double squaredDistanceToPoint(const Vec3& p) const
    {
        double d2 = 0.0;
        const double values[3] = { p.x, p.y, p.z };
        const double mins[3] = { min.x, min.y, min.z };
        const double maxs[3] = { max.x, max.y, max.z };
        for (int i = 0; i < 3; ++i)
        {
            double v = values[i];
            if (v < mins[i])
            {
                double d = mins[i] - v;
                d2 += d * d;
            }
            else if (v > maxs[i])
            {
                double d = v - maxs[i];
                d2 += d * d;
            }
        }
        return d2;
    }

    // Tests conservative AABB/AABB overlap.
    // The clipping broad phase uses this to collect triangle candidates before exact half-space
    // clipping.
    bool overlaps(const AABB& rhs, double eps = 0.0) const
    {
        return min.x <= rhs.max.x + eps && max.x + eps >= rhs.min.x &&
               min.y <= rhs.max.y + eps && max.y + eps >= rhs.min.y &&
               min.z <= rhs.max.z + eps && max.z + eps >= rhs.min.z;
    }

};

// Resolved padded Cartesian-grid geometry shared by both builder workflows.
// cellSize can be anisotropic because the caller controls each axis count
// independently; cellDiagonal is the longest edge introduced by the six-tet
// split, and characteristicCellSize is the largest axis-aligned cell extent.
struct CartesianGridLayout
{
    AABB bounds;
    int cellsX = 0;
    int cellsY = 0;
    int cellsZ = 0;
    Vec3 cellSize;
    double cellDiagonal = 0.0;
    double characteristicCellSize = 0.0;
};

// Validates exact grid counts and resolves the padded bounds and per-axis cell
// sizes. Both APIs therefore interpret InitialGridOptions identically.
static CartesianGridLayout makeCartesianGridLayout(
    const AABB& sourceBounds,
    const InitialGridOptions& options)
{
    if (!sourceBounds.valid())
        throw std::runtime_error("Initial grid requires valid source bounds.");
    if (options.cellsX < 1 || options.cellsY < 1 || options.cellsZ < 1)
        throw std::runtime_error("InitialGridOptions cell counts must all be at least 1.");
    if (options.cellsX >= std::numeric_limits<int>::max() ||
        options.cellsY >= std::numeric_limits<int>::max() ||
        options.cellsZ >= std::numeric_limits<int>::max())
    {
        throw std::runtime_error("InitialGridOptions cell counts are too large.");
    }
    if (!std::isfinite(options.paddingFraction) || options.paddingFraction < 0.0)
        throw std::runtime_error("InitialGridOptions::paddingFraction must be finite and non-negative.");

    const Vec3 sourceExtent = sourceBounds.extent();
    const double sourceDiagonal = std::max(norm(sourceExtent), 1.0e-12);
    const double padding = options.paddingFraction * sourceDiagonal;

    CartesianGridLayout layout;
    layout.bounds = sourceBounds;
    layout.bounds.pad(padding);
    layout.cellsX = options.cellsX;
    layout.cellsY = options.cellsY;
    layout.cellsZ = options.cellsZ;

    // Padding normally prevents collapsed axes. Keep a small scale-aware floor
    // for zero-padding planar or linear inputs.
    Vec3 extent = layout.bounds.extent();
    const double minimumExtent = sourceDiagonal * 1.0e-6 + 1.0e-9;
    auto expandAxis = [&](double& minimum, double& maximum, double axisExtent)
    {
        if (axisExtent >= minimumExtent) return;
        const double center = 0.5 * (minimum + maximum);
        minimum = center - 0.5 * minimumExtent;
        maximum = center + 0.5 * minimumExtent;
    };
    expandAxis(layout.bounds.min.x, layout.bounds.max.x, extent.x);
    expandAxis(layout.bounds.min.y, layout.bounds.max.y, extent.y);
    expandAxis(layout.bounds.min.z, layout.bounds.max.z, extent.z);

    extent = layout.bounds.extent();
    layout.cellSize = Vec3(
        extent.x / static_cast<double>(layout.cellsX),
        extent.y / static_cast<double>(layout.cellsY),
        extent.z / static_cast<double>(layout.cellsZ));
    layout.cellDiagonal = norm(layout.cellSize);
    layout.characteristicCellSize = std::max({
        layout.cellSize.x,
        layout.cellSize.y,
        layout.cellSize.z });

    if (!isFinite(layout.cellSize) ||
        !(layout.cellSize.x > 0.0) ||
        !(layout.cellSize.y > 0.0) ||
        !(layout.cellSize.z > 0.0) ||
        !std::isfinite(layout.cellDiagonal) ||
        !(layout.cellDiagonal > 0.0) ||
        !std::isfinite(layout.characteristicCellSize) ||
        !(layout.characteristicCellSize > 0.0))
    {
        throw std::runtime_error("Initial grid produced invalid cell dimensions.");
    }
    return layout;
}

// Computes grid allocation sizes with overflow checks before any large vector
// allocation or 32-bit vertex-index conversion.
static std::size_t checkedGridProduct(
    std::size_t a,
    std::size_t b,
    const char* description)
{
    if (a != 0u && b > std::numeric_limits<std::size_t>::max() / a)
        throw std::runtime_error(std::string(description) + " exceeds size_t.");
    return a * b;
}

static std::size_t checkedGridVertexCount(const CartesianGridLayout& layout)
{
    const std::size_t xy = checkedGridProduct(
        static_cast<std::size_t>(layout.cellsX) + 1u,
        static_cast<std::size_t>(layout.cellsY) + 1u,
        "Initial grid vertex count");
    const std::size_t count = checkedGridProduct(
        xy,
        static_cast<std::size_t>(layout.cellsZ) + 1u,
        "Initial grid vertex count");
    if (count > static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()))
        throw std::runtime_error("Initial grid exceeds the 32-bit cage vertex index range.");
    return count;
}

static std::size_t checkedGridCellCount(const CartesianGridLayout& layout)
{
    const std::size_t xy = checkedGridProduct(
        static_cast<std::size_t>(layout.cellsX),
        static_cast<std::size_t>(layout.cellsY),
        "Initial grid cell count");
    return checkedGridProduct(
        xy,
        static_cast<std::size_t>(layout.cellsZ),
        "Initial grid cell count");
}

// Converts one validated Cartesian-grid coordinate to the common linear
// shared-vertex index used by both builder workflows.
static std::uint32_t cartesianGridVertexIndex(
    const CartesianGridLayout& layout,
    int i,
    int j,
    int k)
{
    const std::size_t nxp = static_cast<std::size_t>(layout.cellsX) + 1u;
    const std::size_t nyp = static_cast<std::size_t>(layout.cellsY) + 1u;
    const std::size_t index =
        (static_cast<std::size_t>(k) * nyp + static_cast<std::size_t>(j)) * nxp +
        static_cast<std::size_t>(i);
    return static_cast<std::uint32_t>(index);
}

// Checks the fixed six-tet-per-cell allocation without duplicating overflow
// handling in the static/keyframe and skinned builders.
static std::size_t checkedGridTetCount(std::size_t cellCount)
{
    return checkedGridProduct(
        cellCount,
        6u,
        "Initial grid tetrahedron count");
}

// Generates the common Cartesian shared-vertex array. The caller still owns
// workflow-specific tet ordering and orientation, which are intentionally not
// unified because existing serialized output depends on them.
static std::vector<Vec3> buildCartesianGridVertices(
    const CartesianGridLayout& layout,
    int threadCount)
{
    const std::size_t vertexCount = checkedGridVertexCount(layout);
    const std::size_t nxp = static_cast<std::size_t>(layout.cellsX) + 1u;
    const std::size_t nyp = static_cast<std::size_t>(layout.cellsY) + 1u;
    std::vector<Vec3> vertices(vertexCount);
    parallelFor(vertexCount, threadCount, [&](std::size_t linear)
    {
        const std::size_t i = linear % nxp;
        const std::size_t jk = linear / nxp;
        const std::size_t j = jk % nyp;
        const std::size_t k = jk / nyp;
        vertices[linear] = Vec3(
            layout.bounds.min.x + static_cast<double>(i) * layout.cellSize.x,
            layout.bounds.min.y + static_cast<double>(j) * layout.cellSize.y,
            layout.bounds.min.z + static_cast<double>(k) * layout.cellSize.z);
    });
    return vertices;
}

// Shared binary BVH node used by both triangle accelerators and the static
// vertex-neighbor tree. Leaf nodes store a contiguous primitive range; internal
// nodes store child indices.
struct BvhNode
{
    AABB bounds;
    int left = -1;
    int right = -1;
    int start = 0;
    int count = 0;

    bool isLeaf() const { return left < 0 && right < 0; }
};

// Shared four-index tetrahedron record used by both builder implementations.
// Keeping this low-level topology type in the common core avoids parallel copies
// of the same index container while leaving each public workflow API unchanged.
struct IndexTet
{
    std::array<std::uint32_t, 4> v{};
};

// Both workflows use the same six-simplex Cartesian cell decomposition but
// use distinct local index orders in serialized output.
enum class CartesianTetOrdering
{
    StaticKeyframe,
    Skinned
};

// Builds the common six-tet-per-cell topology while preserving the selected
// workflow's established local index order exactly.
static std::vector<IndexTet> buildCartesianGridTets(
    const CartesianGridLayout& layout,
    CartesianTetOrdering ordering,
    int threadCount)
{
    static constexpr unsigned char StaticMasks[6][4] = {
        {0, 1, 3, 7}, {0, 3, 2, 7}, {0, 2, 6, 7},
        {0, 6, 4, 7}, {0, 4, 5, 7}, {0, 5, 1, 7}
    };
    static constexpr unsigned char SkinnedMasks[6][4] = {
        {0, 1, 3, 7}, {1, 0, 5, 7}, {2, 0, 3, 7},
        {0, 2, 6, 7}, {0, 4, 5, 7}, {4, 0, 6, 7}
    };
    const unsigned char (*masks)[4] =
        ordering == CartesianTetOrdering::StaticKeyframe
        ? StaticMasks
        : SkinnedMasks;
    const std::size_t cellCount = checkedGridCellCount(layout);
    std::vector<IndexTet> tets(checkedGridTetCount(cellCount));
    parallelFor(cellCount, threadCount, [&](std::size_t cellIndex)
    {
        const int i = static_cast<int>(
            cellIndex % static_cast<std::size_t>(layout.cellsX));
        const std::size_t jk =
            cellIndex / static_cast<std::size_t>(layout.cellsX);
        const int j = static_cast<int>(
            jk % static_cast<std::size_t>(layout.cellsY));
        const int k = static_cast<int>(
            jk / static_cast<std::size_t>(layout.cellsY));
        const std::size_t tetBase = cellIndex * 6u;
        for (std::size_t localTet = 0; localTet < 6u; ++localTet)
        {
            IndexTet& tet = tets[tetBase + localTet];
            for (std::size_t corner = 0; corner < 4u; ++corner)
            {
                const int mask = masks[localTet][corner];
                tet.v[corner] = cartesianGridVertexIndex(
                    layout,
                    i + ((mask & 1) != 0 ? 1 : 0),
                    j + ((mask & 2) != 0 ? 1 : 0),
                    k + ((mask & 4) != 0 ? 1 : 0));
            }
        }
    });
    return tets;
}

// Reusable median-split BVH over primitive AABBs [Ericson2005]. The workflow-specific
// triangle and tet accelerators supply only their primitive bounds and exact
// distance/intersection work; hierarchy construction and overlap traversal live
// here once.
class AabbBvh
{
    // One retained candidate in a bounded k-nearest-neighbor query.
    struct Neighbor
    {
        double distanceSquared = std::numeric_limits<double>::infinity();
        int primitive = -1;
    };

public:
    // Caller-owned query storage. Reuse it within one worker; the hierarchy
    // itself stays immutable and can be queried by independent builds/threads.
    struct NearestKScratch
    {
        std::vector<Neighbor> neighbors;
        std::vector<int> indices;
    };

    AabbBvh() = default;

    explicit AabbBvh(std::vector<AABB> primitiveBounds, int leafSize = 8)
        : primitiveBounds_(std::move(primitiveBounds)),
          leafSize_(std::max(1, leafSize))
    {
        indices_.resize(primitiveBounds_.size());
        for (std::size_t i = 0; i < indices_.size(); ++i)
            indices_[i] = static_cast<int>(i);
        if (!indices_.empty()) root_ = buildNode(0, static_cast<int>(indices_.size()));
    }

    bool empty() const { return root_ < 0; }

    void queryOverlaps(
        const AABB& queryBounds,
        std::vector<int>& output,
        double epsilon = 0.0) const
    {
        output.clear();
        if (root_ >= 0) queryOverlapNode(root_, queryBounds, epsilon, output);
    }

    template <class PrimitiveDistanceFn>
    int nearest(
        const Vec3& point,
        const PrimitiveDistanceFn& primitiveDistanceSquared,
        double* outputDistanceSquared = nullptr) const
    {
        if (root_ < 0)
        {
            if (outputDistanceSquared)
                *outputDistanceSquared = std::numeric_limits<double>::infinity();
            return -1;
        }

        double bestDistanceSquared = std::numeric_limits<double>::infinity();
        int bestPrimitive = -1;
        queryNearestNode(
            root_,
            point,
            primitiveDistanceSquared,
            bestDistanceSquared,
            bestPrimitive);
        if (outputDistanceSquared) *outputDistanceSquared = bestDistanceSquared;
        return bestPrimitive;
    }

    template <class PrimitiveDistanceFn>
    const std::vector<int>& nearestK(
        const Vec3& point,
        int count,
        const PrimitiveDistanceFn& primitiveDistanceSquared,
        NearestKScratch& scratch) const
    {
        auto& neighbors = scratch.neighbors;
        auto& result = scratch.indices;
        neighbors.clear();
        result.clear();
        if (root_ < 0 || count <= 0) return result;

        neighbors.reserve(static_cast<std::size_t>(count));
        queryNearestKNode(root_, point, count, primitiveDistanceSquared, neighbors);
        std::sort(
            neighbors.begin(),
            neighbors.end(),
            [](const Neighbor& lhs, const Neighbor& rhs)
            {
                return lhs.distanceSquared != rhs.distanceSquared
                    ? lhs.distanceSquared < rhs.distanceSquared
                    : lhs.primitive < rhs.primitive;
            });

        result.reserve(neighbors.size());
        for (const Neighbor& neighbor : neighbors) result.push_back(neighbor.primitive);
        return result;
    }

    template <class PrimitiveDistanceFn>
    std::vector<int> nearestK(
        const Vec3& point,
        int count,
        const PrimitiveDistanceFn& primitiveDistanceSquared) const
    {
        NearestKScratch scratch;
        nearestK(point, count, primitiveDistanceSquared, scratch);
        return std::move(scratch.indices);
    }

private:
    std::vector<AABB> primitiveBounds_;
    std::vector<int> indices_;
    std::vector<BvhNode> nodes_;
    int root_ = -1;
    int leafSize_ = 8;

    int buildNode(int start, int count)
    {
        const int nodeIndex = static_cast<int>(nodes_.size());
        nodes_.emplace_back();

        AABB bounds;
        AABB centroidBounds;
        for (int i = start; i < start + count; ++i)
        {
            const AABB& primitiveBounds = primitiveBounds_[
                static_cast<std::size_t>(indices_[static_cast<std::size_t>(i)])];
            bounds.expand(primitiveBounds);
            centroidBounds.expand(primitiveBounds.center());
        }

        BvhNode& node = nodes_[static_cast<std::size_t>(nodeIndex)];
        node.bounds = bounds;
        node.start = start;
        node.count = count;
        if (count <= leafSize_) return nodeIndex;

        const int axis = centroidBounds.longestAxis();
        const int mid = start + count / 2;
        std::nth_element(
            indices_.begin() + start,
            indices_.begin() + mid,
            indices_.begin() + start + count,
            [&](int lhs, int rhs)
            {
                const double a = component(
                    primitiveBounds_[static_cast<std::size_t>(lhs)].center(), axis);
                const double b = component(
                    primitiveBounds_[static_cast<std::size_t>(rhs)].center(), axis);
                return a != b ? a < b : lhs < rhs;
            });

        // Recursive growth can reallocate nodes_, so reacquire the parent by
        // index after both child calls instead of retaining a reference.
        const int left = buildNode(start, mid - start);
        const int right = buildNode(mid, start + count - mid);
        BvhNode& parent = nodes_[static_cast<std::size_t>(nodeIndex)];
        parent.left = left;
        parent.right = right;
        parent.count = 0;
        return nodeIndex;
    }

    void queryOverlapNode(
        int nodeIndex,
        const AABB& queryBounds,
        double epsilon,
        std::vector<int>& output) const
    {
        const BvhNode& node = nodes_[static_cast<std::size_t>(nodeIndex)];
        if (!node.bounds.overlaps(queryBounds, epsilon)) return;

        if (node.isLeaf())
        {
            for (int i = 0; i < node.count; ++i)
            {
                const int primitive = indices_[static_cast<std::size_t>(node.start + i)];
                if (primitiveBounds_[static_cast<std::size_t>(primitive)].overlaps(
                        queryBounds, epsilon))
                {
                    output.push_back(primitive);
                }
            }
            return;
        }

        queryOverlapNode(node.left, queryBounds, epsilon, output);
        queryOverlapNode(node.right, queryBounds, epsilon, output);
    }

    template <class PrimitiveDistanceFn>
    void queryNearestNode(
        int nodeIndex,
        const Vec3& point,
        const PrimitiveDistanceFn& primitiveDistanceSquared,
        double& bestDistanceSquared,
        int& bestPrimitive) const
    {
        const BvhNode& node = nodes_[static_cast<std::size_t>(nodeIndex)];
        if (node.bounds.squaredDistanceToPoint(point) > bestDistanceSquared) return;

        if (node.isLeaf())
        {
            for (int i = 0; i < node.count; ++i)
            {
                const int primitive = indices_[static_cast<std::size_t>(node.start + i)];
                const double distanceSquared = primitiveDistanceSquared(primitive);
                if (distanceSquared < bestDistanceSquared ||
                    (distanceSquared == bestDistanceSquared &&
                     (bestPrimitive < 0 || primitive < bestPrimitive)))
                {
                    bestDistanceSquared = distanceSquared;
                    bestPrimitive = primitive;
                }
            }
            return;
        }

        const BvhNode& leftNode = nodes_[static_cast<std::size_t>(node.left)];
        const BvhNode& rightNode = nodes_[static_cast<std::size_t>(node.right)];
        const double leftDistance = leftNode.bounds.squaredDistanceToPoint(point);
        const double rightDistance = rightNode.bounds.squaredDistanceToPoint(point);
        const int first = leftDistance <= rightDistance ? node.left : node.right;
        const int second = leftDistance <= rightDistance ? node.right : node.left;
        const double firstDistance = std::min(leftDistance, rightDistance);
        const double secondDistance = std::max(leftDistance, rightDistance);
        if (firstDistance <= bestDistanceSquared)
            queryNearestNode(first, point, primitiveDistanceSquared, bestDistanceSquared, bestPrimitive);
        if (secondDistance <= bestDistanceSquared)
            queryNearestNode(second, point, primitiveDistanceSquared, bestDistanceSquared, bestPrimitive);
    }

    // Returns the current pruning radius of a bounded nearest-neighbor set.
    static double worstNeighborDistanceSquared(
        const std::vector<Neighbor>& neighbors,
        int requestedCount)
    {
        if (static_cast<int>(neighbors.size()) < requestedCount)
            return std::numeric_limits<double>::infinity();

        double worst = -1.0;
        for (const Neighbor& neighbor : neighbors)
            worst = std::max(worst, neighbor.distanceSquared);
        return worst;
    }

    // Inserts a candidate into the bounded nearest-neighbor set with deterministic ties.
    static void considerNeighbor(
        std::vector<Neighbor>& neighbors,
        int requestedCount,
        double distanceSquared,
        int primitive)
    {
        if (static_cast<int>(neighbors.size()) < requestedCount)
        {
            neighbors.push_back({ distanceSquared, primitive });
            return;
        }

        std::size_t worstIndex = 0u;
        for (std::size_t i = 1u; i < neighbors.size(); ++i)
        {
            const Neighbor& candidate = neighbors[i];
            const Neighbor& worst = neighbors[worstIndex];
            if (candidate.distanceSquared > worst.distanceSquared ||
                (candidate.distanceSquared == worst.distanceSquared &&
                 candidate.primitive > worst.primitive))
            {
                worstIndex = i;
            }
        }

        Neighbor& worst = neighbors[worstIndex];
        if (distanceSquared < worst.distanceSquared ||
            (distanceSquared == worst.distanceSquared && primitive < worst.primitive))
        {
            worst = { distanceSquared, primitive };
        }
    }

    template <class PrimitiveDistanceFn>
    void queryNearestKNode(
        int nodeIndex,
        const Vec3& point,
        int requestedCount,
        const PrimitiveDistanceFn& primitiveDistanceSquared,
        std::vector<Neighbor>& neighbors) const
    {
        const BvhNode& node = nodes_[static_cast<std::size_t>(nodeIndex)];
        if (node.bounds.squaredDistanceToPoint(point) >
            worstNeighborDistanceSquared(neighbors, requestedCount))
        {
            return;
        }

        if (node.isLeaf())
        {
            for (int i = 0; i < node.count; ++i)
            {
                const int primitive = indices_[static_cast<std::size_t>(node.start + i)];
                considerNeighbor(
                    neighbors,
                    requestedCount,
                    primitiveDistanceSquared(primitive),
                    primitive);
            }
            return;
        }

        const BvhNode& leftNode = nodes_[static_cast<std::size_t>(node.left)];
        const BvhNode& rightNode = nodes_[static_cast<std::size_t>(node.right)];
        const double leftDistance = leftNode.bounds.squaredDistanceToPoint(point);
        const double rightDistance = rightNode.bounds.squaredDistanceToPoint(point);
        const int first = leftDistance <= rightDistance ? node.left : node.right;
        const int second = leftDistance <= rightDistance ? node.right : node.left;
        const double firstDistance = std::min(leftDistance, rightDistance);
        const double secondDistance = std::max(leftDistance, rightDistance);
        if (firstDistance <= worstNeighborDistanceSquared(neighbors, requestedCount))
            queryNearestKNode(first, point, requestedCount, primitiveDistanceSquared, neighbors);
        if (secondDistance <= worstNeighborDistanceSquared(neighbors, requestedCount))
            queryNearestKNode(second, point, requestedCount, primitiveDistanceSquared, neighbors);
    }
};

// Shared immutable point-neighbor accelerator, related to k-d search trees [Bentley1975].
// Static/keyframe PCA bindings use
// k-nearest queries, while skinned cage-weight transfer uses the one-nearest
// query; both now share one hierarchy and tie-breaking policy.
class PointBvh
{
public:
    explicit PointBvh(const std::vector<Vec3>& points)
        : points_(&points), hierarchy_(buildBounds(points))
    {
    }

    int nearest(const Vec3& point, double& outputDistanceSquared) const
    {
        return hierarchy_.nearest(
            point,
            [&](int pointIndex)
            {
                return norm2(point - (*points_)[static_cast<std::size_t>(pointIndex)]);
            },
            &outputDistanceSquared);
    }

    std::vector<int> nearestVertices(const Vec3& point, int count) const
    {
        return hierarchy_.nearestK(
            point,
            count,
            [&](int pointIndex)
            {
                return norm2(point - (*points_)[static_cast<std::size_t>(pointIndex)]);
            });
    }

    const std::vector<int>& nearestVertices(
        const Vec3& point, int count, AabbBvh::NearestKScratch& scratch) const
    {
        return hierarchy_.nearestK(
            point, count,
            [&](int pointIndex)
            {
                return norm2(point - (*points_)[static_cast<std::size_t>(pointIndex)]);
            }, scratch);
    }

private:
    const std::vector<Vec3>* points_ = nullptr;
    AabbBvh hierarchy_;

    // Builds one point AABB per source vertex for the shared point-search hierarchy.
    static std::vector<AABB> buildBounds(const std::vector<Vec3>& points)
    {
        std::vector<AABB> bounds(points.size());
        for (std::size_t i = 0; i < points.size(); ++i) bounds[i].expand(points[i]);
        return bounds;
    }
};

// Sorted three-index key for identifying an unordered tetrahedron face.
struct CanonicalFaceKey
{
    std::array<std::uint32_t, 3> vertices{};

    CanonicalFaceKey() = default;
    CanonicalFaceKey(std::uint32_t a, std::uint32_t b, std::uint32_t c)
        : vertices{ a, b, c }
    {
        std::sort(vertices.begin(), vertices.end());
    }

    bool operator==(const CanonicalFaceKey& other) const
    {
        return vertices == other.vertices;
    }
};

// Stable FNV-1a-style hash for CanonicalFaceKey.
struct CanonicalFaceKeyHash
{
    std::size_t operator()(const CanonicalFaceKey& key) const noexcept
    {
        std::size_t hash = 1469598103934665603ull;
        for (std::uint32_t vertex : key.vertices)
        {
            hash ^= static_cast<std::size_t>(vertex);
            hash *= 1099511628211ull;
        }
        return hash;
    }
};

// Returns six times the signed tetrahedron volume; the sign encodes orientation.
static double signedTetVolume6(const Vec3& a, const Vec3& b, const Vec3& c, const Vec3& d)
{
    return dot(b - a, cross(c - a, d - a));
}

// Chooses a useful number of equal-size worker blocks for deterministic reductions.
static unsigned int fixedBlockWorkerCount(
    int requestedThreadCount,
    std::size_t itemCount,
    std::size_t minItemsPerThread)
{
    if (itemCount == 0u) return 0u;
    unsigned int workerCount = normalizedThreadCount(requestedThreadCount, itemCount);
    minItemsPerThread = std::max<std::size_t>(1u, minItemsPerThread);
    if (workerCount <= 1u || itemCount < minItemsPerThread * 2u) return 1u;
    const std::size_t maxUseful = std::max<std::size_t>(1u, itemCount / minItemsPerThread);
    return static_cast<unsigned int>(std::min<std::size_t>(workerCount, maxUseful));
}

// Runs one contiguous block per worker and forwards the worker index. This is used by reductions
// that need one private accumulator per worker and a deterministic serial merge afterwards.
template <class Fn>
static void runFixedWorkerBlocks(
    std::size_t itemCount,
    unsigned int workerCount,
    const Fn& fn)
{
    if (itemCount == 0u || workerCount == 0u) return;
    workerCount = static_cast<unsigned int>(std::min<std::size_t>(workerCount, itemCount));
    const std::size_t blockSize = (itemCount + workerCount - 1u) / workerCount;
    std::exception_ptr firstException;
    std::mutex exceptionMutex;

    auto runBlock = [&](unsigned int workerIndex)
    {
        const std::size_t blockBegin = static_cast<std::size_t>(workerIndex) * blockSize;
        const std::size_t blockEnd = std::min(itemCount, blockBegin + blockSize);
        if (blockBegin >= blockEnd) return;
        try
        {
            fn(workerIndex, blockBegin, blockEnd);
        }
        catch (...)
        {
            std::lock_guard<std::mutex> lock(exceptionMutex);
            if (!firstException) firstException = std::current_exception();
        }
    };

    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(workerCount - 1u));
    ScopedThreadJoin joinWorkers(workers);
    for (unsigned int worker = 1u; worker < workerCount; ++worker)
        workers.emplace_back(runBlock, worker);
    runBlock(0u);
    joinWorkers.join();
    if (firstException) std::rethrow_exception(firstException);
}

// Runs a static block partition when equal deterministic worker ranges are desirable.
template <class Fn>
static void parallelForStatic(
    std::size_t begin,
    std::size_t end,
    int requestedThreadCount,
    const Fn& fn,
    std::size_t minItemsPerThread = 128u)
{
    if (end <= begin) return;
    const std::size_t itemCount = end - begin;
    const unsigned int workerCount = fixedBlockWorkerCount(
        requestedThreadCount, itemCount, minItemsPerThread);
    runFixedWorkerBlocks(
        itemCount,
        workerCount,
        [&](unsigned int, std::size_t blockBegin, std::size_t blockEnd)
        {
            for (std::size_t offset = blockBegin; offset < blockEnd; ++offset)
                fn(begin + offset);
        });
}

// Runs dynamically scheduled item ranges for irregular per-item workloads.
template <class MakeScratch, class Fn>
static void parallelForDynamicWithScratch(
    std::size_t begin,
    std::size_t end,
    int requestedThreadCount,
    const MakeScratch& makeScratch,
    const Fn& fn,
    std::size_t chunkSize = 1u,
    std::size_t minItemsPerThread = 16u)
{
    if (end <= begin) return;
    const std::size_t count = end - begin;
    unsigned int workerCount = normalizedThreadCount(requestedThreadCount, count);
    if (workerCount <= 1u || count < minItemsPerThread * 2u)
    {
        auto scratch = makeScratch();
        for (std::size_t i = begin; i < end; ++i) fn(i, scratch);
        return;
    }

    const std::size_t maxUseful = std::max<std::size_t>(
        1u, count / std::max<std::size_t>(1u, minItemsPerThread));
    workerCount = static_cast<unsigned int>(std::min<std::size_t>(workerCount, maxUseful));
    if (workerCount <= 1u)
    {
        auto scratch = makeScratch();
        for (std::size_t i = begin; i < end; ++i) fn(i, scratch);
        return;
    }

    chunkSize = std::max<std::size_t>(1u, chunkSize);
    std::atomic<std::size_t> next(begin);
    std::exception_ptr firstException;
    std::mutex exceptionMutex;
    auto worker = [&]()
    {
        try
        {
            auto scratch = makeScratch();
            for (;;)
            {
                const std::size_t blockBegin = next.fetch_add(chunkSize, std::memory_order_relaxed);
                if (blockBegin >= end) break;
                const std::size_t blockEnd = std::min(end, blockBegin + chunkSize);
                for (std::size_t i = blockBegin; i < blockEnd; ++i) fn(i, scratch);
            }
        }
        catch (...)
        {
            std::lock_guard<std::mutex> lock(exceptionMutex);
            if (!firstException) firstException = std::current_exception();
            next.store(end, std::memory_order_relaxed);
        }
    };

    // Use the calling thread as one worker to reduce thread-launch overhead.
    std::vector<std::thread> workers;
    workers.reserve(static_cast<std::size_t>(workerCount - 1u));
    ScopedThreadJoin joinWorkers(workers);
    for (unsigned int i = 1u; i < workerCount; ++i) workers.emplace_back(worker);
    worker();
    joinWorkers.join();
    if (firstException) std::rethrow_exception(firstException);
}

// Item-only wrapper; scratch-aware loops above construct their
// temporary containers once per worker and keep capacity across queue items.
template <class Fn>
static void parallelForDynamic(
    std::size_t begin,
    std::size_t end,
    int requestedThreadCount,
    const Fn& fn,
    std::size_t chunkSize = 1u,
    std::size_t minItemsPerThread = 16u)
{
    parallelForDynamicWithScratch(
        begin, end, requestedThreadCount, [] { return 0; },
        [&](std::size_t i, int&) { fn(i); }, chunkSize, minItemsPerThread);
}

// Small symmetric 3x3 eigensolver shared by PCA bindings and the common
// one-tetrahedron constructor.
struct SymmetricEigen3
{
    std::array<double, 3> values{};
    std::array<Vec3, 3> vectors{};
};

// Diagonalizes a symmetric 3x3 matrix with Jacobi rotations [GolubVanLoan2013].
inline bool jacobiEigenDecomposition3(
    const double input[3][3],
    SymmetricEigen3& eigen)
{
    double a[3][3] = {
        { input[0][0], input[0][1], input[0][2] },
        { input[1][0], input[1][1], input[1][2] },
        { input[2][0], input[2][1], input[2][2] }
    };
    double v[3][3] = {
        { 1.0, 0.0, 0.0 },
        { 0.0, 1.0, 0.0 },
        { 0.0, 0.0, 1.0 }
    };

    for (int iteration = 0; iteration < 64; ++iteration)
    {
        int p = 0;
        int q = 1;
        double maximumOffDiagonal = std::fabs(a[0][1]);
        if (std::fabs(a[0][2]) > maximumOffDiagonal)
        {
            p = 0;
            q = 2;
            maximumOffDiagonal = std::fabs(a[0][2]);
        }
        if (std::fabs(a[1][2]) > maximumOffDiagonal)
        {
            p = 1;
            q = 2;
            maximumOffDiagonal = std::fabs(a[1][2]);
        }

        const double diagonalScale =
            std::fabs(a[0][0]) + std::fabs(a[1][1]) + std::fabs(a[2][2]) + 1.0;
        if (maximumOffDiagonal <= 1.0e-14 * diagonalScale) break;

        const double app = a[p][p];
        const double aqq = a[q][q];
        const double apq = a[p][q];
        if (std::fabs(apq) <= 1.0e-300) continue;

        const double tau = (aqq - app) / (2.0 * apq);
        const double t = (tau >= 0.0 ? 1.0 : -1.0) /
            (std::fabs(tau) + std::sqrt(1.0 + tau * tau));
        const double cosine = 1.0 / std::sqrt(1.0 + t * t);
        const double sine = t * cosine;

        for (int k = 0; k < 3; ++k)
        {
            if (k == p || k == q) continue;
            const double akp = a[k][p];
            const double akq = a[k][q];
            a[k][p] = a[p][k] = cosine * akp - sine * akq;
            a[k][q] = a[q][k] = sine * akp + cosine * akq;
        }

        a[p][p] = cosine * cosine * app - 2.0 * sine * cosine * apq + sine * sine * aqq;
        a[q][q] = sine * sine * app + 2.0 * sine * cosine * apq + cosine * cosine * aqq;
        a[p][q] = a[q][p] = 0.0;

        for (int k = 0; k < 3; ++k)
        {
            const double vkp = v[k][p];
            const double vkq = v[k][q];
            v[k][p] = cosine * vkp - sine * vkq;
            v[k][q] = sine * vkp + cosine * vkq;
        }
    }

    std::array<double, 3> rawValues = { a[0][0], a[1][1], a[2][2] };
    std::array<Vec3, 3> rawVectors = {
        Vec3(v[0][0], v[1][0], v[2][0]),
        Vec3(v[0][1], v[1][1], v[2][1]),
        Vec3(v[0][2], v[1][2], v[2][2])
    };
    for (int i = 0; i < 3; ++i)
    {
        if (!std::isfinite(rawValues[static_cast<std::size_t>(i)]) ||
            !isFinite(rawVectors[static_cast<std::size_t>(i)]) ||
            !normalizeInPlace(rawVectors[static_cast<std::size_t>(i)]))
        {
            return false;
        }
    }

    std::array<int, 3> order = { 0, 1, 2 };
    std::sort(order.begin(), order.end(), [&](int lhs, int rhs)
    {
        return rawValues[static_cast<std::size_t>(lhs)] >
            rawValues[static_cast<std::size_t>(rhs)];
    });
    for (int i = 0; i < 3; ++i)
    {
        const int source = order[static_cast<std::size_t>(i)];
        eigen.values[static_cast<std::size_t>(i)] = rawValues[static_cast<std::size_t>(source)];
        eigen.vectors[static_cast<std::size_t>(i)] = rawVectors[static_cast<std::size_t>(source)];
    }
    if (dot(cross(eigen.vectors[0], eigen.vectors[1]), eigen.vectors[2]) < 0.0)
        eigen.vectors[2] = eigen.vectors[2] * -1.0;
    return true;
}

// Shared controls for sphere, PCA-aligned, and optimized containing-tetrahedron construction.
struct BoundingTetOptions
{
    SingleTetConstructionMethod method = SingleTetConstructionMethod::Optimize;
    bool constrainBaseFaceToMinimumYPlane = false;
    bool shrinkVertices = false;
    int shrinkPasses = 3;
    double containmentTolerance = 0.0; // 0 selects a scale-relative tolerance.
};

// Support-plane representation of a containing tetrahedron and its measured volume.
struct BoundingTetResult
{
    std::array<Vec3, 4> vertices{};
    std::array<Vec3, 4> outwardNormals{};
    std::array<double, 4> planeOffsets{};
    double volume = 0.0;
};

// Evaluates a 3x3 determinant used by support-plane intersection solves.
inline double boundingTetDeterminant(const Vec3& a, const Vec3& b, const Vec3& c)
{
    return dot(a, cross(b, c));
}

// Intersects three support planes by solving their 3x3 row system.
inline bool solveBoundingTetPlaneIntersection(
    const Vec3& row0,
    const Vec3& row1,
    const Vec3& row2,
    const Vec3& rhs,
    Vec3& result)
{
    const Vec3 column0(row0.x, row1.x, row2.x);
    const Vec3 column1(row0.y, row1.y, row2.y);
    const Vec3 column2(row0.z, row1.z, row2.z);
    const double determinant = boundingTetDeterminant(column0, column1, column2);
    if (!std::isfinite(determinant) || std::fabs(determinant) <= 1.0e-14) return false;

    result = Vec3(
        boundingTetDeterminant(rhs, column1, column2) / determinant,
        boundingTetDeterminant(column0, rhs, column2) / determinant,
        boundingTetDeterminant(column0, column1, rhs) / determinant);
    return isFinite(result);
}

// Returns the positive geometric volume of a tetrahedron.
inline double boundingTetVolume(const std::array<Vec3, 4>& vertices)
{
    return std::fabs(signedTetVolume6(
        vertices[0], vertices[1], vertices[2], vertices[3])) / 6.0;
}

// Builds outward face planes and volume data from four candidate vertices.
inline BoundingTetResult makeBoundingTetFromVertices(
    const std::array<Vec3, 4>& vertices)
{
    BoundingTetResult result;
    result.vertices = vertices;
    const Vec3 center = (vertices[0] + vertices[1] + vertices[2] + vertices[3]) * 0.25;

    for (int oppositeVertex = 0; oppositeVertex < 4; ++oppositeVertex)
    {
        int faceVertices[3];
        int count = 0;
        for (int vertex = 0; vertex < 4; ++vertex)
            if (vertex != oppositeVertex) faceVertices[count++] = vertex;

        Vec3 normal = cross(
            vertices[static_cast<std::size_t>(faceVertices[1])] -
                vertices[static_cast<std::size_t>(faceVertices[0])],
            vertices[static_cast<std::size_t>(faceVertices[2])] -
                vertices[static_cast<std::size_t>(faceVertices[0])]);
        if (!normalizeInPlace(normal))
            throw std::runtime_error("Single-tetrahedron construction produced a degenerate face");
        if (dot(normal, center - vertices[static_cast<std::size_t>(faceVertices[0])]) > 0.0)
            normal = normal * -1.0;

        result.outwardNormals[static_cast<std::size_t>(oppositeVertex)] = normal;
        result.planeOffsets[static_cast<std::size_t>(oppositeVertex)] =
            dot(normal, vertices[static_cast<std::size_t>(faceVertices[0])]);
    }

    result.volume = boundingTetVolume(vertices);
    if (!std::isfinite(result.volume) || result.volume <= 0.0)
        throw std::runtime_error("Single-tetrahedron construction produced zero volume");
    return result;
}

// Reconstructs tetrahedron vertices from four support planes.
inline bool makeBoundingTetFromPlanes(
    const std::array<Vec3, 4>& normals,
    const std::array<double, 4>& offsets,
    BoundingTetResult& result)
{
    std::array<Vec3, 4> vertices{};
    for (int oppositeVertex = 0; oppositeVertex < 4; ++oppositeVertex)
    {
        int planes[3];
        int count = 0;
        for (int plane = 0; plane < 4; ++plane)
            if (plane != oppositeVertex) planes[count++] = plane;

        if (!solveBoundingTetPlaneIntersection(
                normals[static_cast<std::size_t>(planes[0])],
                normals[static_cast<std::size_t>(planes[1])],
                normals[static_cast<std::size_t>(planes[2])],
                Vec3(
                    offsets[static_cast<std::size_t>(planes[0])],
                    offsets[static_cast<std::size_t>(planes[1])],
                    offsets[static_cast<std::size_t>(planes[2])]),
                vertices[static_cast<std::size_t>(oppositeVertex)]))
        {
            return false;
        }
    }

    try
    {
        result = makeBoundingTetFromVertices(vertices);
    }
    catch (const std::exception&)
    {
        return false;
    }
    return true;
}

// Returns the four unit face normals of a regular tetrahedron.
inline std::array<Vec3, 4> regularBoundingTetNormals()
{
    std::array<Vec3, 4> normals = {
        Vec3( 1.0,  1.0,  1.0),
        Vec3( 1.0, -1.0, -1.0),
        Vec3(-1.0,  1.0, -1.0),
        Vec3(-1.0, -1.0,  1.0)
    };
    for (Vec3& normal : normals)
    {
        if (!normalizeInPlace(normal))
            throw std::runtime_error("Failed to normalize the regular tetrahedron normal pattern");
    }
    return normals;
}

// Places one support plane per normal so all source points lie inside.
inline std::array<double, 4> boundingTetSupportOffsets(
    const std::vector<Vec3>& points,
    const std::array<Vec3, 4>& normals,
    double padding)
{
    std::array<double, 4> offsets = {
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity(),
        -std::numeric_limits<double>::infinity()
    };
    for (const Vec3& point : points)
    {
        for (int plane = 0; plane < 4; ++plane)
        {
            offsets[static_cast<std::size_t>(plane)] = std::max(
                offsets[static_cast<std::size_t>(plane)],
                dot(normals[static_cast<std::size_t>(plane)], point));
        }
    }
    for (double& offset : offsets) offset += padding;
    return offsets;
}

// Returns the world-axis basis used by the unaligned orientation search.
inline std::array<Vec3, 3> identityBoundingTetBasis()
{
    return {
        Vec3(1.0, 0.0, 0.0),
        Vec3(0.0, 1.0, 0.0),
        Vec3(0.0, 0.0, 1.0)
    };
}

// Fits a PCA basis to the source point cloud [Pearson1901] [Hotelling1933].
inline std::array<Vec3, 3> boundingTetPcaBasis(const std::vector<Vec3>& points)
{
    if (points.size() < 3u) return identityBoundingTetBasis();

    Vec3 centroid;
    for (const Vec3& point : points) centroid += point;
    centroid = centroid / static_cast<double>(points.size());

    double covariance[3][3] = {
        { 0.0, 0.0, 0.0 },
        { 0.0, 0.0, 0.0 },
        { 0.0, 0.0, 0.0 }
    };
    for (const Vec3& point : points)
    {
        const Vec3 delta = point - centroid;
        covariance[0][0] += delta.x * delta.x;
        covariance[0][1] += delta.x * delta.y;
        covariance[0][2] += delta.x * delta.z;
        covariance[1][1] += delta.y * delta.y;
        covariance[1][2] += delta.y * delta.z;
        covariance[2][2] += delta.z * delta.z;
    }
    const double inverseCount = 1.0 / static_cast<double>(points.size());
    covariance[0][0] *= inverseCount;
    covariance[0][1] *= inverseCount;
    covariance[0][2] *= inverseCount;
    covariance[1][1] *= inverseCount;
    covariance[1][2] *= inverseCount;
    covariance[2][2] *= inverseCount;
    covariance[1][0] = covariance[0][1];
    covariance[2][0] = covariance[0][2];
    covariance[2][1] = covariance[1][2];

    SymmetricEigen3 eigen;
    if (!jacobiEigenDecomposition3(covariance, eigen))
        return identityBoundingTetBasis();

    Vec3 axis0 = eigen.vectors[0];
    Vec3 axis1 = eigen.vectors[1] - axis0 * dot(axis0, eigen.vectors[1]);
    if (!normalizeInPlace(axis0)) axis0 = Vec3(1.0, 0.0, 0.0);
    if (!normalizeInPlace(axis1))
    {
        const Vec3 helper = std::fabs(axis0.x) < 0.9
            ? Vec3(1.0, 0.0, 0.0)
            : Vec3(0.0, 1.0, 0.0);
        axis1 = helper - axis0 * dot(axis0, helper);
        if (!normalizeInPlace(axis1)) axis1 = Vec3(0.0, 1.0, 0.0);
    }
    Vec3 axis2 = cross(axis0, axis1);
    if (!normalizeInPlace(axis2)) axis2 = Vec3(0.0, 0.0, 1.0);
    return { axis0, axis1, axis2 };
}

// Applies an XYZ Euler rotation to a candidate regular-tet normal.
inline Vec3 rotateBoundingTetVectorXYZ(
    const Vec3& vector,
    const std::array<double, 3>& angles)
{
    const double cx = std::cos(angles[0]);
    const double sx = std::sin(angles[0]);
    const double cy = std::cos(angles[1]);
    const double sy = std::sin(angles[1]);
    const double cz = std::cos(angles[2]);
    const double sz = std::sin(angles[2]);

    Vec3 result(vector.x, cx * vector.y - sx * vector.z, sx * vector.y + cx * vector.z);
    result = Vec3(cy * result.x + sy * result.z, result.y, -sy * result.x + cy * result.z);
    return Vec3(cz * result.x - sz * result.y, sz * result.x + cz * result.y, result.z);
}

// Maps a local vector through a three-column world-space basis.
inline Vec3 applyBoundingTetBasis(
    const std::array<Vec3, 3>& basis,
    const Vec3& local)
{
    return basis[0] * local.x + basis[1] * local.y + basis[2] * local.z;
}

// Builds the minimum support tetrahedron for one candidate orientation.
inline bool makeBoundingTetForOrientation(
    const std::vector<Vec3>& points,
    const std::array<Vec3, 3>& basis,
    const std::array<double, 3>& angles,
    double supportPadding,
    BoundingTetResult& result)
{
    std::array<Vec3, 4> normals = regularBoundingTetNormals();
    for (Vec3& normal : normals)
    {
        normal = applyBoundingTetBasis(basis, rotateBoundingTetVectorXYZ(normal, angles));
        if (!normalizeInPlace(normal)) return false;
    }
    return makeBoundingTetFromPlanes(
        normals,
        boundingTetSupportOffsets(points, normals, supportPadding),
        result);
}

// Returns candidate tetrahedron volume, or infinity for a degenerate orientation.
inline double boundingTetOrientationObjective(
    const std::vector<Vec3>& points,
    const std::array<Vec3, 3>& basis,
    const std::array<double, 3>& angles,
    double supportPadding)
{
    BoundingTetResult candidate;
    return makeBoundingTetForOrientation(points, basis, angles, supportPadding, candidate)
        ? candidate.volume
        : std::numeric_limits<double>::infinity();
}

// Minimizes support-tetrahedron volume with a deterministic 3D Nelder-Mead search [NelderMead1965].
inline std::array<double, 3> optimizeBoundingTetOrientation(
    const std::vector<Vec3>& points,
    const std::array<Vec3, 3>& basis,
    const std::array<double, 3>& start,
    double supportPadding,
    double& bestValue)
{
    // One vertex of the Nelder-Mead simplex: three Euler angles plus objective value.
    struct Node
    {
        std::array<double, 3> position{};
        double value = 0.0;
    };

    auto evaluate = [&](const std::array<double, 3>& position)
    {
        return boundingTetOrientationObjective(points, basis, position, supportPadding);
    };
    auto addScaled = [](const std::array<double, 3>& a, const std::array<double, 3>& b, double scale)
    {
        return std::array<double, 3>{
            a[0] + scale * b[0],
            a[1] + scale * b[1],
            a[2] + scale * b[2]
        };
    };
    auto subtract = [](const std::array<double, 3>& a, const std::array<double, 3>& b)
    {
        return std::array<double, 3>{ a[0] - b[0], a[1] - b[1], a[2] - b[2] };
    };

    constexpr double initialStep = 0.25;
    constexpr double reflection = 1.0;
    constexpr double expansion = 2.0;
    constexpr double contraction = 0.5;
    constexpr double shrink = 0.5;

    std::array<Node, 4> simplex{};
    simplex[0] = { start, evaluate(start) };
    simplex[1].position = { start[0] + initialStep, start[1], start[2] };
    simplex[2].position = { start[0], start[1] + initialStep, start[2] };
    simplex[3].position = { start[0], start[1], start[2] + initialStep };
    for (int i = 1; i < 4; ++i)
        simplex[static_cast<std::size_t>(i)].value = evaluate(simplex[static_cast<std::size_t>(i)].position);

    for (int iteration = 0; iteration < 220; ++iteration)
    {
        std::sort(simplex.begin(), simplex.end(), [](const Node& lhs, const Node& rhs)
        {
            return lhs.value < rhs.value;
        });
        double spread = 0.0;
        for (int i = 1; i < 4; ++i)
            spread = std::max(spread, std::fabs(simplex[static_cast<std::size_t>(i)].value - simplex[0].value));
        if (spread < 1.0e-10) break;

        std::array<double, 3> centroid{};
        for (int i = 0; i < 3; ++i)
        {
            centroid[0] += simplex[static_cast<std::size_t>(i)].position[0];
            centroid[1] += simplex[static_cast<std::size_t>(i)].position[1];
            centroid[2] += simplex[static_cast<std::size_t>(i)].position[2];
        }
        for (double& component : centroid) component /= 3.0;

        const std::array<double, 3> reflected = addScaled(
            centroid,
            subtract(centroid, simplex[3].position),
            reflection);
        const double reflectedValue = evaluate(reflected);

        if (reflectedValue < simplex[0].value)
        {
            const std::array<double, 3> expanded = addScaled(
                centroid,
                subtract(reflected, centroid),
                expansion);
            const double expandedValue = evaluate(expanded);
            simplex[3] = expandedValue < reflectedValue
                ? Node{ expanded, expandedValue }
                : Node{ reflected, reflectedValue };
            continue;
        }
        if (reflectedValue < simplex[2].value)
        {
            simplex[3] = { reflected, reflectedValue };
            continue;
        }

        bool shrinkSimplex = false;
        if (reflectedValue < simplex[3].value)
        {
            const std::array<double, 3> contracted = addScaled(
                centroid,
                subtract(reflected, centroid),
                contraction);
            const double contractedValue = evaluate(contracted);
            if (contractedValue <= reflectedValue)
                simplex[3] = { contracted, contractedValue };
            else
                shrinkSimplex = true;
        }
        else
        {
            const std::array<double, 3> contracted = addScaled(
                centroid,
                subtract(simplex[3].position, centroid),
                -contraction);
            const double contractedValue = evaluate(contracted);
            if (contractedValue < simplex[3].value)
                simplex[3] = { contracted, contractedValue };
            else
                shrinkSimplex = true;
        }

        if (shrinkSimplex)
        {
            for (int i = 1; i < 4; ++i)
            {
                for (int component = 0; component < 3; ++component)
                {
                    simplex[static_cast<std::size_t>(i)].position[static_cast<std::size_t>(component)] =
                        simplex[0].position[static_cast<std::size_t>(component)] + shrink *
                        (simplex[static_cast<std::size_t>(i)].position[static_cast<std::size_t>(component)] -
                         simplex[0].position[static_cast<std::size_t>(component)]);
                }
                simplex[static_cast<std::size_t>(i)].value =
                    evaluate(simplex[static_cast<std::size_t>(i)].position);
            }
        }
    }

    std::sort(simplex.begin(), simplex.end(), [](const Node& lhs, const Node& rhs)
    {
        return lhs.value < rhs.value;
    });
    bestValue = simplex[0].value;
    return simplex[0].position;
}

// Forward declaration used by constrained grow/shrink helpers below.
inline bool boundingTetContainsAllPoints(
    const std::vector<Vec3>& points,
    const BoundingTetResult& tetrahedron,
    double tolerance);

// Returns the four outward normals of a regular tetrahedron whose base face is
// horizontal. Plane 0 is the fixed minimum-Y base plane; planes 1..3 are the
// three side faces, rotated by yaw around world Y.
inline std::array<Vec3, 4> minimumYBaseBoundingTetNormals(double yaw)
{
    constexpr double oneThird = 1.0 / 3.0;
    constexpr double horizontalLength = 0.94280904158206336587; // 2*sqrt(2)/3
    constexpr double twoPiOverThree = 2.09439510239319549231;

    std::array<Vec3, 4> normals{};
    normals[0] = Vec3(0.0, -1.0, 0.0);
    for (int side = 0; side < 3; ++side)
    {
        const double angle = yaw + static_cast<double>(side) * twoPiOverThree;
        normals[static_cast<std::size_t>(side + 1)] = Vec3(
            horizontalLength * std::cos(angle),
            oneThird,
            horizontalLength * std::sin(angle));
    }
    return normals;
}

// Wraps yaw to the unique 120-degree period of the horizontal base triangle.
inline double normalizeMinimumYBaseYaw(double yaw)
{
    constexpr double period = 2.09439510239319549231;
    yaw = std::fmod(yaw, period);
    return yaw < 0.0 ? yaw + period : yaw;
}

// Fits a principal direction in the source XZ projection. Only yaw remains free
// once the base face is constrained to the horizontal minimum-Y plane.
inline double minimumYBasePcaYaw(const std::vector<Vec3>& points)
{
    if (points.size() < 2u) return 0.0;

    double meanX = 0.0;
    double meanZ = 0.0;
    for (const Vec3& point : points)
    {
        meanX += point.x;
        meanZ += point.z;
    }
    const double inverseCount = 1.0 / static_cast<double>(points.size());
    meanX *= inverseCount;
    meanZ *= inverseCount;

    double covarianceXX = 0.0;
    double covarianceXZ = 0.0;
    double covarianceZZ = 0.0;
    for (const Vec3& point : points)
    {
        const double x = point.x - meanX;
        const double z = point.z - meanZ;
        covarianceXX += x * x;
        covarianceXZ += x * z;
        covarianceZZ += z * z;
    }
    if (!(covarianceXX + covarianceZZ > 1.0e-30)) return 0.0;
    return normalizeMinimumYBaseYaw(
        0.5 * std::atan2(2.0 * covarianceXZ, covarianceXX - covarianceZZ));
}

// Builds the tight support tetrahedron for one horizontal-base yaw. The base
// support offset is deliberately not padded: its three vertices must remain at
// the exact minimum source Y coordinate requested by the caller.
inline bool makeMinimumYBaseBoundingTetForYaw(
    const std::vector<Vec3>& points,
    double yaw,
    double sideSupportPadding,
    BoundingTetResult& result)
{
    if (points.empty()) return false;

    double minimumY = std::numeric_limits<double>::infinity();
    for (const Vec3& point : points) minimumY = std::min(minimumY, point.y);

    const std::array<Vec3, 4> normals = minimumYBaseBoundingTetNormals(
        normalizeMinimumYBaseYaw(yaw));
    std::array<double, 4> offsets = boundingTetSupportOffsets(
        points,
        normals,
        sideSupportPadding);
    offsets[0] = -minimumY;

    if (!makeBoundingTetFromPlanes(normals, offsets, result)) return false;

    // Plane 0 is opposite vertex 0, so vertices 1..3 form the base face.
    std::array<Vec3, 4> vertices = result.vertices;
    for (int baseVertex = 1; baseVertex < 4; ++baseVertex)
        vertices[static_cast<std::size_t>(baseVertex)].y = minimumY;
    try
    {
        result = makeBoundingTetFromVertices(vertices);
    }
    catch (const std::exception&)
    {
        return false;
    }
    return result.vertices[0].y > minimumY && result.outwardNormals[0].y < -0.999999;
}

// Evaluates one constrained yaw for the minimum-volume Optimize policy.
inline double minimumYBaseBoundingTetObjective(
    const std::vector<Vec3>& points,
    double yaw,
    double sideSupportPadding)
{
    BoundingTetResult candidate;
    return makeMinimumYBaseBoundingTetForYaw(
        points,
        yaw,
        sideSupportPadding,
        candidate)
        ? candidate.volume
        : std::numeric_limits<double>::infinity();
}

// Searches the only remaining orientation degree of freedom after fixing the
// base face: yaw around world Y. A full-period deterministic sweep handles the
// non-smooth support maxima, followed by a local golden-section refinement [Kiefer1953].
inline double optimizeMinimumYBaseBoundingTetYaw(
    const std::vector<Vec3>& points,
    double sideSupportPadding)
{
    constexpr double period = 2.09439510239319549231;
    constexpr int sampleCount = 96;
    const double sampleStep = period / static_cast<double>(sampleCount);

    int bestSample = 0;
    double bestValue = std::numeric_limits<double>::infinity();
    for (int sample = 0; sample < sampleCount; ++sample)
    {
        const double yaw = static_cast<double>(sample) * sampleStep;
        const double value = minimumYBaseBoundingTetObjective(
            points,
            yaw,
            sideSupportPadding);
        if (value < bestValue)
        {
            bestValue = value;
            bestSample = sample;
        }
    }

    double left = static_cast<double>(bestSample) * sampleStep - sampleStep;
    double right = static_cast<double>(bestSample) * sampleStep + sampleStep;
    constexpr double inverseGoldenRatio = 0.61803398874989484820;
    double x1 = right - inverseGoldenRatio * (right - left);
    double x2 = left + inverseGoldenRatio * (right - left);
    double f1 = minimumYBaseBoundingTetObjective(
        points,
        normalizeMinimumYBaseYaw(x1),
        sideSupportPadding);
    double f2 = minimumYBaseBoundingTetObjective(
        points,
        normalizeMinimumYBaseYaw(x2),
        sideSupportPadding);

    for (int iteration = 0; iteration < 48; ++iteration)
    {
        if (f1 <= f2)
        {
            right = x2;
            x2 = x1;
            f2 = f1;
            x1 = right - inverseGoldenRatio * (right - left);
            f1 = minimumYBaseBoundingTetObjective(
                points,
                normalizeMinimumYBaseYaw(x1),
                sideSupportPadding);
        }
        else
        {
            left = x1;
            x1 = x2;
            f1 = f2;
            x2 = left + inverseGoldenRatio * (right - left);
            f2 = minimumYBaseBoundingTetObjective(
                points,
                normalizeMinimumYBaseYaw(x2),
                sideSupportPadding);
        }
    }

    const double refinedYaw = normalizeMinimumYBaseYaw(
        f1 <= f2 ? x1 : x2);
    const double refinedValue = std::min(f1, f2);
    return refinedValue < bestValue
        ? refinedYaw
        : normalizeMinimumYBaseYaw(static_cast<double>(bestSample) * sampleStep);
}

// Chooses the horizontal-base yaw according to the public single-tet method.
// Sphere is the fastest canonical orientation, Pca aligns to the projected
// source covariance, and Optimize searches yaw for minimum support volume.
inline BoundingTetResult makeMinimumYBaseBoundingTet(
    const std::vector<Vec3>& points,
    SingleTetConstructionMethod method,
    double sideSupportPadding)
{
    double yaw = 0.0;
    if (method == SingleTetConstructionMethod::Pca)
        yaw = minimumYBasePcaYaw(points);
    else if (method == SingleTetConstructionMethod::Optimize)
        yaw = optimizeMinimumYBaseBoundingTetYaw(points, sideSupportPadding);

    BoundingTetResult result;
    if (!makeMinimumYBaseBoundingTetForYaw(
            points,
            yaw,
            sideSupportPadding,
            result))
    {
        throw std::runtime_error(
            "Minimum-Y single-tetrahedron construction could not form a valid horizontal-base tetrahedron");
    }
    return result;
}

// Scales a constrained tetrahedron about the base centroid. This keeps the base
// face at minimumY while expanding or contracting both footprint and height.
inline BoundingTetResult scaleMinimumYBaseBoundingTet(
    const BoundingTetResult& input,
    double scale,
    double minimumY)
{
    Vec3 baseCenter =
        (input.vertices[1] + input.vertices[2] + input.vertices[3]) / 3.0;
    baseCenter.y = minimumY;

    std::array<Vec3, 4> vertices{};
    vertices[0] = baseCenter + (input.vertices[0] - baseCenter) * scale;
    for (int baseVertex = 1; baseVertex < 4; ++baseVertex)
    {
        vertices[static_cast<std::size_t>(baseVertex)] = baseCenter +
            (input.vertices[static_cast<std::size_t>(baseVertex)] - baseCenter) * scale;
        vertices[static_cast<std::size_t>(baseVertex)].y = minimumY;
    }
    return makeBoundingTetFromVertices(vertices);
}

// Repairs numerical containment without moving the constrained base plane.
inline BoundingTetResult growMinimumYBaseBoundingTetToContainPoints(
    const BoundingTetResult& input,
    const std::vector<Vec3>& points,
    double minimumY,
    double tolerance)
{
    if (boundingTetContainsAllPoints(points, input, tolerance)) return input;

    double lower = 1.0;
    double upper = 1.0;
    BoundingTetResult candidate = input;
    for (int iteration = 0; iteration < 32; ++iteration)
    {
        candidate = scaleMinimumYBaseBoundingTet(input, upper, minimumY);
        if (boundingTetContainsAllPoints(points, candidate, tolerance)) break;
        lower = upper;
        upper *= 2.0;
    }
    if (!boundingTetContainsAllPoints(points, candidate, tolerance)) return candidate;

    for (int iteration = 0; iteration < 64; ++iteration)
    {
        const double middle = 0.5 * (lower + upper);
        candidate = scaleMinimumYBaseBoundingTet(input, middle, minimumY);
        if (boundingTetContainsAllPoints(points, candidate, tolerance)) upper = middle;
        else lower = middle;
    }
    return scaleMinimumYBaseBoundingTet(input, upper, minimumY);
}

// Performs the optional vertex-shrink pass while preserving the horizontal
// base. Base vertices move only in XZ; the apex moves toward the base centroid.
inline BoundingTetResult shrinkMinimumYBaseBoundingTetToContainPoints(
    const BoundingTetResult& input,
    const std::vector<Vec3>& points,
    int passes,
    double minimumY,
    double tolerance)
{
    BoundingTetResult best = input;
    for (int pass = 0; pass < std::max(1, passes); ++pass)
    {
        bool changed = false;
        for (int vertex = 0; vertex < 4; ++vertex)
        {
            Vec3 baseCenter =
                (best.vertices[1] + best.vertices[2] + best.vertices[3]) / 3.0;
            baseCenter.y = minimumY;
            const Vec3 target = baseCenter;

            double lower = 0.0;
            double upper = 1.0;
            for (int iteration = 0; iteration < 48; ++iteration)
            {
                const double middle = 0.5 * (lower + upper);
                std::array<Vec3, 4> trial = best.vertices;
                trial[static_cast<std::size_t>(vertex)] = target +
                    (best.vertices[static_cast<std::size_t>(vertex)] - target) * middle;
                if (vertex != 0) trial[static_cast<std::size_t>(vertex)].y = minimumY;

                bool valid = false;
                try
                {
                    const BoundingTetResult candidate = makeBoundingTetFromVertices(trial);
                    valid = boundingTetContainsAllPoints(points, candidate, tolerance);
                }
                catch (const std::exception&)
                {
                    valid = false;
                }
                if (valid) upper = middle;
                else lower = middle;
            }

            if (upper < 1.0 - 1.0e-9)
            {
                std::array<Vec3, 4> trial = best.vertices;
                trial[static_cast<std::size_t>(vertex)] = target +
                    (best.vertices[static_cast<std::size_t>(vertex)] - target) * upper;
                if (vertex != 0) trial[static_cast<std::size_t>(vertex)].y = minimumY;
                try
                {
                    const BoundingTetResult candidate = makeBoundingTetFromVertices(trial);
                    if (candidate.volume < best.volume &&
                        boundingTetContainsAllPoints(points, candidate, tolerance))
                    {
                        best = candidate;
                        changed = true;
                    }
                }
                catch (const std::exception&)
                {
                    // The binary-search endpoint can be numerically degenerate;
                    // leave this vertex unchanged and continue with the others.
                }
            }
        }
        if (!changed) break;
    }
    return best;
}

// Tests every source point against the four outward support planes.
inline bool boundingTetContainsAllPoints(
    const std::vector<Vec3>& points,
    const BoundingTetResult& tetrahedron,
    double tolerance)
{
    for (const Vec3& point : points)
    {
        for (int plane = 0; plane < 4; ++plane)
        {
            if (dot(tetrahedron.outwardNormals[static_cast<std::size_t>(plane)], point) >
                tetrahedron.planeOffsets[static_cast<std::size_t>(plane)] + tolerance)
            {
                return false;
            }
        }
    }
    return true;
}

// Uniformly scales a containing tetrahedron about its centroid.
inline BoundingTetResult scaleBoundingTetAboutCenter(
    const BoundingTetResult& input,
    double scale)
{
    const Vec3 center =
        (input.vertices[0] + input.vertices[1] + input.vertices[2] + input.vertices[3]) * 0.25;
    std::array<Vec3, 4> vertices{};
    for (int i = 0; i < 4; ++i)
    {
        vertices[static_cast<std::size_t>(i)] = center +
            (input.vertices[static_cast<std::size_t>(i)] - center) * scale;
    }
    return makeBoundingTetFromVertices(vertices);
}

// Grows a candidate just enough to contain every source point.
inline BoundingTetResult growBoundingTetToContainPoints(
    const BoundingTetResult& input,
    const std::vector<Vec3>& points,
    double tolerance)
{
    if (boundingTetContainsAllPoints(points, input, tolerance)) return input;

    double lower = 1.0;
    double upper = 1.0;
    BoundingTetResult candidate = input;
    for (int iteration = 0; iteration < 32; ++iteration)
    {
        candidate = scaleBoundingTetAboutCenter(input, upper);
        if (boundingTetContainsAllPoints(points, candidate, tolerance)) break;
        lower = upper;
        upper *= 2.0;
    }
    if (!boundingTetContainsAllPoints(points, candidate, tolerance)) return candidate;

    for (int iteration = 0; iteration < 64; ++iteration)
    {
        const double middle = 0.5 * (lower + upper);
        candidate = scaleBoundingTetAboutCenter(input, middle);
        if (boundingTetContainsAllPoints(points, candidate, tolerance)) upper = middle;
        else lower = middle;
    }
    return scaleBoundingTetAboutCenter(input, upper);
}

// Conservatively moves each tetrahedron vertex inward while preserving containment.
inline BoundingTetResult shrinkBoundingTetToContainPoints(
    const BoundingTetResult& input,
    const std::vector<Vec3>& points,
    int passes,
    double tolerance)
{
    BoundingTetResult best = input;
    const Vec3 center =
        (input.vertices[0] + input.vertices[1] + input.vertices[2] + input.vertices[3]) * 0.25;

    for (int pass = 0; pass < std::max(1, passes); ++pass)
    {
        bool changed = false;
        for (int vertex = 0; vertex < 4; ++vertex)
        {
            double lower = 0.0;
            double upper = 1.0;
            for (int iteration = 0; iteration < 48; ++iteration)
            {
                const double middle = 0.5 * (lower + upper);
                std::array<Vec3, 4> trial = best.vertices;
                trial[static_cast<std::size_t>(vertex)] = center +
                    (best.vertices[static_cast<std::size_t>(vertex)] - center) * middle;
                const BoundingTetResult candidate = makeBoundingTetFromVertices(trial);
                if (boundingTetContainsAllPoints(points, candidate, tolerance)) upper = middle;
                else lower = middle;
            }

            if (upper < 1.0 - 1.0e-9)
            {
                std::array<Vec3, 4> trial = best.vertices;
                trial[static_cast<std::size_t>(vertex)] = center +
                    (best.vertices[static_cast<std::size_t>(vertex)] - center) * upper;
                const BoundingTetResult candidate = makeBoundingTetFromVertices(trial);
                if (candidate.volume < best.volume &&
                    boundingTetContainsAllPoints(points, candidate, tolerance))
                {
                    best = candidate;
                    changed = true;
                }
            }
        }
        if (!changed) break;
    }
    return best;
}

// Builds a fast regular tetrahedron from the point-cloud bounding sphere.
inline BoundingTetResult makeSphereBoundingTet(const std::vector<Vec3>& points)
{
    AABB bounds;
    for (const Vec3& point : points) bounds.expand(point);
    const Vec3 center = (bounds.min + bounds.max) * 0.5;
    const double diagonal = std::max(norm(bounds.extent()), 1.0e-12);
    double radius = 0.0;
    for (const Vec3& point : points) radius = std::max(radius, norm(point - center));
    radius = std::max(radius, std::max(diagonal * 1.0e-9, 1.0e-9));

    return makeBoundingTetFromVertices({
        center + Vec3( radius,  radius,  radius),
        center + Vec3( radius, -radius, -radius),
        center + Vec3(-radius,  radius, -radius),
        center + Vec3(-radius, -radius,  radius)
    });
}

// Builds a PCA-aligned or orientation-optimized support tetrahedron.
inline BoundingTetResult makeSupportBoundingTet(
    const std::vector<Vec3>& points,
    SingleTetConstructionMethod method,
    double supportPadding)
{
    const std::array<Vec3, 3> identity = identityBoundingTetBasis();
    const std::array<Vec3, 3> pca = boundingTetPcaBasis(points);

    if (method == SingleTetConstructionMethod::Pca)
    {
        BoundingTetResult result;
        return makeBoundingTetForOrientation(points, pca, { 0.0, 0.0, 0.0 }, supportPadding, result)
            ? result
            : makeSphereBoundingTet(points);
    }

    const std::array<std::array<double, 3>, 8> starts = {{
        {{ 0.0, 0.0, 0.0 }},
        {{ 0.35, 0.0, 0.0 }},
        {{ 0.0, 0.35, 0.0 }},
        {{ 0.0, 0.0, 0.35 }},
        {{ 0.45, 0.30, 0.15 }},
        {{ -0.40, 0.25, -0.20 }},
        {{ 0.60, -0.50, 0.40 }},
        {{ -0.55, -0.20, 0.35 }}
    }};
    const std::array<std::array<Vec3, 3>, 2> bases = {{ identity, pca }};

    double bestVolume = std::numeric_limits<double>::infinity();
    std::array<Vec3, 3> bestBasis = identity;
    std::array<double, 3> bestAngles{};
    for (const std::array<Vec3, 3>& basis : bases)
    {
        for (const std::array<double, 3>& start : starts)
        {
            double value = std::numeric_limits<double>::infinity();
            const std::array<double, 3> angles = optimizeBoundingTetOrientation(
                points,
                basis,
                start,
                supportPadding,
                value);
            if (value < bestVolume)
            {
                bestVolume = value;
                bestBasis = basis;
                bestAngles = angles;
            }
        }
    }

    BoundingTetResult result;
    return makeBoundingTetForOrientation(points, bestBasis, bestAngles, supportPadding, result)
        ? result
        : makeSphereBoundingTet(points);
}

// Dispatches the selected single-tetrahedron method and applies containment repair.
inline BoundingTetResult buildBoundingTetrahedron(
    const std::vector<Vec3>& points,
    const BoundingTetOptions& options)
{
    if (points.empty())
        throw std::runtime_error("Single-tetrahedron construction requires at least one point");
    if (options.shrinkPasses < 1)
        throw std::runtime_error("Single-tetrahedron shrinkPasses must be at least one");
    if (options.containmentTolerance < 0.0)
        throw std::runtime_error("Single-tetrahedron containment tolerance must be non-negative");

    AABB bounds;
    for (const Vec3& point : points)
    {
        if (!isFinite(point))
            throw std::runtime_error("Single-tetrahedron input contains a non-finite point");
        bounds.expand(point);
    }
    const double diagonal = std::max(norm(bounds.extent()), 1.0e-12);
    const double tolerance = options.containmentTolerance > 0.0
        ? options.containmentTolerance
        : std::max(1.0e-10, diagonal * 1.0e-9);
    const double supportPadding = std::max(tolerance, diagonal * 1.0e-9);

    BoundingTetResult result;
    if (options.constrainBaseFaceToMinimumYPlane)
    {
        const double minimumY = bounds.min.y;
        result = makeMinimumYBaseBoundingTet(
            points,
            options.method,
            supportPadding);
        result = growMinimumYBaseBoundingTetToContainPoints(
            result,
            points,
            minimumY,
            tolerance);
        if (options.shrinkVertices)
        {
            result = shrinkMinimumYBaseBoundingTetToContainPoints(
                result,
                points,
                options.shrinkPasses,
                minimumY,
                tolerance);
            result = growMinimumYBaseBoundingTetToContainPoints(
                result,
                points,
                minimumY,
                tolerance);
        }

        // Reassert the exact public contract after all numerical repair steps.
        std::array<Vec3, 4> vertices = result.vertices;
        for (int baseVertex = 1; baseVertex < 4; ++baseVertex)
            vertices[static_cast<std::size_t>(baseVertex)].y = minimumY;
        result = makeBoundingTetFromVertices(vertices);
        if (!boundingTetContainsAllPoints(points, result, tolerance))
        {
            result = growMinimumYBaseBoundingTetToContainPoints(
                result,
                points,
                minimumY,
                tolerance);
        }
        if (result.vertices[0].y <= minimumY || result.outwardNormals[0].y > -0.999999)
        {
            throw std::runtime_error(
                "Minimum-Y single-tetrahedron construction did not preserve its horizontal base face");
        }
    }
    else
    {
        result = options.method == SingleTetConstructionMethod::Sphere
            ? makeSphereBoundingTet(points)
            : makeSupportBoundingTet(points, options.method, supportPadding);
        result = growBoundingTetToContainPoints(result, points, tolerance);
        if (options.shrinkVertices)
        {
            result = shrinkBoundingTetToContainPoints(
                result,
                points,
                options.shrinkPasses,
                tolerance);
            result = growBoundingTetToContainPoints(result, points, tolerance);
        }
    }

    if (!boundingTetContainsAllPoints(points, result, tolerance))
        throw std::runtime_error("Single-tetrahedron construction failed to contain the source point set");
    return result;
}

} // namespace core

// =============================================================================
// Shared deformation-region topology repair
// =============================================================================
// This CPU-only stage is used by both public builders.  It deliberately owns no
// animation format: callers supply sampled source positions and, optionally,
// sparse per-source-vertex feature weights (bone weights on the skinned path).
// All topology decisions are made from exact positive-area triangle/tet clips.
namespace region_separation
{
using core::AABB;
using core::IndexTet;
using core::Vec3;

struct FeatureWeight
{
    int id = -1;
    double weight = 0.0;
};

struct Input
{
    std::vector<Vec3> cageVertices;
    std::vector<IndexTet> cageTets;
    std::vector<Vec3> sourceRestPositions;
    std::vector<int> sourceTriangleIndices;
    std::vector<std::vector<Vec3>> sourceMotionFrames;
    std::vector<std::vector<FeatureWeight>> sourceVertexFeatures;
    // Optional parent table for feature IDs. Direct parent/child feature
    // domains are retained as articulated joint collars; sibling branches
    // remain eligible for separation. Empty applies no hierarchy constraint.
    std::vector<int> featureParentIndices;
    DeformationRegionSeparationOptions options;
    int threadCount = 0;
};

struct Output
{
    std::vector<Vec3> cageVertices;
    std::vector<IndexTet> cageTets;
    // Triangle IDs below address Input::sourceTriangleIndices / 3.
    std::vector<std::vector<int>> tetSourceTriangles;
    // Exact ownership plus one current full-index-shared face-neighbor halo.
    // This is the allowlist used by augmented clipping; it deliberately does
    // not grow transitively through a globally reconnected cage component.
    std::vector<std::vector<int>> tetClippingSourceTriangles;
    std::vector<std::vector<int>> vertexSourceTriangles;
    std::vector<int> tetRegions;
    std::vector<int> vertexRegions;
    // Root in the pre-cut cage vertex domain for every current vertex.
    std::vector<int> vertexSplitRoots;
    std::vector<DeformationRegionCutFace> cutFaces;
    DeformationRegionSeparationStats stats;
};

struct Plane
{
    Vec3 point;
    Vec3 insideNormal;
};

struct FaceKey
{
    std::array<std::uint32_t, 3> vertices{};

    FaceKey() = default;
    FaceKey(std::uint32_t a, std::uint32_t b, std::uint32_t c)
        : vertices{{ a, b, c }}
    {
        std::sort(vertices.begin(), vertices.end());
    }

    bool operator<(const FaceKey& rhs) const { return vertices < rhs.vertices; }
};

struct EdgeKey
{
    std::uint32_t a = 0;
    std::uint32_t b = 0;

    EdgeKey() = default;
    EdgeKey(std::uint32_t aa, std::uint32_t bb)
    {
        if (aa <= bb) { a = aa; b = bb; }
        else { a = bb; b = aa; }
    }

    bool operator<(const EdgeKey& rhs) const
    {
        return a < rhs.a || (a == rhs.a && b < rhs.b);
    }
    bool operator==(const EdgeKey& rhs) const { return a == rhs.a && b == rhs.b; }
};

struct CellKey
{
    long long x = 0;
    long long y = 0;
    long long z = 0;

    bool operator<(const CellKey& rhs) const
    {
        if (x != rhs.x) return x < rhs.x;
        if (y != rhs.y) return y < rhs.y;
        return z < rhs.z;
    }
};

using Matrix3 = std::array<double, 9>;

struct SourceClipVertex
{
    Vec3 position;
    std::array<double, 3> barycentric{};
};

struct SourceClipFanTriangle
{
    std::array<std::array<double, 3>, 3> barycentric{};
    double area = 0.0;
};

struct SourceTriangleClip
{
    double area = 0.0;
    std::array<double, 3> meanBarycentric{};
    std::vector<SourceClipFanTriangle> fanTriangles;
};

struct Patch
{
    std::vector<int> triangles;
    double area = 0.0;
    Vec3 restCentroid;
    std::vector<Vec3> frameCentroids;
    std::vector<FeatureWeight> features;

    // Area integrals over the actual clipped source polygons.  A common rigid
    // transform maps these moments exactly, including for planar patches; the
    // pairwise classifier uses them for a weighted best-fit rigid residual.
    Matrix3 restSecondMoment{}; // integral(rest * rest^T dA)
    std::vector<Matrix3> frameRestCrossMoments; // integral(frame * rest^T dA)
    std::vector<Matrix3> frameSecondMoments; // integral(frame * frame^T dA)
};

struct TetInfo
{
    std::vector<int> sourceTriangles;
    std::vector<SourceTriangleClip> sourceTriangleClips;
    std::vector<Patch> patches;
    bool mixed = false;
};

struct Analysis
{
    std::vector<TetInfo> tets;
    std::size_t mixedTetCount = 0u;
};

static void validateInput(const Input& input)
{
    const DeformationRegionSeparationOptions& o = input.options;
    if (o.maxRefinementPasses < 0)
        throw std::runtime_error("Deformation-region maxRefinementPasses must be non-negative.");
    if (!std::isfinite(o.minEdgeLength) || o.minEdgeLength < 0.0 ||
        !std::isfinite(o.motionThreshold) || o.motionThreshold < 0.0 ||
        !std::isfinite(o.sourceWeldTolerance) || o.sourceWeldTolerance < 0.0 ||
        !std::isfinite(o.sourceWeldMotionTolerance) || o.sourceWeldMotionTolerance < 0.0)
    {
        throw std::runtime_error("Deformation-region distance options must be finite and non-negative.");
    }
    if (!std::isfinite(o.featureOverlapThreshold) || o.featureOverlapThreshold < 0.0 ||
        o.featureOverlapThreshold > 1.0)
    {
        throw std::runtime_error("Deformation-region featureOverlapThreshold must be in [0,1].");
    }
    if (!std::isfinite(o.minPatchAreaFraction) || o.minPatchAreaFraction < 0.0 ||
        o.minPatchAreaFraction > 1.0)
    {
        throw std::runtime_error("Deformation-region minPatchAreaFraction must be in [0,1].");
    }
    if (o.maxMotionSamples < 0 || o.maxMotionSamples == 1)
        throw std::runtime_error("Deformation-region maxMotionSamples must be 0 or at least 2.");
    if (input.threadCount < 0)
        throw std::runtime_error("Deformation-region thread count must be non-negative.");
    if ((input.sourceTriangleIndices.size() % 3u) != 0u)
        throw std::runtime_error("Deformation-region source triangle index count must be divisible by three.");
    if (input.sourceRestPositions.empty() || input.sourceTriangleIndices.empty())
        throw std::runtime_error("Deformation-region separation requires a non-empty source surface.");
    if (input.cageVertices.empty() || input.cageTets.empty())
        throw std::runtime_error("Deformation-region separation requires a non-empty tetrahedral cage.");

    for (int index : input.sourceTriangleIndices)
    {
        if (index < 0 || static_cast<std::size_t>(index) >= input.sourceRestPositions.size())
            throw std::runtime_error("Deformation-region source triangle references an invalid vertex.");
    }
    for (const IndexTet& tet : input.cageTets)
    {
        for (std::uint32_t index : tet.v)
        {
            if (static_cast<std::size_t>(index) >= input.cageVertices.size())
                throw std::runtime_error("Deformation-region tetrahedron references an invalid cage vertex.");
        }
    }
    for (const std::vector<Vec3>& frame : input.sourceMotionFrames)
    {
        if (frame.size() != input.sourceRestPositions.size())
            throw std::runtime_error("Deformation-region motion-frame vertex count does not match the source mesh.");
    }
    if (!input.sourceVertexFeatures.empty() &&
        input.sourceVertexFeatures.size() != input.sourceRestPositions.size())
    {
        throw std::runtime_error("Deformation-region source feature count does not match the source mesh.");
    }
    for (std::size_t feature = 0; feature < input.featureParentIndices.size(); ++feature)
    {
        const int parent = input.featureParentIndices[feature];
        if (parent < -1 ||
            (parent >= 0 && static_cast<std::size_t>(parent) >=
                input.featureParentIndices.size()) ||
            parent == static_cast<int>(feature))
        {
            throw std::runtime_error(
                "Deformation-region feature parent table contains an invalid parent.");
        }
    }
}

static AABB boundsOf(const std::vector<Vec3>& positions)
{
    AABB bounds;
    for (const Vec3& p : positions)
    {
        if (!core::isFinite(p))
            throw std::runtime_error("Deformation-region input contains a non-finite position.");
        bounds.expand(p);
    }
    return bounds;
}

static bool makeTetPlanes(
    const IndexTet& tet,
    const std::vector<Vec3>& vertices,
    std::array<Plane, 4>& planes)
{
    static const int faces[4][3] = {
        { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 }
    };
    for (int face = 0; face < 4; ++face)
    {
        const Vec3& a = vertices[tet.v[static_cast<std::size_t>(faces[face][0])]];
        const Vec3& b = vertices[tet.v[static_cast<std::size_t>(faces[face][1])]];
        const Vec3& c = vertices[tet.v[static_cast<std::size_t>(faces[face][2])]];
        const Vec3& inside = vertices[tet.v[static_cast<std::size_t>(face)]];
        Vec3 normal = core::cross(b - a, c - a);
        if (!core::normalizeInPlace(normal)) return false;
        if (core::dot(normal, inside - a) < 0.0) normal = normal * -1.0;
        planes[static_cast<std::size_t>(face)] = Plane{ a, normal };
    }
    return true;
}

static AABB tetBounds(const IndexTet& tet, const std::vector<Vec3>& vertices)
{
    AABB bounds;
    for (std::uint32_t index : tet.v) bounds.expand(vertices[index]);
    return bounds;
}

template<class Source>
static bool clipSourceTriangle(
    int triangle,
    const Source& input,
    const std::array<Plane, 4>& planes,
    double epsilon,
    std::vector<SourceClipVertex>& polygon,
    std::vector<SourceClipVertex>& scratch,
    SourceTriangleClip& clip)
{
    const std::size_t base = static_cast<std::size_t>(triangle) * 3u;
    const Vec3& a = input.sourceRestPositions[
        static_cast<std::size_t>(input.sourceTriangleIndices[base + 0u])];
    const Vec3& b = input.sourceRestPositions[
        static_cast<std::size_t>(input.sourceTriangleIndices[base + 1u])];
    const Vec3& c = input.sourceRestPositions[
        static_cast<std::size_t>(input.sourceTriangleIndices[base + 2u])];
    const SourceClipVertex va{ a, {{ 1.0, 0.0, 0.0 }} };
    const SourceClipVertex vb{ b, {{ 0.0, 1.0, 0.0 }} };
    const SourceClipVertex vc{ c, {{ 0.0, 0.0, 1.0 }} };
    if (!core::clipTriangleToHalfSpaces(
            va, vb, vc, planes, epsilon,
            [](const Plane& plane, const SourceClipVertex& vertex)
            {
                return core::dot(
                    plane.insideNormal, vertex.position - plane.point);
            },
            [](const SourceClipVertex& x, const SourceClipVertex& y, double t)
            {
                SourceClipVertex result;
                result.position = x.position + (y.position - x.position) * t;
                for (int component = 0; component < 3; ++component)
                {
                    result.barycentric[static_cast<std::size_t>(component)] =
                        x.barycentric[static_cast<std::size_t>(component)] +
                        (y.barycentric[static_cast<std::size_t>(component)] -
                         x.barycentric[static_cast<std::size_t>(component)]) * t;
                }
                return result;
            },
            polygon, scratch))
    {
        clip = SourceTriangleClip();
        return false;
    }

    clip = SourceTriangleClip();
    clip.fanTriangles.reserve(polygon.size() > 2u ? polygon.size() - 2u : 0u);
    for (std::size_t fan = 1u; fan + 1u < polygon.size(); ++fan)
    {
        const SourceClipVertex* corners[3] = {
            &polygon.front(), &polygon[fan], &polygon[fan + 1u]
        };
        const double area = 0.5 * core::norm(core::cross(
            corners[1]->position - corners[0]->position,
            corners[2]->position - corners[0]->position));
        if (!std::isfinite(area) || !(area > 0.0)) continue;

        SourceClipFanTriangle clippedFan;
        clippedFan.area = area;
        for (int corner = 0; corner < 3; ++corner)
        {
            clippedFan.barycentric[static_cast<std::size_t>(corner)] =
                corners[corner]->barycentric;
            for (int component = 0; component < 3; ++component)
            {
                clip.meanBarycentric[static_cast<std::size_t>(component)] +=
                    area * corners[corner]->barycentric[
                        static_cast<std::size_t>(component)] / 3.0;
            }
        }
        clip.area += area;
        clip.fanTriangles.push_back(std::move(clippedFan));
    }
    if (!std::isfinite(clip.area) || !(clip.area > 0.0))
    {
        clip = SourceTriangleClip();
        return false;
    }
    for (double& component : clip.meanBarycentric) component /= clip.area;
    return true;
}

static std::vector<AABB> sourceTriangleBounds(const Input& input)
{
    const std::size_t triangleCount = input.sourceTriangleIndices.size() / 3u;
    std::vector<AABB> bounds(triangleCount);
    for (std::size_t triangle = 0; triangle < triangleCount; ++triangle)
    {
        for (int corner = 0; corner < 3; ++corner)
        {
            const int index = input.sourceTriangleIndices[triangle * 3u + static_cast<std::size_t>(corner)];
            bounds[triangle].expand(input.sourceRestPositions[static_cast<std::size_t>(index)]);
        }
    }
    return bounds;
}

template<class Source>
static bool trajectoriesMatch(
    std::size_t a,
    std::size_t b,
    const Source& input,
    double positionToleranceSquared,
    double motionToleranceSquared)
{
    if (core::norm2(input.sourceRestPositions[a] - input.sourceRestPositions[b]) >
        positionToleranceSquared)
    {
        return false;
    }
    for (const std::vector<Vec3>& frame : input.sourceMotionFrames)
    {
        if (core::norm2(frame[a] - frame[b]) > motionToleranceSquared) return false;
    }
    return true;
}

template<class Source>
static std::vector<int> weldSourceVertices(
    const Source& input,
    double positionTolerance,
    double motionTolerance,
    std::size_t& weldedVertexCount)
{
    const AABB bounds = boundsOf(input.sourceRestPositions);
    const double cellSize = std::max(positionTolerance, 1.0e-30);
    const double positionToleranceSquared = positionTolerance * positionTolerance;
    const double motionToleranceSquared = motionTolerance * motionTolerance;
    std::map<CellKey, std::vector<int>> cells;
    std::vector<int> representatives;
    std::vector<int> vertexToWeld(input.sourceRestPositions.size(), -1);

    auto cellOf = [&](const Vec3& p)
    {
        return CellKey{
            static_cast<long long>(std::floor((p.x - bounds.min.x) / cellSize)),
            static_cast<long long>(std::floor((p.y - bounds.min.y) / cellSize)),
            static_cast<long long>(std::floor((p.z - bounds.min.z) / cellSize))
        };
    };

    for (std::size_t vertex = 0; vertex < input.sourceRestPositions.size(); ++vertex)
    {
        const CellKey cell = cellOf(input.sourceRestPositions[vertex]);
        int bestWeld = -1;
        for (int dz = -1; dz <= 1; ++dz)
        {
            for (int dy = -1; dy <= 1; ++dy)
            {
                for (int dx = -1; dx <= 1; ++dx)
                {
                    const CellKey neighbor{ cell.x + dx, cell.y + dy, cell.z + dz };
                    const auto found = cells.find(neighbor);
                    if (found == cells.end()) continue;
                    for (int weld : found->second)
                    {
                        const std::size_t representative = static_cast<std::size_t>(
                            representatives[static_cast<std::size_t>(weld)]);
                        if (trajectoriesMatch(
                                vertex, representative, input,
                                positionToleranceSquared, motionToleranceSquared) &&
                            (bestWeld < 0 || weld < bestWeld))
                        {
                            bestWeld = weld;
                        }
                    }
                }
            }
        }

        if (bestWeld < 0)
        {
            bestWeld = static_cast<int>(representatives.size());
            representatives.push_back(static_cast<int>(vertex));
            cells[cell].push_back(bestWeld);
        }
        vertexToWeld[vertex] = bestWeld;
    }
    weldedVertexCount = representatives.size();
    return vertexToWeld;
}

// Topological source continuation must not depend on animated trajectories or
// skinning weights: UV/material seam copies can be authored at the same rest
// position yet legitimately carry slightly different deformation data. Build a
// second, rest-position-only weld map for the hard MUST-LINK seam guard while
// retaining weldSourceVertices() above for motion-patch classification.
template<class Source>
static std::vector<int> weldSourceVerticesByRestPosition(
    const Source& input,
    double positionTolerance)
{
    const AABB bounds = boundsOf(input.sourceRestPositions);
    const double cellSize = std::max(positionTolerance, 1.0e-30);
    const double toleranceSquared = positionTolerance * positionTolerance;
    std::map<CellKey, std::vector<int>> cells;
    std::vector<int> representatives;
    std::vector<int> vertexToWeld(input.sourceRestPositions.size(), -1);

    auto cellOf = [&](const Vec3& p)
    {
        return CellKey{
            static_cast<long long>(std::floor((p.x - bounds.min.x) / cellSize)),
            static_cast<long long>(std::floor((p.y - bounds.min.y) / cellSize)),
            static_cast<long long>(std::floor((p.z - bounds.min.z) / cellSize))
        };
    };

    for (std::size_t vertex = 0; vertex < input.sourceRestPositions.size(); ++vertex)
    {
        const CellKey cell = cellOf(input.sourceRestPositions[vertex]);
        int bestWeld = -1;
        for (int dz = -1; dz <= 1; ++dz)
        {
            for (int dy = -1; dy <= 1; ++dy)
            {
                for (int dx = -1; dx <= 1; ++dx)
                {
                    const CellKey neighbor{ cell.x + dx, cell.y + dy, cell.z + dz };
                    const auto found = cells.find(neighbor);
                    if (found == cells.end()) continue;
                    for (int weld : found->second)
                    {
                        const std::size_t representative = static_cast<std::size_t>(
                            representatives[static_cast<std::size_t>(weld)]);
                        if (core::norm2(
                                input.sourceRestPositions[vertex] -
                                input.sourceRestPositions[representative]) <= toleranceSquared &&
                            (bestWeld < 0 || weld < bestWeld))
                        {
                            bestWeld = weld;
                        }
                    }
                }
            }
        }
        if (bestWeld < 0)
        {
            bestWeld = static_cast<int>(representatives.size());
            representatives.push_back(static_cast<int>(vertex));
            cells[cell].push_back(bestWeld);
        }
        vertexToWeld[vertex] = bestWeld;
    }
    return vertexToWeld;
}

template<class Source>
static std::vector<std::vector<int>> buildTriangleAdjacency(
    const Source& input,
    const std::vector<int>& weldedVertices)
{
    const std::size_t triangleCount = input.sourceTriangleIndices.size() / 3u;
    std::map<std::pair<int, int>, std::vector<int>> edgeTriangles;
    for (std::size_t triangle = 0; triangle < triangleCount; ++triangle)
    {
        int welded[3];
        for (int corner = 0; corner < 3; ++corner)
        {
            const int vertex = input.sourceTriangleIndices[
                triangle * 3u + static_cast<std::size_t>(corner)];
            welded[corner] = weldedVertices[static_cast<std::size_t>(vertex)];
        }
        for (int edge = 0; edge < 3; ++edge)
        {
            int a = welded[edge];
            int b = welded[(edge + 1) % 3];
            if (a == b) continue;
            if (b < a) std::swap(a, b);
            edgeTriangles[std::make_pair(a, b)].push_back(static_cast<int>(triangle));
        }
    }

    std::vector<std::vector<int>> adjacency(triangleCount);
    for (auto& entry : edgeTriangles)
    {
        std::vector<int>& triangles = entry.second;
        std::sort(triangles.begin(), triangles.end());
        triangles.erase(std::unique(triangles.begin(), triangles.end()), triangles.end());
        for (std::size_t i = 0; i < triangles.size(); ++i)
        {
            for (std::size_t j = i + 1u; j < triangles.size(); ++j)
            {
                adjacency[static_cast<std::size_t>(triangles[i])].push_back(triangles[j]);
                adjacency[static_cast<std::size_t>(triangles[j])].push_back(triangles[i]);
            }
        }
    }
    for (std::vector<int>& neighbors : adjacency)
    {
        std::sort(neighbors.begin(), neighbors.end());
        neighbors.erase(std::unique(neighbors.begin(), neighbors.end()), neighbors.end());
    }
    return adjacency;
}

static Vec3 triangleBarycentricPoint(
    int triangle,
    const std::array<double, 3>& barycentric,
    const std::vector<Vec3>& positions,
    const std::vector<int>& indices)
{
    const std::size_t base = static_cast<std::size_t>(triangle) * 3u;
    Vec3 result;
    for (int corner = 0; corner < 3; ++corner)
    {
        result += positions[static_cast<std::size_t>(
            indices[base + static_cast<std::size_t>(corner)])] *
            barycentric[static_cast<std::size_t>(corner)];
    }
    return result;
}

static void addOuterProduct(
    Matrix3& matrix,
    const Vec3& left,
    const Vec3& right,
    double scale)
{
    const double l[3] = { left.x, left.y, left.z };
    const double r[3] = { right.x, right.y, right.z };
    for (int row = 0; row < 3; ++row)
    {
        for (int column = 0; column < 3; ++column)
        {
            matrix[static_cast<std::size_t>(row * 3 + column)] +=
                scale * l[row] * r[column];
        }
    }
}

// Exact integral of left * right^T over a linearly interpolated triangle.
static void addTriangleProductMoment(
    Matrix3& matrix,
    const std::array<Vec3, 3>& left,
    const std::array<Vec3, 3>& right,
    double area)
{
    const Vec3 leftSum = left[0] + left[1] + left[2];
    const Vec3 rightSum = right[0] + right[1] + right[2];
    const double coefficient = area / 12.0;
    addOuterProduct(matrix, leftSum, rightSum, coefficient);
    for (int corner = 0; corner < 3; ++corner)
    {
        addOuterProduct(
            matrix,
            left[static_cast<std::size_t>(corner)],
            right[static_cast<std::size_t>(corner)],
            coefficient);
    }
}

static void normalizeFeatures(std::vector<FeatureWeight>& features)
{
    std::sort(
        features.begin(), features.end(),
        [](const FeatureWeight& a, const FeatureWeight& b) { return a.id < b.id; });
    std::vector<FeatureWeight> compact;
    for (const FeatureWeight& feature : features)
    {
        if (feature.id < 0 || !std::isfinite(feature.weight) || feature.weight <= 0.0) continue;
        if (!compact.empty() && compact.back().id == feature.id)
            compact.back().weight += feature.weight;
        else
            compact.push_back(feature);
    }
    double sum = 0.0;
    for (const FeatureWeight& feature : compact) sum += feature.weight;
    if (sum > 0.0)
    {
        for (FeatureWeight& feature : compact) feature.weight /= sum;
    }
    features.swap(compact);
}

template<class Source>
static Patch makePatch(
    const std::vector<int>& localTriangleIndices,
    const TetInfo& info,
    const Source& input)
{
    Patch patch;
    patch.frameCentroids.assign(input.sourceMotionFrames.size(), Vec3());
    patch.frameRestCrossMoments.assign(
        input.sourceMotionFrames.size(), Matrix3{});
    patch.frameSecondMoments.assign(
        input.sourceMotionFrames.size(), Matrix3{});
    std::vector<FeatureWeight> accumulatedFeatures;
    for (int localIndex : localTriangleIndices)
    {
        const std::size_t local = static_cast<std::size_t>(localIndex);
        const int triangle = info.sourceTriangles[local];
        const SourceTriangleClip& clip = info.sourceTriangleClips[local];
        const double area = clip.area;
        patch.triangles.push_back(triangle);
        patch.area += area;
        patch.restCentroid += triangleBarycentricPoint(
            triangle,
            clip.meanBarycentric,
            input.sourceRestPositions,
            input.sourceTriangleIndices) * area;
        for (std::size_t frame = 0; frame < input.sourceMotionFrames.size(); ++frame)
        {
            patch.frameCentroids[frame] += triangleBarycentricPoint(
                triangle,
                clip.meanBarycentric,
                input.sourceMotionFrames[frame],
                input.sourceTriangleIndices) * area;
        }

        for (const SourceClipFanTriangle& fan : clip.fanTriangles)
        {
            std::array<Vec3, 3> restCorners;
            for (int corner = 0; corner < 3; ++corner)
            {
                restCorners[static_cast<std::size_t>(corner)] =
                    triangleBarycentricPoint(
                        triangle,
                        fan.barycentric[static_cast<std::size_t>(corner)],
                        input.sourceRestPositions,
                        input.sourceTriangleIndices);
            }
            addTriangleProductMoment(
                patch.restSecondMoment,
                restCorners,
                restCorners,
                fan.area);
            for (std::size_t frame = 0;
                 frame < input.sourceMotionFrames.size();
                 ++frame)
            {
                std::array<Vec3, 3> frameCorners;
                for (int corner = 0; corner < 3; ++corner)
                {
                    frameCorners[static_cast<std::size_t>(corner)] =
                        triangleBarycentricPoint(
                            triangle,
                            fan.barycentric[static_cast<std::size_t>(corner)],
                            input.sourceMotionFrames[frame],
                            input.sourceTriangleIndices);
                }
                addTriangleProductMoment(
                    patch.frameRestCrossMoments[frame],
                    frameCorners,
                    restCorners,
                    fan.area);
                addTriangleProductMoment(
                    patch.frameSecondMoments[frame],
                    frameCorners,
                    frameCorners,
                    fan.area);
            }
        }
        if (!input.sourceVertexFeatures.empty())
        {
            const std::size_t base = static_cast<std::size_t>(triangle) * 3u;
            for (int corner = 0; corner < 3; ++corner)
            {
                const int vertex = input.sourceTriangleIndices[base + static_cast<std::size_t>(corner)];
                for (const FeatureWeight& feature :
                     input.sourceVertexFeatures[static_cast<std::size_t>(vertex)])
                {
                    accumulatedFeatures.push_back(
                        FeatureWeight{
                            feature.id,
                            feature.weight * area *
                                clip.meanBarycentric[
                                    static_cast<std::size_t>(corner)] });
                }
            }
        }
    }
    if (patch.area > 0.0)
    {
        patch.restCentroid = patch.restCentroid / patch.area;
        for (Vec3& centroid : patch.frameCentroids) centroid = centroid / patch.area;
    }
    normalizeFeatures(accumulatedFeatures);
    patch.features = std::move(accumulatedFeatures);
    std::sort(patch.triangles.begin(), patch.triangles.end());
    return patch;
}

static double featureOverlap(const Patch& a, const Patch& b)
{
    std::size_t ia = 0u;
    std::size_t ib = 0u;
    double overlap = 0.0;
    while (ia < a.features.size() && ib < b.features.size())
    {
        if (a.features[ia].id < b.features[ib].id) ++ia;
        else if (b.features[ib].id < a.features[ia].id) ++ib;
        else
        {
            overlap += std::min(a.features[ia].weight, b.features[ib].weight);
            ++ia;
            ++ib;
        }
    }
    return overlap;
}

static int dominantPatchFeature(const Patch& patch)
{
    int result = -1;
    double bestWeight = -1.0;
    for (const FeatureWeight& feature : patch.features)
    {
        if (feature.weight > bestWeight ||
            (feature.weight == bestWeight &&
             (result < 0 || feature.id < result)))
        {
            result = feature.id;
            bestWeight = feature.weight;
        }
    }
    return result;
}

static bool directlyRelatedFeatures(
    int a,
    int b,
    const std::vector<int>* featureParents)
{
    if (!featureParents || featureParents->empty() || a < 0 || b < 0)
        return false;
    if (a == b) return true;
    if (static_cast<std::size_t>(a) >= featureParents->size() ||
        static_cast<std::size_t>(b) >= featureParents->size())
        return false;
    return (*featureParents)[static_cast<std::size_t>(a)] == b ||
           (*featureParents)[static_cast<std::size_t>(b)] == a;
}

using Matrix4 = std::array<double, 16>;

static std::array<double, 4> largestSymmetricEigenvector(Matrix4 matrix)
{
    Matrix4 eigenvectors{};
    for (int diagonal = 0; diagonal < 4; ++diagonal)
        eigenvectors[static_cast<std::size_t>(diagonal * 4 + diagonal)] = 1.0;

    for (int iteration = 0; iteration < 64; ++iteration)
    {
        int p = 0;
        int q = 1;
        double largestOffDiagonal = 0.0;
        double diagonalScale = 0.0;
        for (int row = 0; row < 4; ++row)
        {
            diagonalScale = std::max(
                diagonalScale,
                std::fabs(matrix[static_cast<std::size_t>(row * 4 + row)]));
            for (int column = row + 1; column < 4; ++column)
            {
                const double magnitude = std::fabs(
                    matrix[static_cast<std::size_t>(row * 4 + column)]);
                if (magnitude > largestOffDiagonal)
                {
                    largestOffDiagonal = magnitude;
                    p = row;
                    q = column;
                }
            }
        }
        if (largestOffDiagonal <= std::max(1.0e-30, diagonalScale * 1.0e-14))
            break;

        const double app = matrix[static_cast<std::size_t>(p * 4 + p)];
        const double aqq = matrix[static_cast<std::size_t>(q * 4 + q)];
        const double apq = matrix[static_cast<std::size_t>(p * 4 + q)];
        const double angle = 0.5 * std::atan2(2.0 * apq, aqq - app);
        const double cosine = std::cos(angle);
        const double sine = std::sin(angle);

        Matrix4 rotation{};
        for (int diagonal = 0; diagonal < 4; ++diagonal)
            rotation[static_cast<std::size_t>(diagonal * 4 + diagonal)] = 1.0;
        rotation[static_cast<std::size_t>(p * 4 + p)] = cosine;
        rotation[static_cast<std::size_t>(q * 4 + q)] = cosine;
        rotation[static_cast<std::size_t>(p * 4 + q)] = sine;
        rotation[static_cast<std::size_t>(q * 4 + p)] = -sine;

        Matrix4 matrixTimesRotation{};
        Matrix4 rotated{};
        Matrix4 updatedEigenvectors{};
        for (int row = 0; row < 4; ++row)
        {
            for (int column = 0; column < 4; ++column)
            {
                for (int inner = 0; inner < 4; ++inner)
                {
                    matrixTimesRotation[static_cast<std::size_t>(row * 4 + column)] +=
                        matrix[static_cast<std::size_t>(row * 4 + inner)] *
                        rotation[static_cast<std::size_t>(inner * 4 + column)];
                    updatedEigenvectors[static_cast<std::size_t>(row * 4 + column)] +=
                        eigenvectors[static_cast<std::size_t>(row * 4 + inner)] *
                        rotation[static_cast<std::size_t>(inner * 4 + column)];
                }
            }
        }
        for (int row = 0; row < 4; ++row)
        {
            for (int column = 0; column < 4; ++column)
            {
                for (int inner = 0; inner < 4; ++inner)
                {
                    rotated[static_cast<std::size_t>(row * 4 + column)] +=
                        rotation[static_cast<std::size_t>(inner * 4 + row)] *
                        matrixTimesRotation[
                            static_cast<std::size_t>(inner * 4 + column)];
                }
            }
        }
        for (int row = 0; row < 4; ++row)
        {
            for (int column = row + 1; column < 4; ++column)
            {
                const double symmetric = 0.5 * (
                    rotated[static_cast<std::size_t>(row * 4 + column)] +
                    rotated[static_cast<std::size_t>(column * 4 + row)]);
                rotated[static_cast<std::size_t>(row * 4 + column)] = symmetric;
                rotated[static_cast<std::size_t>(column * 4 + row)] = symmetric;
            }
        }
        matrix = rotated;
        eigenvectors = updatedEigenvectors;
    }

    int largest = 0;
    for (int diagonal = 1; diagonal < 4; ++diagonal)
    {
        if (matrix[static_cast<std::size_t>(diagonal * 4 + diagonal)] >
            matrix[static_cast<std::size_t>(largest * 4 + largest)])
        {
            largest = diagonal;
        }
    }
    std::array<double, 4> result{};
    double squaredNorm = 0.0;
    for (int row = 0; row < 4; ++row)
    {
        result[static_cast<std::size_t>(row)] =
            eigenvectors[static_cast<std::size_t>(row * 4 + largest)];
        squaredNorm += result[static_cast<std::size_t>(row)] *
            result[static_cast<std::size_t>(row)];
    }
    if (!(squaredNorm > 1.0e-30) || !std::isfinite(squaredNorm))
        return {{ 1.0, 0.0, 0.0, 0.0 }};
    const double inverseNorm = 1.0 / std::sqrt(squaredNorm);
    for (double& component : result) component *= inverseNorm;
    for (double component : result)
    {
        if (std::fabs(component) <= 1.0e-15) continue;
        if (component < 0.0)
        {
            for (double& value : result) value = -value;
        }
        break;
    }
    return result;
}

static Matrix3 rotationFromQuaternion(const std::array<double, 4>& quaternion)
{
    const double w = quaternion[0];
    const double x = quaternion[1];
    const double y = quaternion[2];
    const double z = quaternion[3];
    return Matrix3{{
        1.0 - 2.0 * (y * y + z * z),
        2.0 * (x * y - w * z),
        2.0 * (x * z + w * y),
        2.0 * (x * y + w * z),
        1.0 - 2.0 * (x * x + z * z),
        2.0 * (y * z - w * x),
        2.0 * (x * z - w * y),
        2.0 * (y * z + w * x),
        1.0 - 2.0 * (x * x + y * y)
    }};
}

static Matrix3 centeredCombinedMoment(
    const Matrix3& momentA,
    const Matrix3& momentB,
    const Vec3& leftMean,
    const Vec3& rightMean,
    double totalArea)
{
    Matrix3 result{};
    for (std::size_t element = 0; element < result.size(); ++element)
        result[element] = (momentA[element] + momentB[element]) / totalArea;
    addOuterProduct(result, leftMean, rightMean, -1.0);
    return result;
}

static double bestFitCommonRigidRms(
    const Patch& a,
    const Patch& b,
    std::size_t frame)
{
    const double totalArea = a.area + b.area;
    if (!(totalArea > 0.0)) return 0.0;
    const Vec3 restMean =
        (a.restCentroid * a.area + b.restCentroid * b.area) / totalArea;
    const Vec3 frameMean =
        (a.frameCentroids[frame] * a.area + b.frameCentroids[frame] * b.area) /
        totalArea;
    const Matrix3 restCovariance = centeredCombinedMoment(
        a.restSecondMoment, b.restSecondMoment,
        restMean, restMean, totalArea);
    const Matrix3 frameCovariance = centeredCombinedMoment(
        a.frameSecondMoments[frame], b.frameSecondMoments[frame],
        frameMean, frameMean, totalArea);
    const Matrix3 frameRestCovariance = centeredCombinedMoment(
        a.frameRestCrossMoments[frame], b.frameRestCrossMoments[frame],
        frameMean, restMean, totalArea);

    // Horn's symmetric quaternion matrix for S = covariance(rest, frame).
    Matrix3 restFrameCovariance{};
    for (int row = 0; row < 3; ++row)
        for (int column = 0; column < 3; ++column)
            restFrameCovariance[static_cast<std::size_t>(row * 3 + column)] =
                frameRestCovariance[static_cast<std::size_t>(column * 3 + row)];
    const double sxx = restFrameCovariance[0];
    const double sxy = restFrameCovariance[1];
    const double sxz = restFrameCovariance[2];
    const double syx = restFrameCovariance[3];
    const double syy = restFrameCovariance[4];
    const double syz = restFrameCovariance[5];
    const double szx = restFrameCovariance[6];
    const double szy = restFrameCovariance[7];
    const double szz = restFrameCovariance[8];
    const Matrix4 horn{{
        sxx + syy + szz, syz - szy, szx - sxz, sxy - syx,
        syz - szy, sxx - syy - szz, sxy + syx, szx + sxz,
        szx - sxz, sxy + syx, -sxx + syy - szz, syz + szy,
        sxy - syx, szx + sxz, syz + szy, -sxx - syy + szz
    }};
    const Matrix3 rotation = rotationFromQuaternion(
        largestSymmetricEigenvector(horn));

    double restVariance = 0.0;
    double frameVariance = 0.0;
    double alignedCross = 0.0;
    for (int row = 0; row < 3; ++row)
    {
        restVariance += restCovariance[static_cast<std::size_t>(row * 3 + row)];
        frameVariance += frameCovariance[static_cast<std::size_t>(row * 3 + row)];
        for (int column = 0; column < 3; ++column)
        {
            alignedCross += rotation[static_cast<std::size_t>(row * 3 + column)] *
                frameRestCovariance[static_cast<std::size_t>(row * 3 + column)];
        }
    }
    const double meanSquaredError = std::max(
        0.0, restVariance + frameVariance - 2.0 * alignedCross);
    return std::sqrt(meanSquaredError);
}

static bool patchesIncompatible(
    const Patch& a,
    const Patch& b,
    double motionThreshold,
    double featureOverlapThreshold,
    const std::vector<int>* featureParents = nullptr)
{
    if (a.frameCentroids.size() != b.frameCentroids.size() ||
        a.frameCentroids.empty() ||
        a.frameRestCrossMoments.size() != a.frameCentroids.size() ||
        b.frameRestCrossMoments.size() != b.frameCentroids.size() ||
        a.frameSecondMoments.size() != a.frameCentroids.size() ||
        b.frameSecondMoments.size() != b.frameCentroids.size())
    {
        return false;
    }
    double maximumRigidResidual = 0.0;
    for (std::size_t frame = 0; frame < a.frameCentroids.size(); ++frame)
    {
        maximumRigidResidual = std::max(
            maximumRigidResidual,
            bestFitCommonRigidRms(a, b, frame));
    }
    if (!(maximumRigidResidual > motionThreshold)) return false;
    if (a.features.empty() || b.features.empty()) return true;
    // A direct parent/child relation is an articulated joint, not an accidental
    // proximity event. Preserve it as a hub/collar. Sibling domains (for
    // example left/right legs) receive no such exemption.
    if (directlyRelatedFeatures(
            dominantPatchFeature(a), dominantPatchFeature(b), featureParents))
    {
        return false;
    }
    return featureOverlap(a, b) < featureOverlapThreshold;
}

template<class Source>
static Analysis analyze(
    const Source& input,
    const std::vector<Vec3>& cageVertices,
    const std::vector<IndexTet>& cageTets,
    const std::vector<std::vector<int>>& triangleAdjacency,
    const core::AabbBvh& triangleBvh,
    double clippingEpsilon,
    double areaEpsilon,
    double motionThreshold)
{
    Analysis result;
    result.tets.resize(cageTets.size());
    core::parallelFor(
        cageTets.size(),
        input.threadCount,
        [&](std::size_t tetIndex)
        {
            const IndexTet& tet = cageTets[tetIndex];
            TetInfo info;
            std::array<Plane, 4> planes;
            if (!makeTetPlanes(tet, cageVertices, planes))
            {
                result.tets[tetIndex] = std::move(info);
                return;
            }
            AABB query = tetBounds(tet, cageVertices);
            query.pad(clippingEpsilon);
            std::vector<int> candidates;
            triangleBvh.queryOverlaps(query, candidates, clippingEpsilon);
            std::sort(candidates.begin(), candidates.end());
            std::vector<SourceClipVertex> polygon;
            std::vector<SourceClipVertex> scratch;
            for (int triangle : candidates)
            {
                SourceTriangleClip clip;
                if (clipSourceTriangle(
                        triangle, input, planes, clippingEpsilon,
                        polygon, scratch, clip) && clip.area > areaEpsilon)
                {
                    info.sourceTriangles.push_back(triangle);
                    info.sourceTriangleClips.push_back(std::move(clip));
                }
            }

            const std::size_t supportCount = info.sourceTriangles.size();
            if (supportCount != 0u)
            {
                std::unordered_map<int, int> localByTriangle;
                localByTriangle.reserve(supportCount * 2u);
                double totalArea = 0.0;
                for (std::size_t local = 0; local < supportCount; ++local)
                {
                    localByTriangle[info.sourceTriangles[local]] = static_cast<int>(local);
                    totalArea += info.sourceTriangleClips[local].area;
                }
                std::vector<unsigned char> visited(supportCount, 0u);
                for (std::size_t seed = 0; seed < supportCount; ++seed)
                {
                    if (visited[seed] != 0u) continue;
                    std::vector<int> component;
                    std::vector<int> stack(1u, static_cast<int>(seed));
                    visited[seed] = 1u;
                    while (!stack.empty())
                    {
                        const int local = stack.back();
                        stack.pop_back();
                        component.push_back(local);
                        const int triangle = info.sourceTriangles[static_cast<std::size_t>(local)];
                        for (int neighbor : triangleAdjacency[static_cast<std::size_t>(triangle)])
                        {
                            const auto found = localByTriangle.find(neighbor);
                            if (found == localByTriangle.end()) continue;
                            const std::size_t neighborLocal = static_cast<std::size_t>(found->second);
                            if (visited[neighborLocal] == 0u)
                            {
                                visited[neighborLocal] = 1u;
                                stack.push_back(found->second);
                            }
                        }
                    }
                    Patch patch = makePatch(component, info, input);
                    if (patch.area + areaEpsilon >=
                        input.options.minPatchAreaFraction * totalArea)
                    {
                        info.patches.push_back(std::move(patch));
                    }
                }
            }

            // The clipped fan barycentrics are needed only while accumulating
            // patch moments.  Do not retain per-fragment polygons in the final
            // Analysis across refinement passes on production meshes.
            std::vector<SourceTriangleClip>().swap(info.sourceTriangleClips);

            for (std::size_t a = 0; a < info.patches.size() && !info.mixed; ++a)
            {
                for (std::size_t b = a + 1u; b < info.patches.size(); ++b)
                {
                    if (patchesIncompatible(
                            info.patches[a], info.patches[b], motionThreshold,
                            input.options.featureOverlapThreshold,
                            input.featureParentIndices.empty()
                                ? nullptr
                                : &input.featureParentIndices))
                    {
                        info.mixed = true;
                        break;
                    }
                }
            }
            result.tets[tetIndex] = std::move(info);
        });
    for (const TetInfo& info : result.tets)
    {
        if (info.mixed) ++result.mixedTetCount;
    }
    return result;
}

static void orientPositive(IndexTet& tet, const std::vector<Vec3>& vertices)
{
    const double volume6 = core::signedTetVolume6(
        vertices[tet.v[0]], vertices[tet.v[1]], vertices[tet.v[2]], vertices[tet.v[3]]);
    if (volume6 < 0.0) std::swap(tet.v[2], tet.v[3]);
}

static void compactUnusedVertices(std::vector<Vec3>& vertices, std::vector<IndexTet>& tets)
{
    std::vector<int> remap(vertices.size(), -1);
    for (const IndexTet& tet : tets)
    {
        for (std::uint32_t index : tet.v) remap[index] = 0;
    }
    std::vector<Vec3> compact;
    compact.reserve(vertices.size());
    for (std::size_t vertex = 0; vertex < vertices.size(); ++vertex)
    {
        if (remap[vertex] < 0) continue;
        remap[vertex] = static_cast<int>(compact.size());
        compact.push_back(vertices[vertex]);
    }
    for (IndexTet& tet : tets)
    {
        for (std::uint32_t& index : tet.v)
            index = static_cast<std::uint32_t>(remap[index]);
    }
    vertices.swap(compact);
}

static void splitMixedTets(
    std::vector<Vec3>& vertices,
    std::vector<IndexTet>& tets,
    const Analysis& analysis,
    double minimumEdgeLength,
    double motionThreshold,
    double featureOverlapThreshold,
    const std::vector<int>* featureParents,
    std::size_t& splitCount)
{
    std::vector<EdgeKey> selectedEdges;
    selectedEdges.reserve(analysis.mixedTetCount);
    for (std::size_t tetIndex = 0; tetIndex < tets.size(); ++tetIndex)
    {
        const IndexTet& tet = tets[tetIndex];
        if (!analysis.tets[tetIndex].mixed) continue;
        Vec3 separationDirection;
        double bestPatchDistanceSquared = -1.0;
        const std::vector<Patch>& patches = analysis.tets[tetIndex].patches;
        for (std::size_t a = 0; a < patches.size(); ++a)
        {
            for (std::size_t b = a + 1u; b < patches.size(); ++b)
            {
                if (!patchesIncompatible(
                        patches[a], patches[b], motionThreshold,
                        featureOverlapThreshold, featureParents))
                {
                    continue;
                }
                const Vec3 delta = patches[b].restCentroid - patches[a].restCentroid;
                const double distanceSquared = core::norm2(delta);
                if (distanceSquared > bestPatchDistanceSquared)
                {
                    bestPatchDistanceSquared = distanceSquared;
                    separationDirection = delta;
                }
            }
        }
        const bool haveSeparationDirection = core::normalizeInPlace(separationDirection);
        bool found = false;
        double bestLengthSquared = -1.0;
        double bestProjectedSpan = -1.0;
        EdgeKey bestEdge;
        for (int a = 0; a < 4; ++a)
        {
            for (int b = a + 1; b < 4; ++b)
            {
                const EdgeKey edge(
                    tet.v[static_cast<std::size_t>(a)],
                    tet.v[static_cast<std::size_t>(b)]);
                const double lengthSquared = core::norm2(
                    vertices[edge.a] - vertices[edge.b]);
                const double projectedSpan = haveSeparationDirection
                    ? std::fabs(core::dot(
                        vertices[edge.a] - vertices[edge.b], separationDirection))
                    : std::sqrt(std::max(0.0, lengthSquared));
                if (!found || projectedSpan > bestProjectedSpan + 1.0e-15 ||
                    (std::fabs(projectedSpan - bestProjectedSpan) <= 1.0e-15 &&
                     (lengthSquared > bestLengthSquared + 1.0e-24 ||
                      (std::fabs(lengthSquared - bestLengthSquared) <= 1.0e-24 &&
                       edge < bestEdge))))
                {
                    found = true;
                    bestLengthSquared = lengthSquared;
                    bestProjectedSpan = projectedSpan;
                    bestEdge = edge;
                }
            }
        }
        if (found && std::sqrt(std::max(0.0, bestLengthSquared)) > minimumEdgeLength)
        {
            selectedEdges.push_back(bestEdge);
            ++splitCount;
        }
    }
    std::sort(selectedEdges.begin(), selectedEdges.end());
    selectedEdges.erase(
        std::unique(selectedEdges.begin(), selectedEdges.end()), selectedEdges.end());
    if (selectedEdges.empty())
    {
        splitCount = 0u;
        return;
    }

    std::map<EdgeKey, std::uint32_t> midpointCache;
    auto midpoint = [&](const EdgeKey& edge)
    {
        const auto found = midpointCache.find(edge);
        if (found != midpointCache.end()) return found->second;
        if (vertices.size() >= static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()))
            throw std::runtime_error("Deformation-region refinement exceeds 32-bit cage indices.");
        const std::uint32_t index = static_cast<std::uint32_t>(vertices.size());
        vertices.push_back((vertices[edge.a] + vertices[edge.b]) * 0.5);
        midpointCache.emplace(edge, index);
        return index;
    };

    // A tet can contain more than one edge selected by neighboring mixed tets.
    // Iterate until no original selected edge remains so all incident tets use
    // the same midpoint and no hanging edge vertex is introduced.
    for (int closurePass = 0; closurePass < 12; ++closurePass)
    {
        bool any = false;
        std::vector<IndexTet> refined;
        refined.reserve(tets.size() + selectedEdges.size());
        for (const IndexTet& tet : tets)
        {
            bool found = false;
            EdgeKey selected;
            double bestLengthSquared = -1.0;
            for (int a = 0; a < 4; ++a)
            {
                for (int b = a + 1; b < 4; ++b)
                {
                    const EdgeKey edge(
                        tet.v[static_cast<std::size_t>(a)],
                        tet.v[static_cast<std::size_t>(b)]);
                    if (!std::binary_search(selectedEdges.begin(), selectedEdges.end(), edge))
                        continue;
                    const double lengthSquared = core::norm2(
                        vertices[edge.a] - vertices[edge.b]);
                    if (!found || lengthSquared > bestLengthSquared + 1.0e-24 ||
                        (std::fabs(lengthSquared - bestLengthSquared) <= 1.0e-24 &&
                         edge < selected))
                    {
                        found = true;
                        selected = edge;
                        bestLengthSquared = lengthSquared;
                    }
                }
            }
            if (!found)
            {
                refined.push_back(tet);
                continue;
            }

            int other[2] = { -1, -1 };
            int otherCount = 0;
            for (int corner = 0; corner < 4; ++corner)
            {
                const std::uint32_t vertex = tet.v[static_cast<std::size_t>(corner)];
                if (vertex != selected.a && vertex != selected.b)
                    other[otherCount++] = corner;
            }
            if (otherCount != 2)
                throw std::runtime_error("Internal deformation-region edge split failure.");
            const std::uint32_t m = midpoint(selected);
            IndexTet first{{
                m,
                tet.v[static_cast<std::size_t>(other[0])],
                tet.v[static_cast<std::size_t>(other[1])],
                selected.a }};
            IndexTet second{{
                m,
                tet.v[static_cast<std::size_t>(other[1])],
                tet.v[static_cast<std::size_t>(other[0])],
                selected.b }};
            orientPositive(first, vertices);
            orientPositive(second, vertices);
            refined.push_back(first);
            refined.push_back(second);
            any = true;
        }
        tets.swap(refined);
        if (!any) break;
        if (closurePass == 11)
            throw std::runtime_error(
                "Deformation-region conforming edge-refinement closure did not converge.");
    }
}

static bool triangleSetsSurfaceAdjacent(
    const std::vector<int>& a,
    const std::vector<int>& b,
    const std::vector<std::vector<int>>& triangleAdjacency)
{
    std::size_t ia = 0u;
    std::size_t ib = 0u;
    while (ia < a.size() && ib < b.size())
    {
        if (a[ia] < b[ib]) ++ia;
        else if (b[ib] < a[ia]) ++ib;
        else return true;
    }
    for (int triangle : a)
    {
        const std::vector<int>& neighbors = triangleAdjacency[static_cast<std::size_t>(triangle)];
        for (int neighbor : neighbors)
        {
            if (std::binary_search(b.begin(), b.end(), neighbor)) return true;
        }
    }
    return false;
}

static const Patch* dominantPatch(const TetInfo& info)
{
    if (info.patches.empty()) return nullptr;
    const Patch* best = &info.patches.front();
    for (const Patch& patch : info.patches)
    {
        if (patch.area > best->area) best = &patch;
    }
    return best;
}

// Returns true only when both tetrahedra have resolved, source-supported
// owners that are locally disconnected on the source surface and move
// incompatibly.  Treating mixed/empty/adjacent support as compatible is
// deliberately conservative: such a tet may bridge a vertex star until more
// refinement supplies unambiguous ownership.
static bool tetSupportsIncompatible(
    const TetInfo& a,
    const TetInfo& b,
    const std::vector<std::vector<int>>& triangleAdjacency,
    double motionThreshold,
    double featureOverlapThreshold,
    const std::vector<int>* featureParents)
{
    if (a.mixed || b.mixed || a.sourceTriangles.empty() || b.sourceTriangles.empty())
        return false;
    if (triangleSetsSurfaceAdjacent(a.sourceTriangles, b.sourceTriangles, triangleAdjacency))
        return false;
    const Patch* patchA = dominantPatch(a);
    const Patch* patchB = dominantPatch(b);
    return patchA && patchB && patchesIncompatible(
        *patchA, *patchB, motionThreshold, featureOverlapThreshold,
        featureParents);
}

static std::map<FaceKey, std::vector<int>> buildFaceIncidence(const std::vector<IndexTet>& tets)
{
    static const int faces[4][3] = {
        { 1, 2, 3 }, { 0, 3, 2 }, { 0, 1, 3 }, { 0, 2, 1 }
    };
    std::map<FaceKey, std::vector<int>> incidence;
    for (std::size_t tetIndex = 0; tetIndex < tets.size(); ++tetIndex)
    {
        const IndexTet& tet = tets[tetIndex];
        for (int face = 0; face < 4; ++face)
        {
            incidence[FaceKey(
                tet.v[static_cast<std::size_t>(faces[face][0])],
                tet.v[static_cast<std::size_t>(faces[face][1])],
                tet.v[static_cast<std::size_t>(faces[face][2])])].push_back(
                    static_cast<int>(tetIndex));
        }
    }
    return incidence;
}

enum class MustLinkFaceKind : unsigned char
{
    None,
    SourceContinuation,
    ConservativeAmbiguous
};

// A source-supported continuation is a hard topological constraint. Mixed or
// empty ownership is also kept conservatively: refinement may not yet have
// supplied enough evidence to prove that opening the shared face is safe.
static MustLinkFaceKind classifyMustLinkFace(
    const TetInfo& a,
    const TetInfo& b,
    const std::vector<std::vector<int>>& sourceContinuationTriangleAdjacency)
{
    if (a.mixed || b.mixed || a.sourceTriangles.empty() || b.sourceTriangles.empty())
        return MustLinkFaceKind::ConservativeAmbiguous;
    if (triangleSetsSurfaceAdjacent(
            a.sourceTriangles, b.sourceTriangles,
            sourceContinuationTriangleAdjacency))
    {
        return MustLinkFaceKind::SourceContinuation;
    }
    return MustLinkFaceKind::None;
}

template<class TetAnalysis>
static std::map<FaceKey, MustLinkFaceKind> buildMustLinkFaces(
    const std::vector<IndexTet>& tets,
    const TetAnalysis& analysis,
    const std::vector<std::vector<int>>& sourceContinuationTriangleAdjacency,
    DeformationRegionSeparationStats& stats,
    bool protectEmptyOwnership = true)
{
    const std::map<FaceKey, std::vector<int>> incidence = buildFaceIncidence(tets);
    std::map<FaceKey, MustLinkFaceKind> result;
    for (const auto& entry : incidence)
    {
        if (entry.second.size() != 2u) continue;
        // A caller that discards empty guard cells can omit their air-only
        // constraints; it must still protect visible contacts separately.
        if (!protectEmptyOwnership &&
            (analysis.tets[static_cast<std::size_t>(entry.second[0])].sourceTriangles.empty() ||
             analysis.tets[static_cast<std::size_t>(entry.second[1])].sourceTriangles.empty())) continue;
        const MustLinkFaceKind kind = classifyMustLinkFace(
            analysis.tets[static_cast<std::size_t>(entry.second[0])],
            analysis.tets[static_cast<std::size_t>(entry.second[1])],
            sourceContinuationTriangleAdjacency);
        if (kind == MustLinkFaceKind::None) continue;
        result.emplace(entry.first, kind);
        if (kind == MustLinkFaceKind::SourceContinuation)
            ++stats.sourceContinuationMustLinkFaceCount;
        else
            ++stats.conservativeMustLinkFaceCount;
    }
    return result;
}

static bool sharedFaceContainingVertex(
    const IndexTet& a,
    const IndexTet& b,
    std::uint32_t vertex,
    FaceKey& face)
{
    std::array<std::uint32_t, 3> common{};
    std::size_t count = 0u;
    bool containsVertex = false;
    for (std::uint32_t av : a.v)
    {
        if (std::find(b.v.begin(), b.v.end(), av) == b.v.end()) continue;
        if (count >= common.size()) return false;
        common[count++] = av;
        containsVertex = containsVertex || av == vertex;
    }
    if (count != 3u || !containsVertex) return false;
    face = FaceKey(common[0], common[1], common[2]);
    return true;
}

static std::vector<FaceKey> selectCutFaces(
    const std::vector<IndexTet>& tets,
    const Analysis& analysis,
    const std::vector<std::vector<int>>& triangleAdjacency,
    double motionThreshold,
    double featureOverlapThreshold,
    const std::vector<int>* featureParents)
{
    const std::map<FaceKey, std::vector<int>> incidence = buildFaceIncidence(tets);
    std::vector<FaceKey> cuts;
    for (const auto& entry : incidence)
    {
        if (entry.second.size() != 2u) continue;
        const TetInfo& a = analysis.tets[static_cast<std::size_t>(entry.second[0])];
        const TetInfo& b = analysis.tets[static_cast<std::size_t>(entry.second[1])];
        if (tetSupportsIncompatible(
                a, b, triangleAdjacency, motionThreshold,
                featureOverlapThreshold, featureParents))
        {
            cuts.push_back(entry.first);
        }
    }
    return cuts;
}

template<class TetAnalysis>
static void splitVertexStarsAcrossIncompatibleContacts(
    std::vector<Vec3>& vertices,
    std::vector<IndexTet>& tets,
    const TetAnalysis& analysis,
    const std::vector<std::vector<int>>& motionTriangleAdjacency,
    const std::map<FaceKey, MustLinkFaceKind>& mustLinkFaces,
    double motionThreshold,
    double featureOverlapThreshold,
    const std::vector<int>* featureParents,
    std::vector<int>& vertexSplitRoots,
    DeformationRegionSeparationStats& stats)
{
    if (analysis.tets.size() != tets.size())
        throw std::runtime_error(
            "Deformation-region contact analysis no longer matches cage topology.");
    const std::vector<IndexTet> preSplitTets = tets;
    if (vertexSplitRoots.empty())
    {
        vertexSplitRoots.resize(vertices.size());
        std::iota(vertexSplitRoots.begin(), vertexSplitRoots.end(), 0);
    }
    if (vertexSplitRoots.size() != vertices.size())
        throw std::runtime_error(
            "Deformation-region split lineage no longer matches cage vertices.");

    std::vector<std::vector<int>> incidentTets(vertices.size());
    for (std::size_t tetIndex = 0; tetIndex < preSplitTets.size(); ++tetIndex)
    {
        for (std::uint32_t vertex : preSplitTets[tetIndex].v)
            incidentTets[vertex].push_back(static_cast<int>(tetIndex));
    }

    const std::size_t originalVertexCount = vertices.size();
    for (std::size_t vertex = 0; vertex < originalVertexCount; ++vertex)
    {
        std::vector<int>& incident = incidentTets[vertex];
        if (incident.size() < 2u) continue;
        std::sort(incident.begin(), incident.end());
        incident.erase(std::unique(incident.begin(), incident.end()), incident.end());

        // Face-only adjacency is insufficient after empty-tet culling: two
        // independently moving occupied regions can touch only at an edge or
        // vertex. Build the complete local cannot-link graph, but collapse hard
        // source-continuation MUST-LINK groups before coloring it. This prevents
        // a bridge tet from being assigned to one side by iteration order and
        // accidentally opening its genuine source-supported face to the other.
        std::vector<std::vector<unsigned char>> cannotLink(
            incident.size(), std::vector<unsigned char>(incident.size(), 0u));
        bool haveCannotLink = false;
        for (std::size_t a = 0; a < incident.size(); ++a)
        {
            const int tetA = incident[a];
            for (std::size_t b = a + 1u; b < incident.size(); ++b)
            {
                const int tetB = incident[b];
                if (tetSupportsIncompatible(
                        analysis.tets[static_cast<std::size_t>(tetA)],
                        analysis.tets[static_cast<std::size_t>(tetB)],
                        motionTriangleAdjacency,
                        motionThreshold,
                        featureOverlapThreshold,
                        featureParents))
                {
                    cannotLink[a][b] = 1u;
                    cannotLink[b][a] = 1u;
                    haveCannotLink = true;
                }
            }
        }
        if (!haveCannotLink) continue;

        std::vector<std::size_t> mustParent(incident.size());
        std::iota(mustParent.begin(), mustParent.end(), 0u);
        auto findMustRoot = [&](std::size_t value)
        {
            std::size_t root = value;
            while (mustParent[root] != root) root = mustParent[root];
            while (mustParent[value] != value)
            {
                const std::size_t next = mustParent[value];
                mustParent[value] = root;
                value = next;
            }
            return root;
        };
        for (std::size_t a = 0; a < incident.size(); ++a)
        {
            for (std::size_t b = a + 1u; b < incident.size(); ++b)
            {
                FaceKey face;
                if (!sharedFaceContainingVertex(
                        preSplitTets[static_cast<std::size_t>(incident[a])],
                        preSplitTets[static_cast<std::size_t>(incident[b])],
                        static_cast<std::uint32_t>(vertex), face) ||
                    mustLinkFaces.find(face) == mustLinkFaces.end())
                {
                    continue;
                }
                std::size_t rootA = findMustRoot(a);
                std::size_t rootB = findMustRoot(b);
                if (rootA != rootB) mustParent[rootB] = rootA;
            }
        }

        std::map<std::size_t, std::size_t> rootToGroup;
        std::vector<std::vector<std::size_t>> groupLocals;
        for (std::size_t local = 0; local < incident.size(); ++local)
        {
            const std::size_t root = findMustRoot(local);
            const auto inserted = rootToGroup.emplace(root, rootToGroup.size());
            if (inserted.second) groupLocals.emplace_back();
            groupLocals[inserted.first->second].push_back(local);
        }

        std::vector<std::vector<unsigned char>> groupCannotLink(
            groupLocals.size(), std::vector<unsigned char>(groupLocals.size(), 0u));
        std::vector<unsigned char> conflictedGroup(groupLocals.size(), 0u);
        for (std::size_t a = 0; a < incident.size(); ++a)
        {
            const std::size_t groupA = rootToGroup[findMustRoot(a)];
            for (std::size_t b = a + 1u; b < incident.size(); ++b)
            {
                if (cannotLink[a][b] == 0u) continue;
                const std::size_t groupB = rootToGroup[findMustRoot(b)];
                if (groupA == groupB)
                {
                    ++stats.unresolvedCannotLinkPairCount;
                    if (conflictedGroup[groupA] == 0u)
                    {
                        conflictedGroup[groupA] = 1u;
                        ++stats.mustLinkConflictCount;
                    }
                }
                else
                {
                    groupCannotLink[groupA][groupB] = 1u;
                    groupCannotLink[groupB][groupA] = 1u;
                }
            }
        }

        // Deterministically color whole MUST-LINK groups. Internal conflicts
        // remain unresolved inside their group by design; breaking that group
        // would be the source-surface cut this safety repair forbids.
        std::vector<std::vector<int>> components;
        std::vector<std::vector<std::size_t>> componentGroups;
        for (std::size_t group = 0; group < groupLocals.size(); ++group)
        {
            std::size_t selectedComponent = components.size();
            for (std::size_t component = 0; component < components.size(); ++component)
            {
                bool compatible = true;
                for (std::size_t member : componentGroups[component])
                {
                    if (groupCannotLink[group][member] != 0u)
                    {
                        compatible = false;
                        break;
                    }
                }
                if (compatible)
                {
                    selectedComponent = component;
                    break;
                }
            }
            if (selectedComponent == components.size())
            {
                components.emplace_back();
                componentGroups.emplace_back();
            }
            componentGroups[selectedComponent].push_back(group);
            for (std::size_t local : groupLocals[group])
                components[selectedComponent].push_back(incident[local]);
        }
        if (components.size() < 2u) continue;
        ++stats.originalVerticesSplit;
        for (std::size_t component = 1u; component < components.size(); ++component)
        {
            if (vertices.size() >= static_cast<std::size_t>(std::numeric_limits<std::uint32_t>::max()))
                throw std::runtime_error("Deformation-region cuts exceed 32-bit cage indices.");
            const std::uint32_t copy = static_cast<std::uint32_t>(vertices.size());
            vertices.push_back(vertices[vertex]);
            vertexSplitRoots.push_back(vertexSplitRoots[vertex]);
            ++stats.splitCopiesCreated;
            for (int tetIndex : components[component])
            {
                IndexTet& tet = tets[static_cast<std::size_t>(tetIndex)];
                for (std::uint32_t& index : tet.v)
                {
                    if (index == vertex) index = copy;
                }
            }
        }
    }
}

static std::array<int, 3> cutSideVerticesForTet(
    const IndexTet& tet,
    const std::array<int, 3>& splitRoots,
    const std::vector<int>& vertexSplitRoots)
{
    std::array<int, 3> result{{ -1, -1, -1 }};
    for (std::size_t rootIndex = 0; rootIndex < splitRoots.size(); ++rootIndex)
    {
        for (std::uint32_t vertex : tet.v)
        {
            if (static_cast<std::size_t>(vertex) >= vertexSplitRoots.size())
                throw std::runtime_error(
                    "Deformation-region cut metadata references missing split lineage.");
            if (vertexSplitRoots[static_cast<std::size_t>(vertex)] == splitRoots[rootIndex])
            {
                result[rootIndex] = static_cast<int>(vertex);
                break;
            }
        }
        if (result[rootIndex] < 0)
            throw std::runtime_error(
                "Deformation-region cut face could not be reconstructed from split lineage.");
    }
    return result;
}

static std::vector<DeformationRegionCutFace> buildCutFaceMetadata(
    const std::vector<FaceKey>& requestedCuts,
    const std::map<FaceKey, std::vector<int>>& preSplitFaceIncidence,
    const std::vector<IndexTet>& finalTets,
    const std::vector<int>& vertexSplitRoots)
{
    std::vector<DeformationRegionCutFace> result;
    result.reserve(requestedCuts.size());
    for (const FaceKey& face : requestedCuts)
    {
        const auto incidence = preSplitFaceIncidence.find(face);
        if (incidence == preSplitFaceIncidence.end() || incidence->second.size() != 2u)
            continue;
        DeformationRegionCutFace cut;
        cut.tetA = incidence->second[0];
        cut.tetB = incidence->second[1];
        for (std::size_t i = 0; i < 3u; ++i)
            cut.splitRootVertices[i] = static_cast<int>(face.vertices[i]);
        cut.tetAVertices = cutSideVerticesForTet(
            finalTets[static_cast<std::size_t>(cut.tetA)],
            cut.splitRootVertices, vertexSplitRoots);
        cut.tetBVertices = cutSideVerticesForTet(
            finalTets[static_cast<std::size_t>(cut.tetB)],
            cut.splitRootVertices, vertexSplitRoots);
        if (cut.tetAVertices != cut.tetBVertices)
            result.push_back(cut);
    }
    return result;
}

// Refreshes side indices after a supported position-only compaction pass. Tet
// order is stable; only vertex indices and positions may have changed.
static void refreshCutFaceMetadata(
    const std::vector<IndexTet>& tets,
    const std::vector<int>& vertexSplitRoots,
    std::vector<DeformationRegionCutFace>& cuts)
{
    for (DeformationRegionCutFace& cut : cuts)
    {
        if (cut.tetA < 0 || cut.tetB < 0 ||
            static_cast<std::size_t>(cut.tetA) >= tets.size() ||
            static_cast<std::size_t>(cut.tetB) >= tets.size())
        {
            throw std::runtime_error(
                "Deformation-region cut metadata no longer matches compacted tet order.");
        }
        cut.tetAVertices = cutSideVerticesForTet(
            tets[static_cast<std::size_t>(cut.tetA)],
            cut.splitRootVertices, vertexSplitRoots);
        cut.tetBVertices = cutSideVerticesForTet(
            tets[static_cast<std::size_t>(cut.tetB)],
            cut.splitRootVertices, vertexSplitRoots);
    }
}

// Builds the non-transitive clipping halo used after separation. Only exact
// full-index-shared face neighbors contribute; a copied cut face therefore
// remains a local ownership boundary even if the same two regions reconnect
// through the torso or another distant part of the cage.
static std::vector<std::vector<int>> buildLocalClippingSourceTriangleDomains(
    const std::vector<IndexTet>& tets,
    const std::vector<std::vector<int>>& exactTetSourceTriangles,
    bool allowEmptyGuards = false)
{
    if (tets.size() != exactTetSourceTriangles.size())
        throw std::runtime_error(
            "Deformation-region exact tet ownership no longer matches cage topology.");
    std::vector<std::vector<int>> domains = exactTetSourceTriangles;
    const std::map<FaceKey, std::vector<int>> incidence = buildFaceIncidence(tets);
    for (const auto& entry : incidence)
    {
        const std::vector<int>& faceTets = entry.second;
        for (std::size_t a = 0; a < faceTets.size(); ++a)
        {
            for (std::size_t b = a + 1u; b < faceTets.size(); ++b)
            {
                std::vector<int>& domainA = domains[static_cast<std::size_t>(faceTets[a])];
                std::vector<int>& domainB = domains[static_cast<std::size_t>(faceTets[b])];
                domainA.insert(
                    domainA.end(),
                    exactTetSourceTriangles[static_cast<std::size_t>(faceTets[b])].begin(),
                    exactTetSourceTriangles[static_cast<std::size_t>(faceTets[b])].end());
                domainB.insert(
                    domainB.end(),
                    exactTetSourceTriangles[static_cast<std::size_t>(faceTets[a])].begin(),
                    exactTetSourceTriangles[static_cast<std::size_t>(faceTets[a])].end());
            }
        }
    }
    for (std::vector<int>& domain : domains)
    {
        std::sort(domain.begin(), domain.end());
        domain.erase(std::unique(domain.begin(), domain.end()), domain.end());
        if (domain.empty() && !allowEmptyGuards)
            throw std::runtime_error(
                "Deformation-region local clipping domain is unexpectedly empty.");
    }
    return domains;
}

class DisjointSet
{
public:
    explicit DisjointSet(std::size_t count) : parent_(count), rank_(count, 0u)
    {
        std::iota(parent_.begin(), parent_.end(), 0);
    }

    int find(int value)
    {
        int& parent = parent_[static_cast<std::size_t>(value)];
        if (parent != value) parent = find(parent);
        return parent;
    }

    void unite(int a, int b)
    {
        a = find(a);
        b = find(b);
        if (a == b) return;
        if (rank_[static_cast<std::size_t>(a)] <
            rank_[static_cast<std::size_t>(b)])
        {
            std::swap(a, b);
        }
        parent_[static_cast<std::size_t>(b)] = a;
        if (rank_[static_cast<std::size_t>(a)] ==
            rank_[static_cast<std::size_t>(b)])
        {
            ++rank_[static_cast<std::size_t>(a)];
        }
    }

private:
    std::vector<int> parent_;
    std::vector<unsigned char> rank_;
};

static void buildRegionsAndVertexDomains(
    const std::vector<IndexTet>& tets,
    std::size_t vertexCount,
    const std::vector<std::vector<int>>& tetSourceTriangles,
    std::vector<int>& tetRegions,
    std::vector<int>& vertexRegions,
    std::vector<std::vector<int>>& vertexSourceTriangles,
    std::size_t& regionCount)
{
    DisjointSet sets(tets.size());
    std::vector<int> firstTetForVertex(vertexCount, -1);
    vertexSourceTriangles.assign(vertexCount, std::vector<int>());
    for (std::size_t tetIndex = 0; tetIndex < tets.size(); ++tetIndex)
    {
        for (std::uint32_t vertex : tets[tetIndex].v)
        {
            int& first = firstTetForVertex[vertex];
            if (first < 0) first = static_cast<int>(tetIndex);
            else sets.unite(first, static_cast<int>(tetIndex));
            std::vector<int>& domain = vertexSourceTriangles[vertex];
            domain.insert(
                domain.end(),
                tetSourceTriangles[tetIndex].begin(),
                tetSourceTriangles[tetIndex].end());
        }
    }
    std::map<int, int> rootToRegion;
    tetRegions.resize(tets.size(), -1);
    for (std::size_t tetIndex = 0; tetIndex < tets.size(); ++tetIndex)
    {
        const int root = sets.find(static_cast<int>(tetIndex));
        auto inserted = rootToRegion.emplace(root, static_cast<int>(rootToRegion.size()));
        tetRegions[tetIndex] = inserted.first->second;
    }
    vertexRegions.assign(vertexCount, -1);
    for (std::size_t vertex = 0; vertex < vertexCount; ++vertex)
    {
        std::vector<int>& domain = vertexSourceTriangles[vertex];
        std::sort(domain.begin(), domain.end());
        domain.erase(std::unique(domain.begin(), domain.end()), domain.end());
        if (firstTetForVertex[vertex] >= 0)
            vertexRegions[vertex] = tetRegions[static_cast<std::size_t>(firstTetForVertex[vertex])];
    }
    regionCount = rootToRegion.size();
}

static Output run(const Input& input)
{
    validateInput(input);
    Output output;
    output.cageVertices = input.cageVertices;
    output.cageTets = input.cageTets;
    output.stats.enabled = input.options.enabled;
    output.stats.sampledMotionFrames = input.sourceMotionFrames.size();
    if (!input.options.enabled)
    {
        return output;
    }

    const AABB sourceBounds = boundsOf(input.sourceRestPositions);
    const double sourceDiagonal = std::max(core::norm(sourceBounds.extent()), 1.0e-12);
    const double weldTolerance = input.options.sourceWeldTolerance > 0.0
        ? input.options.sourceWeldTolerance
        : std::max(sourceDiagonal * 1.0e-8, 1.0e-10);
    const double weldMotionTolerance = input.options.sourceWeldMotionTolerance > 0.0
        ? input.options.sourceWeldMotionTolerance
        : std::max(sourceDiagonal * 1.0e-7, 1.0e-9);
    const double motionThreshold = input.options.motionThreshold > 0.0
        ? input.options.motionThreshold
        : sourceDiagonal * 0.0025;
    const double clippingEpsilon = std::max(sourceDiagonal * 1.0e-10, 1.0e-12);
    const double areaEpsilon = std::max(sourceDiagonal * sourceDiagonal * 1.0e-14, 1.0e-24);
    const double minimumEdgeLength = input.options.minEdgeLength > 0.0
        ? input.options.minEdgeLength
        : sourceDiagonal * 1.0e-7;

    const std::vector<int> motionWeldedVertices = weldSourceVertices(
        input, weldTolerance, weldMotionTolerance, output.stats.sourceWeldedVertexCount);
    const std::vector<std::vector<int>> motionTriangleAdjacency =
        buildTriangleAdjacency(input, motionWeldedVertices);
    const std::vector<int> restWeldedVertices =
        weldSourceVerticesByRestPosition(input, weldTolerance);
    const std::vector<std::vector<int>> sourceContinuationTriangleAdjacency =
        buildTriangleAdjacency(input, restWeldedVertices);
    const core::AabbBvh triangleBvh(sourceTriangleBounds(input));

    Analysis analysis = analyze(
        input, output.cageVertices, output.cageTets,
        motionTriangleAdjacency, triangleBvh,
        clippingEpsilon, areaEpsilon, motionThreshold);
    output.stats.initialMixedTetCount = analysis.mixedTetCount;

    for (int pass = 0; pass < input.options.maxRefinementPasses; ++pass)
    {
        if (analysis.mixedTetCount == 0u) break;
        std::size_t splitCount = 0u;
        splitMixedTets(
            output.cageVertices, output.cageTets, analysis,
            minimumEdgeLength,
            motionThreshold,
            input.options.featureOverlapThreshold,
            input.featureParentIndices.empty()
                ? nullptr
                : &input.featureParentIndices,
            splitCount);
        if (splitCount == 0u) break;
        ++output.stats.refinementPassesExecuted;
        output.stats.mixedTetsSubdivided += splitCount;

        Analysis refinedAnalysis = analyze(
            input, output.cageVertices, output.cageTets,
            motionTriangleAdjacency, triangleBvh,
            clippingEpsilon, areaEpsilon, motionThreshold);
        std::vector<IndexTet> occupiedTets;
        occupiedTets.reserve(output.cageTets.size());
        for (std::size_t tetIndex = 0; tetIndex < output.cageTets.size(); ++tetIndex)
        {
            if (refinedAnalysis.tets[tetIndex].sourceTriangles.empty())
                ++output.stats.emptyChildrenRemoved;
            else
                occupiedTets.push_back(output.cageTets[tetIndex]);
        }
        output.cageTets.swap(occupiedTets);
        compactUnusedVertices(output.cageVertices, output.cageTets);
        analysis = analyze(
            input, output.cageVertices, output.cageTets,
            motionTriangleAdjacency, triangleBvh,
            clippingEpsilon, areaEpsilon, motionThreshold);
    }

    output.stats.finalMixedTetCount = analysis.mixedTetCount;
    const std::map<FaceKey, std::vector<int>> preSplitFaceIncidence =
        buildFaceIncidence(output.cageTets);
    const std::map<FaceKey, MustLinkFaceKind> mustLinkFaces =
        buildMustLinkFaces(
            output.cageTets, analysis,
            sourceContinuationTriangleAdjacency,
            output.stats);
    std::vector<FaceKey> cuts = selectCutFaces(
        output.cageTets, analysis, motionTriangleAdjacency,
        motionThreshold, input.options.featureOverlapThreshold,
        input.featureParentIndices.empty()
            ? nullptr
            : &input.featureParentIndices);
    std::sort(cuts.begin(), cuts.end());
    cuts.erase(std::unique(
        cuts.begin(), cuts.end(),
        [](const FaceKey& a, const FaceKey& b) { return a.vertices == b.vertices; }), cuts.end());
    splitVertexStarsAcrossIncompatibleContacts(
        output.cageVertices,
        output.cageTets,
        analysis,
        motionTriangleAdjacency,
        mustLinkFaces,
        motionThreshold,
        input.options.featureOverlapThreshold,
        input.featureParentIndices.empty()
            ? nullptr
            : &input.featureParentIndices,
        output.vertexSplitRoots,
        output.stats);

    output.cutFaces = buildCutFaceMetadata(
        cuts, preSplitFaceIncidence, output.cageTets, output.vertexSplitRoots);
    output.stats.unsupportedFacesCut = output.cutFaces.size();
    output.stats.cutInterfaceCount = output.cutFaces.size();

    output.tetSourceTriangles.resize(analysis.tets.size());
    for (std::size_t tetIndex = 0; tetIndex < analysis.tets.size(); ++tetIndex)
        output.tetSourceTriangles[tetIndex] = analysis.tets[tetIndex].sourceTriangles;
    output.tetClippingSourceTriangles = buildLocalClippingSourceTriangleDomains(
        output.cageTets, output.tetSourceTriangles);
    for (const std::vector<int>& domain : output.tetClippingSourceTriangles)
        output.stats.localClippingDomainTriangleReferenceCount += domain.size();
    buildRegionsAndVertexDomains(
        output.cageTets, output.cageVertices.size(), output.tetSourceTriangles,
        output.tetRegions, output.vertexRegions, output.vertexSourceTriangles,
        output.stats.finalRegionCount);

    if (input.options.verbose)
    {
        std::cout << "Deformation-region separation: mixed tets "
                  << output.stats.initialMixedTetCount << " -> "
                  << output.stats.finalMixedTetCount
                  << ", refined " << output.stats.mixedTetsSubdivided
                  << ", cut faces " << output.stats.unsupportedFacesCut
                  << ", persistent vertex copies " << output.stats.splitCopiesCreated
                  << ", source-continuation faces preserved "
                  << output.stats.sourceContinuationMustLinkFaceCount
                  << ", conservative faces preserved "
                  << output.stats.conservativeMustLinkFaceCount
                  << ", must-link conflicts " << output.stats.mustLinkConflictCount
                  << " (" << output.stats.unresolvedCannotLinkPairCount
                  << " cannot-link pairs retained)"
                  << ", cage components " << output.stats.finalRegionCount << "\n";
    }
    return output;
}

// Rebuilds ownership and connected-component labels after a later position-only
// compaction pass.  The tet order must be unchanged; both existing compaction
// implementations satisfy that contract even when they add vertex-star copies.
static void rebuildVertexDomainsAfterCompaction(
    const std::vector<IndexTet>& tets,
    std::size_t vertexCount,
    const std::vector<std::vector<int>>& tetSourceTriangles,
    std::vector<int>& tetRegions,
    std::vector<int>& vertexRegions,
    std::vector<std::vector<int>>& vertexSourceTriangles,
    std::size_t& regionCount)
{
    if (tetSourceTriangles.size() != tets.size())
        throw std::runtime_error("Deformation-region tet ownership no longer matches compacted topology.");
    buildRegionsAndVertexDomains(
        tets, vertexCount, tetSourceTriangles,
        tetRegions, vertexRegions, vertexSourceTriangles, regionCount);
}

} // namespace region_separation


} // namespace detail

} // namespace TetCageAPI

