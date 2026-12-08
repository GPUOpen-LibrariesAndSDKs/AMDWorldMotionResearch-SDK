// Copyright (c) 2026 Advanced Micro Devices, Inc.
// SPDX-License-Identifier: Zlib
// Shared sample-file binding contract. The API stays self-contained; adapters
// serialize its equivalent record here and both renderers use one strict parser.
#pragma once
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace sample_utilities
{
struct SkinningBinding
{
    std::size_t sourceBoneCount=0;
    double uniformScale=1.0;
    std::vector<int> sourceBoneIndices;
    bool enabled() const noexcept{return sourceBoneCount!=0;}
};
template<class Binding>
inline void validateSkinningBinding(const Binding& b)
{
    if(!b.enabled())
    {
        if(b.uniformScale!=1.0 || !b.sourceBoneIndices.empty())throw std::runtime_error("Incomplete identity skinning binding");
        return;
    }
    if(!std::isfinite(b.uniformScale)||b.uniformScale<=0 || b.sourceBoneIndices.empty() || b.sourceBoneIndices.size()>b.sourceBoneCount)
        throw std::runtime_error("Invalid static skinning binding");
    int previous=-1;
    for(int bone:b.sourceBoneIndices)
    {
        if(bone<=previous || bone<0 || static_cast<std::size_t>(bone)>=b.sourceBoneCount)
            throw std::runtime_error("Skinning binding palette must be increasing, unique and in range");
        previous=bone;
    }
}
template<class Binding>
inline void writeSkinningBinding(std::ostream& out,const Binding& b)
{
    validateSkinningBinding(b);if(!b.enabled())return;
    out<<std::setprecision(17)<<"sbind 1 "<<b.uniformScale<<' '<<b.sourceBoneCount<<' '<<b.sourceBoneIndices.size()<<'\n';
    for(std::size_t i=0;i<b.sourceBoneIndices.size();++i)out<<"sbone "<<i<<' '<<b.sourceBoneIndices[i]<<'\n';
}
struct ObservedSkinningBinding
{
    bool sawHeader=false;
    std::size_t expectedBoneCount=0;
    SkinningBinding binding;
    std::vector<std::pair<std::size_t,int>> entries;
};
inline bool parseSkinningBindingLine(ObservedSkinningBinding& observed,const std::string& text)
{
    const auto comment=text.find('#');std::istringstream in(text.substr(0,comment));std::string tag,extra;
    if(!(in>>tag) || (tag!="sbind" && tag!="sbone"))return false;
    if(tag=="sbind")
    {
        int version=0;std::uint64_t source=0,count=0;double scale=0;
        if(observed.sawHeader || !(in>>version>>scale>>source>>count) || (in>>extra) || version!=1 ||
            !std::isfinite(scale)||scale<=0 || !source || !count || count>source || source>std::uint64_t(std::numeric_limits<int>::max()))
            throw std::runtime_error("Malformed or duplicate sbind record");
        observed.sawHeader=true;observed.binding.sourceBoneCount=static_cast<std::size_t>(source);
        observed.expectedBoneCount=static_cast<std::size_t>(count);observed.binding.uniformScale=scale;
    }
    else
    {
        std::uint64_t index=0,bone=0;
        if(!(in>>index>>bone) || (in>>extra) || index>std::uint64_t(std::numeric_limits<int>::max()) || bone>std::uint64_t(std::numeric_limits<int>::max()))
            throw std::runtime_error("Malformed sbone record");
        observed.entries.emplace_back(static_cast<std::size_t>(index),static_cast<int>(bone));
    }
    return true;
}
inline SkinningBinding finishSkinningBinding(const ObservedSkinningBinding& observed)
{
    if(!observed.sawHeader)
    {
        if(!observed.entries.empty())throw std::runtime_error("sbone records require an sbind header");
        return {};
    }
    if(observed.entries.size()!=observed.expectedBoneCount)throw std::runtime_error("Incomplete static binding palette");
    SkinningBinding result=observed.binding;result.sourceBoneIndices.assign(observed.expectedBoneCount,-1);
    for(const auto& item:observed.entries)
    {
        if(item.first>=result.sourceBoneIndices.size() || result.sourceBoneIndices[item.first]!=-1)
            throw std::runtime_error("Duplicate or out-of-range sbone output index");
        result.sourceBoneIndices[item.first]=item.second;
    }
    validateSkinningBinding(result);return result;
}
inline bool sameSkinningBinding(const SkinningBinding&a,const SkinningBinding&b)
{return a.sourceBoneCount==b.sourceBoneCount && a.uniformScale==b.uniformScale && a.sourceBoneIndices==b.sourceBoneIndices;}
template<class Matrix>
inline void applySkinningBinding(const SkinningBinding& binding,std::vector<Matrix>& frame)
{
    validateSkinningBinding(binding);if(!binding.enabled())return;
    if(frame.size()!=binding.sourceBoneCount)throw std::runtime_error("Original runtime skin does not match the persisted binding namespace");
    for(std::size_t b=0;b<binding.sourceBoneIndices.size();++b)
    {
        frame[b]=frame[static_cast<std::size_t>(binding.sourceBoneIndices[b])];
        for(int c=0;c<3;++c)for(int r=0;r<3;++r)
            frame[b].m[c*4+r]=static_cast<float>(frame[b].m[c*4+r]/binding.uniformScale);
    }
    frame.resize(binding.sourceBoneIndices.size());
}
}
