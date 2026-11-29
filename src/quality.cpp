#include "odom/quality.hpp"
#include <algorithm>
#include <cmath>
#include <set>
namespace odom {
namespace {
bool name(const std::string& s){return !s.empty()&&s.size()<=128;}
bool kind(EvidenceKind k){return k==EvidenceKind::quality||k==EvidenceKind::context;}
bool value_matches(const EvidenceValue& v,EvidenceType t){
    switch(t){
    case EvidenceType::scalar:return std::holds_alternative<double>(v);
    case EvidenceType::boolean:return std::holds_alternative<bool>(v);
    case EvidenceType::integer:return std::holds_alternative<std::int64_t>(v);
    case EvidenceType::enumeration:return std::holds_alternative<std::string>(v);
    }
    return false;
}
}
bool valid_health_policy(const SourceHealthPolicy& p){
    if(!p.reject_after||!p.recover_after||p.reject_after>10000||p.recover_after>10000||p.schemas.size()>32)return false;
    std::set<std::string> names;
    for(const auto& s:p.schemas){
        if(!name(s.producer)||!name(s.metric)||!name(s.unit)||!kind(s.kind)||!s.version||
           s.max_age_ns<=0||!names.insert(s.metric).second||s.enum_values.size()>32)return false;
        if(s.minimum&&(!std::isfinite(*s.minimum)))return false;
        if(s.maximum&&(!std::isfinite(*s.maximum)))return false;
        if(s.minimum&&s.maximum&&*s.minimum>*s.maximum)return false;
        if((s.minimum||s.maximum)&&s.type!=EvidenceType::scalar&&s.type!=EvidenceType::integer)return false;
        if(s.type==EvidenceType::enumeration){
            if(s.enum_values.empty())return false;
            std::set<std::string> values;
            for(const auto& v:s.enum_values)if(!name(v)||!values.insert(v).second)return false;
        }else if(!s.enum_values.empty()||(s.type!=EvidenceType::scalar&&s.type!=EvidenceType::integer&&s.type!=EvidenceType::boolean))return false;
    }
    return true;
}
bool valid_evidence_envelope(const QualityEvidence& e){
    if(!name(e.source.id)||!name(e.producer)||!name(e.metric)||!name(e.unit)||!e.schema_version||
       !kind(e.kind)||(e.valid_for&&*e.valid_for<=0)||e.provenance.size()>16)return false;
    for(const auto& p:e.provenance)if(!name(p))return false;
    if(auto d=std::get_if<double>(&e.value))return std::isfinite(*d);
    if(auto s=std::get_if<std::string>(&e.value))return name(*s);
    return true;
}
bool matches_schema(const QualityEvidence& e,const EvidenceSchema& s){
    if(!valid_evidence_envelope(e)||e.metric!=s.metric||e.producer!=s.producer||
       e.unit!=s.unit||e.kind!=s.kind||e.schema_version!=s.version||!value_matches(e.value,s.type))return false;
    if(s.type==EvidenceType::enumeration){
        const auto& v=std::get<std::string>(e.value);
        return std::find(s.enum_values.begin(),s.enum_values.end(),v)!=s.enum_values.end();
    }
    if(s.type==EvidenceType::scalar||s.type==EvidenceType::integer){
        const long double v=s.type==EvidenceType::scalar?static_cast<long double>(std::get<double>(e.value)):
            static_cast<long double>(std::get<std::int64_t>(e.value));
        if((s.minimum&&v<*s.minimum)||(s.maximum&&v>*s.maximum))return false;
    }
    return true;
}
EvidenceState evidence_state(const QualityEvidence& e,const EvidenceSchema& s,Stamp now,
        std::optional<std::uint64_t> seq,std::optional<Stamp> acquisition){
    if(e.stamp>now)return EvidenceState::future;
    auto age=static_cast<long double>(now)-e.stamp;
    if(age>s.max_age_ns||(e.valid_for&&age>*e.valid_for))return EvidenceState::stale;
    if(e.sequence&&(!seq||*seq!=*e.sequence||!acquisition||*acquisition!=e.stamp))return EvidenceState::mismatched;
    return EvidenceState::valid;
}
}
