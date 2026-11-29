#include "odom/provenance.hpp"
#include "odom/uncertainty_model.hpp"
#include <Eigen/Cholesky>
#include <algorithm>
#include <cmath>
#include <set>
#include <functional>
namespace odom {
namespace {
bool name(const std::string& s){return !s.empty()&&s.size()<=128;}
bool names(const std::vector<std::string>& v){
    if(v.size()>16)return false;
    std::set<std::string> seen;for(const auto& s:v)if(!name(s)||!seen.insert(s).second)return false;
    return true;
}
bool contains(const std::vector<std::string>& a,const std::string& s){return std::find(a.begin(),a.end(),s)!=a.end();}
bool intersects(const std::vector<std::string>& a,const std::vector<std::string>& b){
    for(const auto& x:a)if(contains(b,x))return true;return false;
}
void merge(std::vector<std::string>& a,const std::vector<std::string>& b){for(const auto& s:b)if(!contains(a,s))a.push_back(s);}
bool same_mount(const Transform& a,const Transform& b){
    double dot=0.;
    for(int i=0;i<3;++i)if(std::abs(a.translation[i]-b.translation[i])>1e-9)return false;
    for(int i=0;i<4;++i)dot+=a.rotation_xyzw[i]*b.rotation_xyzw[i];
    return std::isfinite(dot)&&std::abs(std::abs(dot)-1.)<1e-6;
}
std::optional<Eigen::MatrixXd> noise(const ResolvedMeasurement& m,std::size_t n){
    const auto& z=m.measurement;
    std::optional<std::vector<double>> adjusted;
    if(m.config.uncertainty){adjusted=m.config.uncertainty->observation_covariance(m);if(!adjusted)return std::nullopt;}
    const auto& v=adjusted?*adjusted:z.covariance;
    if(v.size()!=n*n||!std::isfinite(m.config.noise_scale)||m.config.noise_scale<=0.)return std::nullopt;
    Eigen::MatrixXd r(n,n);
    for(std::size_t i=0;i<n;++i)for(std::size_t j=0;j<n;++j)r(i,j)=v[i*n+j]*m.config.noise_scale;
    if(!r.allFinite()||!r.isApprox(r.transpose(),1e-10)||Eigen::LLT<Eigen::MatrixXd>(r).info()!=Eigen::Success)return std::nullopt;
    return r;
}
}
bool valid_provenance(const SourceConfig& c){
    if(!c.provenance)return true;
    const auto& p=*c.provenance;
    return names(p.physical_sources)&&names(p.correlation_groups)&&names(p.failure_groups)&&names(p.dependencies)&&
        !contains(p.dependencies,c.id)&&(!p.complete||!p.physical_sources.empty());
}
bool valid_evidence_ids(const std::vector<EvidenceId>& ids){
    if(ids.size()>16)return false;
    std::set<std::string> streams;
    for(const auto& id:ids)if(!name(id.stream)||!streams.insert(id.stream).second)return false;
    return true;
}
std::optional<SourceProvenance> expand_provenance(const SourceConfig& source,const std::vector<SourceConfig>& configs){
    SourceProvenance out=source.provenance?*source.provenance:SourceProvenance{};
    std::set<SourceId> visited,stack;
    std::function<bool(const SourceConfig&)> walk=[&](const SourceConfig& c){
        if(stack.count(c.id))return false;
        if(!visited.insert(c.id).second)return true;
        if(visited.size()>128)return false;
        stack.insert(c.id);
        if(c.provenance){
            const auto& p=*c.provenance;
            merge(out.physical_sources,p.physical_sources);merge(out.correlation_groups,p.correlation_groups);
            merge(out.failure_groups,p.failure_groups);merge(out.dependencies,p.dependencies);
            if(!p.complete)out.complete=false;
            for(const auto& dep:p.dependencies){
                auto i=std::find_if(configs.begin(),configs.end(),[&](const auto& x){return x.id==dep;});
                if(i!=configs.end()&&!walk(*i))return false;
            }
        }else out.complete=false;
        stack.erase(c.id);
        return out.physical_sources.size()<=128&&out.correlation_groups.size()<=128&&out.failure_groups.size()<=128&&out.dependencies.size()<=128;
    };
    if(!walk(source))return std::nullopt;
    return out;
}
ProvenanceRelation provenance_relation(const SourceId& ai,const SourceProvenance& a,const SourceId& bi,const SourceProvenance& b){
    if(ai==bi)return ProvenanceRelation::same_source;
    if(intersects(a.physical_sources,b.physical_sources)||intersects(a.correlation_groups,b.correlation_groups)||
       contains(a.dependencies,bi)||contains(b.dependencies,ai)||intersects(a.dependencies,b.dependencies))return ProvenanceRelation::correlated;
    if(intersects(a.failure_groups,b.failure_groups))return ProvenanceRelation::shared_failure;
    return a.complete&&b.complete&&!a.physical_sources.empty()&&!b.physical_sources.empty()?ProvenanceRelation::declared_independent:ProvenanceRelation::unknown;
}
PairConsistency compare_pair(const ResolvedMeasurement& a,const MeasurementDescriptor& ad,
    const ResolvedMeasurement& b,const MeasurementDescriptor& bd,ProvenanceRelation rel,double threshold,
    const std::vector<ObservationComponent>& selected){
    PairConsistency out;out.relation=rel;
    if(rel!=ProvenanceRelation::declared_independent){out.state=PairState::not_independent;return out;}
    for(const auto& x:a.measurement.evidence_ids)for(const auto& y:b.measurement.evidence_ids)
        if(x.stream==y.stream){out.relation=ProvenanceRelation::correlated;out.state=PairState::not_independent;return out;}
    if(a.measurement.stamp!=b.measurement.stamp)return out;
    out.stamp=a.measurement.stamp;out.state=PairState::incompatible;
    if(!std::isfinite(threshold)||threshold<=0.||!ad.direct_component_payload||!bd.direct_component_payload||
       ad.pseudo_observation||bd.pseudo_observation||ad.time!=ObservationTime::instantaneous||bd.time!=ObservationTime::instantaneous||
       ad.payload_dimension!=ad.residual_dimension||bd.payload_dimension!=bd.residual_dimension||
       ad.frame!=bd.frame||a.config.reference_frame!=b.config.reference_frame||
       a.config.target!=b.config.target||!same_mount(a.base_from_sensor,b.base_from_sensor)||
       !matches_descriptor(a.measurement,ad)||!matches_descriptor(b.measurement,bd))return out;
    std::vector<std::size_t> ai,bi;std::vector<bool> periodic;
    for(std::size_t i=0;i<ad.components.size();++i){
        if(!selected.empty()&&std::find(selected.begin(),selected.end(),ad.components[i])==selected.end())continue;
        auto j=std::find(bd.components.begin(),bd.components.end(),ad.components[i]);
        if(j==bd.components.end())continue;
        if(std::count(ad.components.begin(),ad.components.end(),ad.components[i])!=1||
           std::count(bd.components.begin(),bd.components.end(),ad.components[i])!=1)return out;
        auto k=static_cast<std::size_t>(j-bd.components.begin());
        bool pa=std::find(ad.periodic_rows.begin(),ad.periodic_rows.end(),i)!=ad.periodic_rows.end();
        bool pb=std::find(bd.periodic_rows.begin(),bd.periodic_rows.end(),k)!=bd.periodic_rows.end();
        if(pa!=pb)return out;
        ai.push_back(i);bi.push_back(k);periodic.push_back(pa);out.common_components.push_back(ad.components[i]);
    }
    if(ai.empty()||(!selected.empty()&&ai.size()!=selected.size()))return out;
    auto ra=noise(a,ad.residual_dimension),rb=noise(b,bd.residual_dimension);
    if(!ra||!rb)return out;
    const auto n=ai.size();Eigen::VectorXd delta(n);Eigen::MatrixXd s(n,n);
    for(std::size_t i=0;i<n;++i){
        delta(i)=a.measurement.value[ai[i]]-b.measurement.value[bi[i]];
        if(periodic[i])delta(i)=std::remainder(delta(i),2.*std::acos(-1.));
        for(std::size_t j=0;j<n;++j)s(i,j)=(*ra)(ai[i],ai[j])+(*rb)(bi[i],bi[j]);
    }
    if(!delta.allFinite()||!s.allFinite())return out;
    Eigen::LLT<Eigen::MatrixXd> llt(s);if(llt.info()!=Eigen::Success)return out;
    const auto nis=delta.dot(llt.solve(delta));
    if(!std::isfinite(nis)||nis<0.)return out;
    out.nis=nis;out.state=nis>threshold?PairState::ambiguous_disagreement:PairState::agreement;
    return out;
}
Status EvidenceLedger::check(const Measurement& m)const{
    if(!valid_evidence_ids(m.evidence_ids))return Status::invalid_measurement;
    std::size_t added=0;
    for(const auto& id:m.evidence_ids){
        auto i=streams_.find(id.stream);
        if(i==streams_.end()){++added;continue;}
        if(id.epoch<i->second.epoch||(id.epoch==i->second.epoch&&id.sequence<=i->second.sequence))return Status::duplicate;
    }
    return added>max_streams-streams_.size()?Status::queue_overflow:Status::ok;
}
std::optional<SourceId> EvidenceLedger::owner(const std::string& stream)const{
    auto i=streams_.find(stream);return i==streams_.end()?std::nullopt:std::optional<SourceId>(i->second.owner);
}
void EvidenceLedger::commit(const Measurement& m){for(const auto& id:m.evidence_ids)streams_.insert_or_assign(id.stream,Watermark{id.epoch,id.sequence,m.source.id});}
}
