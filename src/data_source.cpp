#include "odom/data_source.hpp"
#include <deque>
#include <mutex>
#include <stdexcept>
#include <utility>

namespace odom {
namespace {
bool same(const SourceHandle& a,const SourceHandle& b){return a.id==b.id&&a.generation==b.generation;}
const SourceHandle& handle(const SourceEvent& e){return std::visit([](const auto& item)->const SourceHandle&{return item.source;},e);}
}
struct SensorInstance::Mailbox {
    explicit Mailbox(std::size_t cap):capacity(cap){}
    std::mutex mutex;
    std::deque<SourceEvent> queue;
    const std::size_t capacity;
    bool open{false};
};
SensorInstance::SensorInstance(SourceHandle h,std::unique_ptr<IDataSource> source,
        std::size_t capacity,std::unique_ptr<ISourceProcessor> processor):
    handle_(std::move(h)),source_(std::move(source)),processor_(std::move(processor)),
    mailbox_(std::make_shared<Mailbox>(capacity)){
    if(handle_.id.empty()||!source_||!capacity||capacity>4096)
        throw std::invalid_argument("invalid sensor instance");
}
SensorInstance::~SensorInstance(){stop();}
Status SensorInstance::start(){
    if(used_)return Status::invalid_configuration;
    used_=started_=true;
    {std::lock_guard<std::mutex> lock(mailbox_->mutex);mailbox_->open=true;}
    auto weak=std::weak_ptr<Mailbox>(mailbox_);
    auto h=handle_;
    Status result;
    try{
        result=source_->start(handle_,[weak,h](SourceEvent e){
            if(!same(handle(e),h))return Status::stale_generation;
            if(auto q=std::get_if<QualityEvidence>(&e);q&&!valid_evidence_envelope(*q))return Status::invalid_measurement;
            auto m=weak.lock();if(!m)return Status::stale_generation;
            std::lock_guard<std::mutex> lock(m->mutex);
            if(!m->open)return Status::stale_generation;
            if(m->queue.size()>=m->capacity)return Status::queue_overflow;
            m->queue.push_back(std::move(e));return Status::ok;
        });
    }catch(...){stop();throw;}
    if(result!=Status::ok)stop();
    return result;
}
void SensorInstance::stop() noexcept{
    {std::lock_guard<std::mutex> lock(mailbox_->mutex);mailbox_->open=false;mailbox_->queue.clear();}
    if(started_){source_->stop();started_=false;if(processor_)processor_->reset();}
}
SourceDrain SensorInstance::drain(std::size_t budget){
    SourceDrain out;
    if(!started_){out.status=Status::disabled;return out;}
    if(!budget){out.status=Status::invalid_configuration;return out;}
    std::deque<SourceEvent> batch;
    {
        std::lock_guard<std::mutex> lock(mailbox_->mutex);
        while(budget--&&!mailbox_->queue.empty()){
            batch.push_back(std::move(mailbox_->queue.front()));mailbox_->queue.pop_front();
        }
    }
    out.events.reserve(batch.size());
    for(auto& e:batch){
        SourceDispatch d;
        if(auto m=std::get_if<Measurement>(&e))d.observation=std::move(*m);
        else if(auto q=std::get_if<QualityEvidence>(&e))d.evidence.push_back(std::move(*q));
        else if(!processor_)d.status=Status::unsupported;
        else {
            const auto& sample=std::get<NumericSample>(e);
            auto result=processor_->process(sample);
            if(!result||(!result->observation&&result->evidence.empty())||result->evidence.size()>8)
                d.status=Status::invalid_measurement;
            else{
                bool valid=true;
                if(result->observation){
                    const auto& m=*result->observation;
                    valid=same(m.source,handle_)&&m.stamp==sample.stamp&&m.start_stamp==sample.start_stamp&&m.sequence==sample.sequence;
                }
                for(const auto& q:result->evidence)valid=valid&&same(q.source,handle_)&&valid_evidence_envelope(q);
                if(!valid)d.status=Status::invalid_measurement;
                else {d.observation=std::move(result->observation);if(d.observation)d.observation->arrival_stamp=sample.arrival_stamp;d.evidence=std::move(result->evidence);}
            }
        }
        out.events.push_back(std::move(d));
    }
    return out;
}
}
