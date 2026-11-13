// Pure-memory production target-stream tests. No ROS or devices.
#include "position_trajectory.h"
#include <cassert>
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <iomanip>
#include <new>
#include <limits>
thread_local bool periodic=false;
thread_local size_t allocated=0,deleted=0;
void* operator new(std::size_t n){if(periodic)++allocated;if(auto p=std::malloc(n?n:1))return p;throw std::bad_alloc();}
void operator delete(void* p)noexcept{if(periodic&&p)++deleted;std::free(p);}
void* operator new[](std::size_t n){return ::operator new(n);}
void operator delete[](void* p)noexcept{::operator delete(p);}
void operator delete(void* p,std::size_t)noexcept{::operator delete(p);}
void operator delete[](void* p,std::size_t)noexcept{::operator delete(p);}
using namespace position_session;
struct Wire {
 unsigned version=2;uint64_t segment_id=0;int64_t effective_at_ns=0;
 std::vector<double> piece_start,duration,source_duration,source_elapsed,controls;
 std::vector<unsigned char> control_count;
 std::array<double,16> max_velocity{},max_acceleration{},max_jerk{};
 Wire(){max_velocity.fill(.25);max_acceleration.fill(.5);max_jerk.fill(162);}
};
template<class F>void rejects(F run){bool yes=false;try{run();}catch(const std::exception&){yes=true;}assert(yes);}
std::array<double,16> seed(){std::array<double,16> q{};q[1]=.2;q[8]=-.2;q[14]=.12;q[15]=-.08;return q;}
void bounded(const TrajectoryQueue& q){for(unsigned i=0;i<16;++i){assert(q.q[i]>=lower[i]-1e-9&&q.q[i]<=upper[i]+1e-9);assert(std::abs(q.v[i])<=.25+1e-9);assert(std::abs(q.a[i])<=.5+1e-9);assert(std::abs(q.j[i])<=162+1e-7);}}
void stream(int period,bool jitter){
 TrajectoryQueue q;auto measured=seed(),goal=measured;std::array<double,16> speed{};
 int next=0;uint64_t sequence=0;double max_delta_a=0;bool moving=false;
 for(int tick=0;tick<2000;++tick){
  const int64_t now=1000000000LL+tick*1000000LL;
  if(tick==next){
   Meta m{7,++sequence,now,now+200000000,sequence==1?uint8_t(1):uint8_t(0)};Wire w;w.segment_id=sequence;
   const double t=tick*.001;goal=seed();goal[0]+=.004*std::sin(t*3);goal[7]+=.003*std::sin(t*5);goal[14]+=.0015*std::sin(t*4);
   TargetSnapshot snapshot;periodic=true;assert(q.snapshot(now,now,m.operation,10000000,measured,snapshot));periodic=false;
   auto p=TrajectoryQueue::prepare_target(w,m,snapshot,goal);
   const auto first=p->segment->sample(0.);
   for(unsigned i=0;i<16;++i){assert(std::abs(first.q[i]-snapshot.q[i])<1e-12);assert(std::abs(first.v[i]-snapshot.v[i])<1e-12);assert(std::abs(first.a[i]-snapshot.a[i])<1e-11);}
   // Neither unrelated measurement movement nor worker preparation reseeds an update.
   auto disturbed=measured;if(sequence>1)disturbed[0]+=.5;
   periodic=true;assert(!q.commit(*p,now+1000000,now+1000000,disturbed,speed));periodic=false;
   q.reclaim();next+=period+(jitter?(sequence%4==0?4:sequence%4==1?-3:sequence%4==2?2:-3):0);
  }
  const auto before=q.a;periodic=true;assert(q.sample(now));periodic=false;bounded(q);
  if(tick)for(unsigned i=0;i<16;++i){const auto delta=std::abs(q.a[i]-before[i]);max_delta_a=std::max(max_delta_a,delta);assert(delta<=.162+1e-7);}
  moving|=std::abs(q.v[0])>1e-6;
 }
 assert(moving&&max_delta_a>0);
 const int64_t now=3000000000LL;Meta pause{7,++sequence,now,now+200000000,2};Wire w;w.segment_id=sequence;
 TargetSnapshot snapshot;assert(q.snapshot(now,now,2,10000000,measured,snapshot));
 auto stop=TrajectoryQueue::prepare_target(w,pause,snapshot,goal);periodic=true;assert(!q.commit(*stop,now+1000000,now+1000000,measured,speed));periodic=false;q.reclaim();
 bool stopped=false;
 for(int tick=0;tick<200;++tick){periodic=true;assert(q.sample(now+tick*1000000));periodic=false;bounded(q);stopped|=q.phase(now+tick*1000000)==4;if(tick>=10)assert(q.deadline()==pause.expires);}
 assert(stopped);for(unsigned i=0;i<16;++i){assert(std::abs(q.v[i])<1e-10);assert(std::abs(q.a[i])<1e-10);}
 assert(!allocated&&!deleted);
 std::cout<<"PASS target stream "<<1000/period<<"Hz jitter="<<jitter<<": measured-seed isolation, exact C2 seed, sampled jerk/dynamics, timestamped 1ms sampling, PAUSE/TTL, zero periodic new/delete\n";
}
void stale_and_invalid(){
 TrajectoryQueue q;const auto measured=seed();std::array<double,16> speed{};auto goal=measured;goal[0]+=.005;
 const int64_t now=1000000000;Meta m{1,1,now,now+200000000,1};Wire w;w.segment_id=1;TargetSnapshot s;assert(q.snapshot(now,now,1,10000000,measured,s));
 auto first=TrajectoryQueue::prepare_target(w,m,s,goal);assert(!q.commit(*first,now+1000000,now+1000000,measured,speed));assert(q.sample(now+10000000));
 auto wrong=w;wrong.version=1;rejects([&]{TrajectoryQueue::prepare_target(wrong,m,s,goal);});
 wrong=w;wrong.duration.push_back(.1);rejects([&]{TrajectoryQueue::prepare_target(wrong,m,s,goal);});
 wrong=w;wrong.max_acceleration[0]=.5001;rejects([&]{TrajectoryQueue::prepare_target(wrong,m,s,goal);});
 wrong=w;wrong.effective_at_ns=now+10000000;rejects([&]{TrajectoryQueue::prepare_target(wrong,m,s,goal);});
 auto badgoal=goal;badgoal[0]=NAN;rejects([&]{TrajectoryQueue::prepare_target(w,m,s,badgoal);});
 const int64_t update=now+20000000;Meta next{1,2,update,update+200000000,0};w.segment_id=2;assert(q.snapshot(update,update,0,10000000,measured,s));
 auto late=TrajectoryQueue::prepare_target(w,next,s,goal);
 assert(std::string(q.commit(*late,update+12000000,update+12000000,measured,speed))=="target_generation_late");assert(q.sample(update+12000000)&&q.id()==1);
 auto short_ttl=next;short_ttl.expires=update+5000000;rejects([&]{TrajectoryQueue::prepare_target(w,short_ttl,s,goal);});
 auto old=TrajectoryQueue::prepare_target(w,next,s,goal);
 auto pause=next;pause.sequence=3;pause.operation=2;w.segment_id=3;
 auto stop=TrajectoryQueue::prepare_target(w,pause,s,goal);assert(!q.commit(*stop,update+1000000,update+1000000,measured,speed));
 assert(std::string(q.commit(*old,update+1000000,update+1000000,measured,speed))=="target_snapshot_changed");
 assert(q.sample(update+10000000)&&q.id()==3);assert(q.source().operation==2);q.reclaim();
 // A takeover requires rest; ordinary updates above never use this measurement.
 const int64_t restart=update+50000000;Meta take{2,1,restart,restart+200000000,1};w.segment_id=1;assert(q.snapshot(restart,restart,1,10000000,measured,s));
 auto p=TrajectoryQueue::prepare_target(w,take,s,goal);speed[0]=.011;assert(std::string(q.commit(*p,restart+1000000,restart+1000000,measured,speed))=="trajectory_takeover_seed");
 std::cout<<"PASS explicit target version/curve/limit/layout rejection, 12ms late result, original TTL, PAUSE supersedes stale result, takeover rest gate\n";
}
void target_pause_window(){
 using namespace bindu::execution;
 static_assert(maximum_target_ttl==1500000000&&maximum_target_pause_ttl==2000000000LL);
 const int64_t now=1000000000;Meta take{44,1,now,now+200000000,1};assert(fresh(take,now));
 auto over=take;over.expires=over.stamp+maximum_target_ttl+1;assert(!fresh(over,now,maximum_target_pause_ttl));
 auto target=take;target.expires=target.stamp+maximum_target_ttl;
 assert(fresh(target,now,maximum_target_pause_ttl));
 assert(fresh(target,target.expires-1,maximum_target_pause_ttl,maximum_target_ttl));
 assert(!fresh(target,target.expires,maximum_target_pause_ttl,maximum_target_ttl));
 auto target_over=target;++target_over.expires;assert(!fresh(target_over,now,maximum_target_pause_ttl,maximum_target_ttl));
 Gate target_gate;
 assert(target_gate.accepts(target,now,now,maximum_target_pause_ttl,maximum_target_ttl));target_gate.commit(target,now,now);
 const auto target_deadline=target_gate.deadline();
 for(unsigned i=0;i<400;++i){assert(target_gate.live(now+i*1000000));assert(target_gate.deadline()==target_deadline);}
 assert(!target_gate.live(target_deadline));assert(!target_gate.accepts(target,now+10000000,now+10000000,maximum_target_pause_ttl,maximum_target_ttl));
 assert(target_gate.deadline()==target_deadline);
 Meta pause{44,2,now+20000000,now+2020000000,2};assert(fresh(pause,pause.stamp));assert(fresh(pause,pause.stamp,maximum_target_pause_ttl));
 assert(!fresh(pause,pause.expires,maximum_target_pause_ttl));auto too_long=pause;++too_long.expires;assert(!fresh(too_long,too_long.stamp,maximum_target_pause_ttl));
 Gate gate;assert(gate.accepts(take,now,now));gate.commit(take,now,now);
 assert(gate.accepts(pause,pause.stamp,pause.stamp,maximum_target_pause_ttl));gate.commit(pause,pause.stamp,pause.stamp);
 const auto deadline=gate.deadline();for(unsigned i=0;i<1000;++i){assert(fresh(pause,pause.stamp+i*1000000,maximum_target_pause_ttl));assert(gate.deadline()==deadline);}assert(deadline==pause.expires);
 unsigned feasible=0,impossible=0;double longest=0.;Wire w;w.segment_id=2;
 Limits l;l.lower=lower[0];l.upper=upper[0];l.velocity=.25;l.acceleration=.5;l.jerk=162;
 for(int vi=-20;vi<=20;++vi)for(int ai=-20;ai<=20;++ai){
  const double v=.25*vi/20,a=.5*ai/20;Brake brake;
  if(!AdaptiveStream::brake(l,{0.,v,a,0.},brake)){++impossible;continue;}++feasible;
  TargetSnapshot snapshot;snapshot.q=seed();snapshot.v[0]=v;snapshot.a[0]=a;snapshot.valid=true;snapshot.effective_ros=snapshot.effective_steady=pause.stamp+110000000;snapshot.version=1;
  auto stop=TrajectoryQueue::prepare_target(w,pause,snapshot,snapshot.q);longest=std::max(longest,stop->segment->end());
  assert(stop->segment->end()<(pause.expires-snapshot.effective_ros)*1e-9);
  const auto end=stop->segment->sample(stop->segment->end());for(unsigned i=0;i<16;++i){assert(std::abs(end.v[i])<1e-8&&std::abs(end.a[i])<1e-8);}
 }
 assert(feasible>1000&&impossible>0);
 TargetSnapshot unsafe;unsafe.q=seed();unsafe.q[0]=upper[0]-.0001;unsafe.v[0]=.25;unsafe.valid=true;unsafe.effective_ros=unsafe.effective_steady=pause.stamp+10000000;rejects([&]{TrajectoryQueue::prepare_target(w,pause,unsafe,unsafe.q);});
 std::cout<<"PASS distinct fixed 2s target PAUSE; target ordinary 1500ms; expired/overlong reject; 16-axis kernel stop grid feasible="<<feasible<<" impossible="<<impossible<<" longest="<<longest<<"s with 110ms source-age/switch deduction; near-limit impossible stop rejected\n";
}

void allowed_limit_seeds(){
 const int64_t now=1000000000;Meta take{909,1,now,now+200000000,1};Wire wire;wire.segment_id=1;
 wire.max_velocity.fill(.03);wire.max_acceleration.fill(.3);
 auto measured=seed();measured[8]=0.00023968449386302382;
 TrajectoryQueue queue;TargetSnapshot snapshot;std::array<double,16> velocity{};
 assert(queue.snapshot(now,now,1,10000000,measured,snapshot));
 auto prepared=TrajectoryQueue::prepare_target(wire,take,snapshot,measured);
 assert(prepared->q[8]==measured[8]);
 assert(!queue.commit(*prepared,now+1000000,now+1000000,measured,velocity));
 assert(queue.sample(now+10000000)&&std::abs(queue.q[8]-measured[8])<1e-12);
 for(unsigned i=0;i<joint_count;++i){
  auto boundary=measured;boundary[i]=upper[i];TargetSnapshot point;
  assert(queue.snapshot(now,now,1,10000000,boundary,point));
  auto at_upper=TrajectoryQueue::prepare_target(wire,take,point,boundary);assert(at_upper->q[i]==boundary[i]);
  boundary[i]=lower[i];assert(queue.snapshot(now,now,1,10000000,boundary,point));
  auto at_lower=TrajectoryQueue::prepare_target(wire,take,point,boundary);assert(at_lower->q[i]==boundary[i]);
  auto outside=boundary;outside[i]=lower[i]-1e-8;
  assert(queue.snapshot(now,now,1,10000000,outside,point));
  rejects([&]{TrajectoryQueue::prepare_target(wire,take,point,outside);});
  outside[i]=upper[i]+1e-8;assert(queue.snapshot(now,now,1,10000000,outside,point));
  rejects([&]{TrajectoryQueue::prepare_target(wire,take,point,outside);});
 }
 std::cout<<"PASS all 16 expanded boundary seeds; beyond 0.1 degree rejected; actual R2 measurement retained; 0.03/0.3 limits\n";
}
void configurable_target_tuning(){
 TargetTuning tuning;tuning.trend_velocity_fraction=.4;tuning.trend_filter_s=.02;
 tuning.takeover_velocity_tolerance_rad_s=.004;
 TrajectoryQueue queue;queue.configure(tuning);auto measured=seed(),goal=measured;
 Wire wire;wire.segment_id=1;const int64_t base=1000000000;
 Meta source{708,1,base,base+maximum_target_ttl,1};TargetSnapshot snapshot;
 assert(queue.snapshot(base,base,1,10000000,measured,snapshot));
 auto first=TrajectoryQueue::prepare_target(wire,source,snapshot,goal,.25,.5,162.,queue.tuning());
 std::array<double,16> speed{};speed[0]=.005;
 assert(std::string(queue.commit(*first,base+1000000,base+1000000,measured,speed))=="trajectory_takeover_seed");
 speed.fill(0.);assert(!queue.commit(*first,base+1000000,base+1000000,measured,speed));
 bool rejected=false;try{queue.configure(tuning);}catch(const std::invalid_argument&){rejected=true;}assert(rejected);
 goal[0]+=.004;wire.segment_id=2;source={708,2,base+20000000,base+maximum_target_ttl,0};
 assert(queue.snapshot(source.stamp,source.stamp,0,10000000,measured,snapshot));
 auto moving=TrajectoryQueue::prepare_target(wire,source,snapshot,goal,.25,.5,162.,queue.tuning());
 assert(std::abs(moving->trend.velocity[0]-.05)<1e-12);
 tuning.trend_filter_s=std::numeric_limits<double>::quiet_NaN();assert(!tuning.valid());
 std::cout<<"PASS configured trend fraction/filter and takeover gate; active reconfiguration rejected\n";
}
void target_trend_history(){
 TrajectoryQueue queue;auto measured=seed(),goal=measured;std::array<double,16> speed{};
 Wire wire;wire.segment_id=1;const int64_t base=1000000000;
 Meta source{707,1,base,base+200000000,1};TargetSnapshot snapshot;
 assert(queue.snapshot(base,base,1,10000000,measured,snapshot));
 auto first=TrajectoryQueue::prepare_target(wire,source,snapshot,goal);
 assert(first->trend.velocity==speed);
 assert(!queue.commit(*first,base+1000000,base+1000000,measured,speed));
 auto update=[&](int64_t now){source={707,++wire.segment_id,now,now+200000000,0};assert(queue.snapshot(now,now,0,10000000,measured,snapshot));return TrajectoryQueue::prepare_target(wire,source,snapshot,goal);};
 goal[0]+=.003;auto moving=update(base+20000000);
 assert(moving->trend.velocity[0]>0&&moving->trend.velocity[0]<.2);
 // The takeover segment is at rest, so a longer switch budget has the same
 // q/v/a seed. Delivery timing must not alter the source target derivative.
 auto delayed_snapshot=snapshot;delayed_snapshot.effective_ros+=7000000;delayed_snapshot.effective_steady+=7000000;
 auto delayed=TrajectoryQueue::prepare_target(wire,source,delayed_snapshot,goal);
 assert(delayed->trend.velocity==moving->trend.velocity);
 for(unsigned i=1;i<16;++i)assert(moving->trend.velocity[i]==0.);
 assert(!queue.commit(*moving,base+21000000,base+21000000,measured,speed));queue.reclaim();
 goal[0]+=.003;auto late=update(base+40000000);const auto committed=snapshot.trend;
 assert(std::string(queue.commit(*late,base+52000000,base+52000000,measured,speed))=="target_generation_late");
 assert(queue.snapshot(base+60000000,base+60000000,0,10000000,measured,snapshot));
 assert(snapshot.trend.stamp==committed.stamp&&snapshot.trend.goal==committed.goal&&snapshot.trend.velocity==committed.velocity);
 goal=committed.goal;auto fixed=update(base+60000000);assert(fixed->trend.velocity==speed);
 assert(!queue.commit(*fixed,base+61000000,base+61000000,measured,speed));queue.reclaim();
 goal[0]+=.003;auto gap=update(base+180000000);assert(gap->trend.velocity==speed);
 assert(!queue.commit(*gap,base+181000000,base+181000000,measured,speed));queue.reclaim();
 source={707,++wire.segment_id,base+200000000,base+2200000000LL,2};
 assert(queue.snapshot(source.stamp,source.stamp,2,10000000,measured,snapshot));
 auto pause=TrajectoryQueue::prepare_target(wire,source,snapshot,goal);assert(pause->trend.session==0);
 assert(!queue.commit(*pause,source.stamp+1000000,source.stamp+1000000,measured,speed));queue.reclaim();
 assert(queue.snapshot(base+220000000,base+220000000,0,10000000,measured,snapshot));assert(snapshot.trend.session==0);
 assert(queue.snapshot(base+230000000,base+230000000,1,10000000,measured,snapshot));assert(snapshot.trend.session==0);
 std::cout<<"PASS committed target trend only; first/fixed/gap/PAUSE/takeover reset; late result cannot contaminate history\n";
}
void velocity_target_generation(){
 using namespace bindu::execution;
 TrajectoryQueue queue;auto measured=seed(),goal=measured;goal[0]+=.12;
 std::array<double,16> speed{};Wire w;w.segment_id=1;
 int64_t now=1000000000;Meta source{808,1,now,now+200000000,1};TargetSnapshot snapshot;
 assert(queue.snapshot(now,now,1,10000000,measured,snapshot));
 auto p=TrajectoryQueue::prepare_target(w,source,snapshot,goal);
 assert(p->segment->pieces()==1);
 JointLimits limits;for(unsigned i=0;i<16;++i)limits.push_back({lower[i],upper[i],.25,.5,162.});
 JointState initial;initial.q.assign(measured.begin(),measured.end());initial.v.resize(16);initial.a.resize(16);
 const auto baseline=PreparedSegment::target(limits,initial,std::vector<double>(goal.begin(),goal.end()),0.,30.,5.);
 assert(std::abs(p->segment->sample(.02).q[0]-baseline.sample(.02).q[0])<1e-12);
 assert(!queue.commit(*p,now+1000000,now+1000000,measured,speed));queue.reclaim();
 for(int tick=0;tick<=5000;++tick){
  now=1000000000LL+tick*1000000LL;
  if(tick&&tick%20==0){
   source={808,++w.segment_id,now,now+200000000,0};
   assert(queue.snapshot(now,now,0,10000000,measured,snapshot));
   auto next=TrajectoryQueue::prepare_target(w,source,snapshot,goal);
   assert(!queue.commit(*next,now+1000000,now+1000000,measured,speed));queue.reclaim();
  }
  periodic=true;assert(queue.sample(now));periodic=false;bounded(queue);
 }
 assert(std::abs(queue.q[0]-goal[0])<1e-5);
 assert(std::abs(queue.v[0])<1e-5&&std::abs(queue.a[0])<1e-5);
 assert(!allocated&&!deleted);
 std::cout<<"PASS first target uses certified position curve; repeated fixed target converges; shared queue sampling allocates/frees zero memory\n";
}

void tool_reference_reserve(){
 if(SNOWBOT_ARM_REFERENCE_MARGIN==0.)return;
 constexpr double margin=SNOWBOT_ARM_REFERENCE_MARGIN;
 auto measured=seed(),goal=measured;
 measured[9]=lower[9]+margin+.01;goal=measured;goal[9]=lower[9]+margin;
 TargetSnapshot snapshot;snapshot.q=measured;snapshot.v[9]=-.05;
 snapshot.valid=true;snapshot.inner_reference=true;snapshot.effective_ros=snapshot.effective_steady=1010000000;
 Meta source{920,2,1000000000,1300000000,0};Wire wire;wire.segment_id=2;
 auto path=TrajectoryQueue::prepare_target(wire,source,snapshot,goal);
 assert(path->inner_reference);
 auto check=[&](const bindu::execution::PreparedSegment& segment){
  for(double t=0.;t<=segment.end()+.001;t+=.001){const auto state=segment.sample(t);
   for(unsigned i=0;i<14;++i)assert(state.q[i]>=lower[i]+margin-1e-9&&state.q[i]<=upper[i]-margin+1e-9);
  }
 };
 check(*path->segment);
 auto outside=goal;outside[9]-=.001;rejects([&]{TrajectoryQueue::prepare_target(wire,source,snapshot,outside);});
 const int64_t stop_at=1020000000;
 snapshot.effective_ros=snapshot.effective_steady=stop_at+10000000;
 Meta pause{920,3,stop_at,stop_at+2000000000,2};wire.segment_id=3;
 auto stop=TrajectoryQueue::prepare_target(wire,pause,snapshot,goal);
 assert(stop->inner_reference);check(*stop->segment);
 // Recorded old reference is inside the hard bound but outside the reserve.
 snapshot.q[9]=lower[9]+margin-.001;snapshot.v.fill(0.);snapshot.a.fill(0.);
 rejects([&]{TrajectoryQueue::prepare_target(wire,pause,snapshot,snapshot.q);});
 // An explicit new ordinary takeover keeps the existing inward A recovery path.
 Meta recovery{921,1,stop_at,stop_at+300000000,1};wire.segment_id=1;
 auto inward=TrajectoryQueue::prepare_target(wire,recovery,snapshot,measured);
 assert(!inward->inner_reference);
 std::cout<<"PASS tool arm reserve: goal, continuation and PAUSE share inner bounds; old out-of-reserve seed refuses; explicit ordinary recovery remains available\n";
}

void rigid_reference_recipe(){
 TrajectoryQueue queue;auto measured=seed(),goal=measured;
 const int64_t base=1000000000;Meta source{919,1,base,base+200000000,1};Wire wire;wire.version=3;wire.segment_id=1;
 TargetSnapshot snapshot;assert(queue.snapshot(base,base,1,10000000,measured,snapshot));
#ifndef SNOWBOT_RIGID_PREDICTION
 rejects([&]{TrajectoryQueue::prepare_target(wire,source,snapshot,goal);});
 std::cout<<"PASS rigid recipe rejects missing compiled model without substituting ordinary prediction\n";
#else
 std::array<double,16> speed{};
 auto first=TrajectoryQueue::prepare_target(wire,source,snapshot,goal);
 assert(first->inner_reference&&first->prediction.rigid&&first->trend.rigid&&first->trend.grasp==snapshot.q);
 const auto capture=first->trend.grasp;
 periodic=true;assert(!queue.commit(*first,base+1000000,base+1000000,measured,speed));periodic=false;queue.reclaim();
 assert(queue.sample(base+20000000));
 source={919,2,base+20000000,base+220000000,0};wire.segment_id=2;goal[14]+=.001;
 assert(queue.snapshot(source.stamp,source.stamp,0,10000000,measured,snapshot));
 auto next=TrajectoryQueue::prepare_target(wire,source,snapshot,goal);
 assert(next->prediction.rigid&&next->trend.grasp==capture);
 assert(next->prediction.accepted||std::string(next->prediction.reason)=="prediction_error");
 assert(next->segment->sample(.02).q[14]>snapshot.q[14]);
 assert(next->trend.velocity[14]>0.);
 const auto state=next->segment->sample(0.);
 for(unsigned i=0;i<16;++i){assert(std::abs(state.q[i]-snapshot.q[i])<1e-10);assert(std::abs(state.v[i]-snapshot.v[i])<1e-10);assert(std::abs(state.a[i]-snapshot.a[i])<1e-9);}
 periodic=true;assert(!queue.commit(*next,source.stamp+1000000,source.stamp+1000000,measured,speed));periodic=false;queue.reclaim();
 for(int tick=0;tick<30;++tick){periodic=true;assert(queue.sample(source.stamp+tick*1000000));periodic=false;bounded(queue);}
 const int64_t stop_at=base+50000000;source={919,3,stop_at,stop_at+2000000000,2};wire.segment_id=3;
 assert(queue.snapshot(stop_at,stop_at,2,10000000,measured,snapshot));
 rejects([&]{TrajectoryQueue::prepare_target(wire,source,snapshot,goal);});
 wire.version=2;auto stop=TrajectoryQueue::prepare_target(wire,source,snapshot,goal);
 assert(stop->inner_reference&&!stop->trend.rigid&&!stop->prediction.rigid);
 assert(stop->trend.grasp==capture);
 periodic=true;assert(!queue.commit(*stop,stop_at+1000000,stop_at+1000000,measured,speed));periodic=false;queue.reclaim();
 for(int tick=0;tick<500;++tick){periodic=true;assert(queue.sample(stop_at+tick*1000000));periodic=false;bounded(queue);}
 assert(queue.phase(stop_at+499000000)==4);assert(!allocated&&!deleted);
 const int64_t restart=stop_at+600000000;
 assert(queue.snapshot(restart,restart,1,10000000,measured,snapshot,true));
 assert(snapshot.held_takeover&&snapshot.inner_reference&&snapshot.trend.grasp==capture);
 source={920,1,restart,restart+300000000,1};wire.version=3;wire.segment_id=1;
 auto recapture=TrajectoryQueue::prepare_target(wire,source,snapshot,snapshot.q);
 assert(recapture->inner_reference&&recapture->trend.grasp==capture);
 // New ordinary-arm/preparation takeover is the explicit scope boundary.
 wire.version=2;auto ordinary=TrajectoryQueue::prepare_target(wire,source,snapshot,snapshot.q);
 assert(!ordinary->inner_reference);

 std::cout<<"PASS explicit rigid recipe: common waist motion, committed grasp/trend, C2 adoption, original PAUSE, zero periodic allocation\n";
#endif
}

int replay_targets(bool rigid,bool trace){
 unsigned axes,count;std::cin>>axes>>count;assert(axes==16&&count);Wire wire;wire.version=rigid?3:2;
 double low,high,maxv=0,maxa=0,maxj=0;
 for(unsigned i=0;i<16;++i){std::cin>>low>>high>>wire.max_velocity[i]>>wire.max_acceleration[i]>>wire.max_jerk[i];maxv=std::max(maxv,wire.max_velocity[i]);maxa=std::max(maxa,wire.max_acceleration[i]);maxj=std::max(maxj,wire.max_jerk[i]);}
 std::array<double,16> measured{},speed{};for(auto& x:measured)std::cin>>x;
 std::vector<double> times(count),stamps(count);std::vector<std::array<double,16>> goals(count);
 for(unsigned i=0;i<count;++i){std::cin>>times[i]>>stamps[i];for(auto& x:goals[i])std::cin>>x;}assert(std::cin.good());
 TrajectoryQueue queue;unsigned next=0,accepted=0,fallback=0,samples=0;uint64_t sequence=0;bool paused=false;double ratio=0.;
 const auto ns=[](double x){return int64_t(std::llround(x*1e9));};const int64_t base=10000000000LL;
 for(int tick=0;tick<=int(std::ceil((times.back()+1.5)*1000));++tick){const double t=tick*.001;const int64_t now=base+ns(t);
  while(next<count&&times[next]<=t+1e-9){Meta source{1234,++sequence,base+ns(stamps[next]),base+ns(stamps[next])+maximum_target_ttl,sequence==1?uint8_t(1):uint8_t(0)};wire.segment_id=sequence;
   TargetSnapshot snapshot;assert(queue.snapshot(now,now,source.operation,10000000,measured,snapshot));
   auto prepared=TrajectoryQueue::prepare_target(wire,source,snapshot,goals[next],maxv,maxa,maxj);
   if(rigid){accepted+=prepared->prediction.accepted;fallback+=!prepared->prediction.accepted;}
   periodic=true;const auto error=queue.commit(*prepared,now+1000000,now+1000000,measured,speed);periodic=false;assert(!error);queue.reclaim();++next;
  }
  if(sequence&&!paused&&t>=stamps.back()+maximum_target_ttl*1e-9-.06){Meta pause{1234,++sequence,now,now+2000000000,2};wire.version=2;wire.segment_id=sequence;TargetSnapshot snapshot;
   assert(queue.snapshot(now,now,2,10000000,measured,snapshot));auto stop=TrajectoryQueue::prepare_target(wire,pause,snapshot,measured,maxv,maxa,maxj);
   periodic=true;const auto error=queue.commit(*stop,now+1000000,now+1000000,measured,speed);periodic=false;assert(!error);queue.reclaim();paused=true;
  }
  if(!sequence)continue;
  periodic=true;const bool valid=queue.sample(now);periodic=false;assert(valid);++samples;
  if(trace&&tick%20==0){std::cout<<std::setprecision(17)<<"SAMPLE "<<t;for(double x:queue.q)std::cout<<' '<<x;std::cout<<'\n';}
  for(unsigned i=0;i<16;++i){assert(std::isfinite(queue.q[i])&&queue.q[i]>=lower[i]-1e-8&&queue.q[i]<=upper[i]+1e-8);ratio=std::max({ratio,std::abs(queue.v[i])/wire.max_velocity[i],std::abs(queue.a[i])/wire.max_acceleration[i],std::abs(queue.j[i])/wire.max_jerk[i]});}
 }
 assert(ratio<=1.00001&&paused&&queue.phase(base+ns(times.back()+1.5))==4&&!allocated&&!deleted);
 if(rigid)assert(accepted>0&&accepted+fallback==count);
 std::cout<<"REPLAY_OK goals="<<count<<" rigid="<<rigid<<" geometric="<<accepted<<" fallback="<<fallback<<" samples="<<samples<<" maximum_dynamic_ratio="<<ratio<<" periodic_allocations="<<allocated<<" periodic_deletions="<<deleted<<" original_pause=1\n";return 0;
}
void independent_waist_timing(){
 using namespace bindu::execution;
 auto measured=seed(),goal=measured;measured[5]=-.14;goal[5]=-1.28;goal[14]+=.15;goal[15]+=.1;
 Wire wire;wire.segment_id=1;wire.max_velocity.fill(1.25);wire.max_acceleration.fill(4.5);wire.max_jerk.fill(162.);
 for(unsigned i=14;i<16;++i){wire.max_velocity[i]=.6;wire.max_acceleration[i]=3.6;wire.max_jerk[i]=259.2;}
 const int64_t base=1000000000;Meta source{929,1,base,base+maximum_target_ttl,1};
 TrajectoryQueue queue;TargetSnapshot snapshot;assert(queue.snapshot(base,base,1,10000000,measured,snapshot));
 TargetTuning tuning;tuning.separate_waist=true;
 auto prepared=TrajectoryQueue::prepare_target(wire,source,snapshot,goal,1.25,4.5,259.2,tuning);
 std::array<PreparedSegment,2> groups;
 for(unsigned group=0;group<2;++group){
  const unsigned first=group?14:0,last=group?16:14;JointLimits limits;JointState initial;
  for(unsigned i=first;i<last;++i){limits.push_back({lower[i],upper[i],wire.max_velocity[i],wire.max_acceleration[i],wire.max_jerk[i]});initial.q.push_back(measured[i]);}
  initial.v.assign(last-first,0.);initial.a=initial.j=initial.v;
  groups[group]=PreparedSegment::tracking_target(limits,initial,std::vector<double>(goal.begin()+first,goal.begin()+last),std::vector<double>(last-first,0.),0.,30.,5.);
 }
 assert(groups[1].end()<groups[0].end());
 const auto waist_end=prepared->segment->sample(groups[1].end());
 assert(std::abs(waist_end.q[14]-goal[14])<1e-9&&std::abs(waist_end.v[14])<1e-9);
 for(double t=0.;t<=prepared->segment->end()+.1;t+=.001){
  const auto actual=prepared->segment->sample(t);
  for(unsigned group=0;group<2;++group){
   const auto expected=groups[group].sample(t);const unsigned first=group?14:0;
   for(unsigned i=0;i<expected.q.size();++i){const unsigned axis=first+i;
    assert(std::abs(actual.q[axis]-expected.q[i])<1e-8&&std::abs(actual.v[axis]-expected.v[i])<1e-8&&std::abs(actual.a[axis]-expected.a[i])<1e-7);
    assert(actual.q[axis]>=lower[axis]-1e-9&&actual.q[axis]<=upper[axis]+1e-9);
    assert(std::abs(actual.v[axis])<=wire.max_velocity[axis]+1e-8&&std::abs(actual.a[axis])<=wire.max_acceleration[axis]+1e-8&&std::abs(actual.j[axis])<=wire.max_jerk[axis]+1e-6);
   }
  }
 }
 auto common=TrajectoryQueue::prepare_target(wire,source,snapshot,goal,1.25,4.5,259.2);
 assert(std::abs(common->segment->sample(groups[1].end()).q[14]-goal[14])>1e-3);
 std::array<double,16> speed{};
 periodic=true;assert(!queue.commit(*prepared,base+1000000,base+1000000,measured,speed));assert(queue.sample(base+100000000));periodic=false;
 assert(queue.deadline()==source.expires);queue.reclaim();
 source={929,2,base+100000000,base+100000000+maximum_target_ttl,0};wire.segment_id=2;
 assert(queue.snapshot(source.stamp,source.stamp,0,10000000,measured,snapshot));
 goal[14]+=.002;goal[15]-=.001;
 auto continuation=TrajectoryQueue::prepare_target(wire,source,snapshot,goal,1.25,4.5,259.2,tuning);
 assert(continuation->trend.velocity[14]>0.&&continuation->trend.velocity[15]<0.);
 JointLimits waist_limits;JointState waist_seed;
 for(unsigned i=14;i<16;++i){waist_limits.push_back({lower[i],upper[i],wire.max_velocity[i],wire.max_acceleration[i],wire.max_jerk[i]});waist_seed.q.push_back(snapshot.q[i]);waist_seed.v.push_back(snapshot.v[i]);waist_seed.a.push_back(snapshot.a[i]);waist_seed.j.push_back(0.);}
 const auto waist=PreparedSegment::tracking_target(waist_limits,waist_seed,std::vector<double>(goal.begin()+14,goal.end()),
   std::vector<double>(continuation->trend.velocity.begin()+14,continuation->trend.velocity.end()),0.,30.,5.);
 for(double t=0.;t<=waist.end()+.1;t+=.001){const auto actual=continuation->segment->sample(t),expected=waist.sample(t);
  for(unsigned i=0;i<2;++i){assert(std::abs(actual.q[14+i]-expected.q[i])<1e-8&&std::abs(actual.v[14+i]-expected.v[i])<1e-8&&std::abs(actual.a[14+i]-expected.a[i])<1e-7);}
 }
 const auto start=continuation->segment->sample(0.);
 for(unsigned i=0;i<16;++i){assert(std::abs(start.q[i]-snapshot.q[i])<1e-9&&std::abs(start.v[i]-snapshot.v[i])<1e-8&&std::abs(start.a[i]-snapshot.a[i])<1e-7);}
 periodic=true;assert(!queue.commit(*continuation,source.stamp+1000000,source.stamp+1000000,measured,speed));assert(queue.sample(source.stamp+20000000));periodic=false;queue.reclaim();
 source={929,3,base+140000000,base+2140000000,2};wire.segment_id=3;
 assert(queue.snapshot(source.stamp,source.stamp,2,10000000,measured,snapshot));
 auto stop=TrajectoryQueue::prepare_target(wire,source,snapshot,goal,1.25,4.5,259.2,tuning);
 auto original_stop=TrajectoryQueue::prepare_target(wire,source,snapshot,goal,1.25,4.5,259.2);
 assert(stop->segment->end()==original_stop->segment->end());
 for(double t=0.;t<=stop->segment->end()+.1;t+=.001){const auto a=stop->segment->sample(t),b=original_stop->segment->sample(t);assert(a.q==b.q&&a.v==b.v&&a.a==b.a);}
 periodic=true;assert(!queue.commit(*stop,source.stamp+1000000,source.stamp+1000000,measured,speed));assert(queue.sample(source.stamp+1900000000));periodic=false;queue.reclaim();
 assert(queue.phase(source.stamp+1900000000)==4&&!allocated&&!deleted);
 std::cout<<"PASS independent waist timing: standalone group curves, early waist hold, C2 adoption, limits, original deadline/PAUSE and zero periodic allocation\n";
}
void check_prepared_replay_recipes(){
 const auto measured=seed();Meta source{7,1,1000000000,1400000000,1};TargetSnapshot snapshot;
 for(unsigned version:{4u,5u}){
  Wire wire;wire.version=version;wire.segment_id=1;wire.effective_at_ns=1010000000;
  wire.piece_start={0.};wire.duration=wire.source_duration={1.};wire.source_elapsed={0.};
  wire.control_count.assign(16,6);for(double q:measured)wire.controls.insert(wire.controls.end(),6,q);
  auto result=TrajectoryQueue::prepare_replay(wire,source,snapshot,.25,.5,162.);
  assert(result->replay&&result->inner_reference==(version==4));
  const auto sample=result->segment->sample(.5);for(unsigned i=0;i<16;++i)assert(std::abs(sample.q[i]-measured[i])<1e-12);
  wire.version=1;rejects([&]{TrajectoryQueue::prepare(wire,source,.25,.5,162.);});
 }
}
void held_replay_offset(){
 using namespace bindu::execution;
 JointLimits limits;for(unsigned i=0;i<16;++i)limits.push_back({lower[i],upper[i],.25,.5,162.});
 auto measured=seed();std::array<double,16> speed{};
 JointState initial;initial.q.assign(measured.begin(),measured.end());initial.v.assign(16,0.);initial.a=initial.v;
 const auto wire=[](const PreparedSegment& segment,uint64_t id,int64_t effective){
  Wire w;w.segment_id=id;w.effective_at_ns=effective;
  for(const auto& d:segment.describe()){
   w.piece_start.push_back(d.start);w.duration.push_back(d.duration);w.source_duration.push_back(d.source_duration);w.source_elapsed.push_back(d.source_elapsed);
   for(const auto& axis:d.controls){w.control_count.push_back(axis.size());w.controls.insert(w.controls.end(),axis.begin(),axis.end());}
  }
  return w;
 };
 // Nominal held-reference offsets up to and including 1 degree are accepted.
 // The larger measured-following budget remains independent of this boundary.
 for(double offset: {-.017454292519943295,-.017453292519943295,.0015192079031260824,
                      .017453292519943295,.017454292519943295}){
  TrajectoryQueue held;
  Wire first;first.segment_id=1;TargetSnapshot starting;
  assert(held.snapshot(1000000000,1000000000,1,20000000,measured,starting));
  auto parked=TrajectoryQueue::prepare_target(first,Meta{91,1,1000000000,1250000000,1},starting,measured,.25,.5,162.);
  assert(!held.commit(*parked,1000000000,1000000000,measured,speed));
  TargetSnapshot braking;
  assert(held.snapshot(1050000000,1050000000,2,20000000,measured,braking));
  Wire pause;pause.version=2;pause.segment_id=2;pause.max_velocity.fill(.25);
  pause.max_acceleration.fill(.5);pause.max_jerk.fill(162.);
  auto stop=TrajectoryQueue::prepare_target(pause,Meta{91,2,1050000000,3050000000,2},
                                           braking,measured,.25,.5,162.);
  assert(!held.commit(*stop,1050000000,1050000000,measured,speed));
  assert(held.sample(1300000000)&&held.phase(1300000000)==4);
  JointState start=initial;start.q[0]+=offset;
  auto replay=PreparedSegment::target(limits,start,start.q,0.,30.,.2);
  auto full=wire(replay,1,1450000000);full.version=4;
  TargetSnapshot snapshot;snapshot.held_takeover=true;
  auto ready=TrajectoryQueue::prepare_replay(full,Meta{92,1,1400000000,1650000000,1},snapshot,.25,.5,162.);
  const char* error=held.commit(*ready,1400000000,1400000000,measured,speed);
  if(std::abs(offset)<=.017453292519943295)assert(!error);
  else assert(error&&std::string(error)=="trajectory_hold_discontinuous");
 }
 std::cout<<"PASS held replay nominal offset accepts observed error and +/-1 degree; larger offsets rejected\n";
}
void field_waist_merge(){
 // Orin vr_4686e6872926, seq519: a certified brake contains sub-nanosecond
 // phases. Refitting endpoint q/v/a when joining groups rejected this input.
 using namespace bindu::execution;
 Wire wire;wire.segment_id=519;
 wire.max_velocity={1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,1.0,0.6,0.6};
 wire.max_acceleration={4.5,4.5,4.5,4.5,4.5,4.5,4.5,4.5,4.5,4.5,4.5,4.5,4.5,4.5,3.6,3.6};
 wire.max_jerk={162.0,162.0,162.0,162.0,162.0,162.0,162.0,162.0,162.0,162.0,162.0,162.0,162.0,162.0,259.2,259.2};
 Meta source{1794539686732609024,519,1794539705523719168,1794539707023719168,0};
 TargetSnapshot snapshot;snapshot.valid=true;
 snapshot.q={-0.4986129464870928,0.48609403507677573,0.6045184362399391,-0.7747257383355848,-1.0106307861768211,0.28419300519015456,1.2920171955969086,0.06946056336164472,-0.7473123073577882,-0.2956268489360809,0.06773483753204346,0.16912138462066648,-0.07880826294422148,0.8689042329788242,-0.19658923149108887,0.0499262809753418};
 snapshot.v={-0.47811133542827305,0.25776167461504124,0.4446900817124788,-0.08161926779109983,0.4309885820269663,-0.5742889353411177,0.5552831776567604,1.287526214727615e-16,5.972937907274406e-15,0.0,0.0,0.0,0.0,-2.0625420596346164e-14,0.0,0.0};
 snapshot.a={-4.05478569960665,2.742438310840239,3.450106981077762,-0.3994591792094896,2.8057234930018495,-3.6798774917413577,3.127274111414647,9.59976159016729e-15,3.6640723054523735e-14,0.0,0.0,0.0,0.0,-9.58101026029587e-14,0.0,0.0};
 snapshot.effective_ros=1794539705627640859;
 snapshot.trend.goal={-0.5102657388120584,0.48729583013133204,0.6175367631332931,-0.7772083132357038,-1.0276225318132903,0.2773644363880158,1.2884125175709962,0.06946056336164474,-0.7473123073577881,-0.29562684893608093,0.06773483753204346,0.1691213846206665,-0.0788082629442215,0.8689042329788208,-0.19658923149108887,0.0499262809753418};
 snapshot.trend.velocity={-0.5637145382197322,0.3604218356377706,0.4897748193636878,-0.07786427487747143,0.6114885911113767,-0.6536293973881686,0.6536293973586614,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0,0.0};
 snapshot.trend.stamp=1794539705479993600;snapshot.trend.session=source.session;
 const std::array<double,16> goal={-0.5261501475286432,0.4884896106797677,0.6259792676465435,-0.7823985473607974,-1.0168700006308022,0.24347302675247193,1.3100706233274617,0.06946056336164474,-0.7473123073577881,-0.29562684893608093,0.06773483753204346,0.1691213846206665,-0.0788082629442215,0.8689042329788208,-0.19658923149108887,0.0499262809753418};
 TargetTuning tuning;tuning.separate_waist=true;
 auto ready=TrajectoryQueue::prepare_target(wire,source,snapshot,goal,1.25,4.5,259.2,tuning);
 assert(ready->source.expires==source.expires&&ready->segment->pieces()>2);
 JointLimits limits;std::vector<double> hint;
 const double dt=(source.stamp-snapshot.trend.stamp)*1e-9;
 for(unsigned i=0;i<16;++i){
  limits.push_back({lower[i],upper[i],wire.max_velocity[i],wire.max_acceleration[i],wire.max_jerk[i]});
  const double raw=std::clamp((goal[i]-snapshot.trend.goal[i])/dt,-.8*wire.max_velocity[i],.8*wire.max_velocity[i]);
  hint.push_back(goal[i]==snapshot.trend.goal[i]?0.:snapshot.trend.velocity[i]+dt/(dt+.04)*(raw-snapshot.trend.velocity[i]));
 }
 std::array<PreparedSegment,2> groups;
 for(unsigned g=0;g<2;++g){
  const unsigned first=g?14:0,last=g?16:14;
  JointState seed;
  for(unsigned i=first;i<last;++i){seed.q.push_back(snapshot.q[i]);seed.v.push_back(snapshot.v[i]);seed.a.push_back(snapshot.a[i]);seed.j.push_back(0.);}
  groups[g]=PreparedSegment::tracking_target(JointLimits(limits.begin()+first,limits.begin()+last),seed,
    std::vector<double>(goal.begin()+first,goal.begin()+last),std::vector<double>(hint.begin()+first,hint.begin()+last),0.,30.,5.);
 }
 for(const auto& piece:ready->segment->describe())for(double t:{piece.start,piece.start+piece.duration/2,piece.start+piece.duration}){
  const auto actual=ready->segment->sample(t);
  for(unsigned g=0;g<2;++g){const auto expected=groups[g].sample(t);const unsigned first=g?14:0;
   for(unsigned i=0;i<expected.q.size();++i){
    assert(std::abs(actual.q[first+i]-expected.q[i])<1e-12);
    assert(std::abs(actual.v[first+i]-expected.v[i])<1e-10);
    assert(std::abs(actual.a[first+i]-expected.a[i])<1e-9);
    // Jerk may jump at exact phase boundaries; compare only interiors.
    if(t>piece.start&&t<piece.start+piece.duration)assert(std::abs(actual.j[first+i]-expected.j[i])<1e-8);
    assert(std::abs(actual.j[first+i])<=limits[first+i].jerk+1e-8);
   }
  }
 }
 std::cout<<"FIELD_WAIST_MERGE_OK pieces="<<ready->segment->pieces()<<" original_expiry=1\n";
}
int main(int argc,char** argv){if(argc==2&&std::string(argv[1])=="--waist-field"){field_waist_merge();return 0;}if(argc==2&&std::string(argv[1])=="--ttl"){target_pause_window();return 0;}held_replay_offset();if(argc==2&&std::string(argv[1])=="--held-offset")return 0;check_prepared_replay_recipes();if(argc>1)return replay_targets(argc==2,argc>3&&std::string(argv[3])=="--trace");field_waist_merge();independent_waist_timing();tool_reference_reserve();rigid_reference_recipe();target_trend_history();configurable_target_tuning();velocity_target_generation();allowed_limit_seeds();stream(20,false);stream(10,false);stream(20,true);stream(10,true);stale_and_invalid();target_pause_window();}
