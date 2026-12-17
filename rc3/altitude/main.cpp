// Host-only PX4 v1.13.3 estimator experiment. No ROS, uORB, target or command transport.
// Simulation time drives the trajectory regardless of the guard verdict. Never arm on this result.
#include "EKF/ekf.h"
#include "EKF/sensor_range_finder.hpp"
#include "sensor_simulator/sensor_simulator.h"
#include "height_guard.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using Guard = clover_core::HeightGuard;
using namespace std::chrono;
static void check(bool ok, const char *why) {
  if (!ok) { std::fprintf(stderr, "Assertion failed: %s\n", why); std::exit(1); }
}

enum class Path { Old, Current, Observe };
enum class Input {
  Normal, Clipped, Silent, StuckReady, NoSignal, Wrap, SignalFail, Fault, UnknownReady,
  Delayed, BadTimestamp, Spike, FrozenMm, MutedEcho, SameCode, AnotherSurface
};
struct Sample {
  int mm, status, low_polls, age_ms;
  bool signal_ok;
};

struct Decision {
  bool primary{}, ground{}, estimator{};
  float metres{}, lower_limit{};
};

// The old stack has no StreamCount gate. Current RC4 separates the two channels.
// Observe is evaluated only in the isolated EKF: the unaltered sample is below
// the declared range. It never counts as a valid primary reading in HeightGuard.
static Decision classify(Path path, Sample s) {
  Decision d;
  d.metres = static_cast<float>(s.mm / 1000.0);
  if (s.mm < 0 || s.mm > 4000 || s.age_ms < 0 || s.age_ms > 350 || !s.signal_ok) return d;
  if (path == Path::Old) {
    d.estimator = s.status == 0 || s.status == 6 || s.status == 7 || s.status == 11;
    // The old topic carried these samples. A parallel guard observes the same data.
    d.primary = d.estimator;
    return d;
  }
  if (!s.mm) return d;
  d.primary = s.mm >= 50 && (s.status == 0 || s.status == 6 || s.status == 11);
  d.ground = s.mm < 50 && (s.status == 0 || s.status == 3);
  d.estimator = d.primary;
  if (path == Path::Observe) {
    d.lower_limit = 0.05f;
    // Autonomous ranging need not increment StreamCount. The native driver
    // must have observed not-ready since the previous read and clear.
    if (s.low_polls <= 0) return Decision{};
    // A clipped sample is excluded even when the numeric range is positive.
    if (d.ground && s.status == 0) d.estimator = true;
  }
  return d;
}

// Unit conversion mirrors MAVROS distance_sensor.cpp (double literal), then
// mavlink_receiver.cpp and streams/DISTANCE_SENSOR.hpp (float multipliers).
// Unknown quality on the ROS bridge becomes -1 internally. The echo in this
// PX4 version carries neither the ST status nor a sample sequence.
struct Wire {
  static uint16_t cm(float m) { return static_cast<uint16_t>(m / 1E-2); }
  static float rx(float m) { return static_cast<float>(cm(m)) * 1e-2f; }
  static uint16_t tx(float m) { return static_cast<uint16_t>(m * 1e2f); }
  static int quality(int q) { return q == 0 ? -1 : 100 * (q - 1) / 99; }
  static constexpr uint8_t MAVLINK_V20=253, FRAMING_OK=1;
  struct Header { std::string frame_id{"ep:1000"}; } header;
  uint8_t magic{MAVLINK_V20}, framing_status{FRAMING_OK}, sysid{1}, compid{1};
  uint32_t msgid{132};
  uint8_t len{14};
  std::array<uint64_t,2> payload64{};
  template<typename T> void put(int offset,T v) {
    std::memcpy(reinterpret_cast<uint8_t *>(payload64.data())+offset,&v,sizeof v);
  }
  Wire(unsigned ms, float distance, float min) {
    put(0,static_cast<uint32_t>(ms));
    put(4,tx(min)); put(6,tx(rx(4.f))); put(8,tx(distance));
    put(10,uint8_t(0)); put(11,uint8_t(0)); put(12,uint8_t(25)); put(13,uint8_t(1));
  }
};

struct Case {
  const char *name;
  Path path;
  Input input{Input::Normal};
  int floor_mm{10};
  int gap_ms{};
  int interrupt_at{};
  bool plateau{};
};

struct Run {
  int first_rng{-1}, ground_rng{}, before{}, after{}, final_rng{};
  int inputs{}, zero_cm{}, ground_ok{}, near_decoded{}, fault_ms{-1};
  int invalidations{}, selected{}, ekf_inputs{};
  int healthy_before{}, first_healthy_air{-1}, baro_return{-1}, rng_return{-1};
  int first_z_reset{-1}, first_vz_reset{-1};
  double z0{}, sigma0{}, max_residual{};
  uint64_t fingerprint{1469598103934665603ULL};
  void add(int v) { fingerprint = (fingerprint ^ static_cast<unsigned>(v)) * 1099511628211ULL; }
};

static constexpr int lift=22000;
static constexpr int resume=lift+9000;

static Run run(Case c, int begin_ms) {
  auto ekf = std::make_shared<Ekf>();
  SensorSimulator sim(ekf);
  auto p=ekf->getParamHandle();
  p->vdist_sensor_type=2;
  p->fusion_mode=26;
  p->range_aid=1;
  p->rng_gnd_clearance=.10f;
  p->range_delay_ms=5;
  p->range_valid_quality_s=1;
  p->ev_delay_ms=0;
  p->flow_delay_ms=0;
  p->range_noise=.1f;
  p->baro_noise=3.5f;
  // Independent copy of the PX4 range checks, on the input timeline with
  // level attitude and no fusion-buffer delay. No imposed ground validity.
  // This is a diagnostic only, never an input to EKF2 or the guard.
  estimator::sensor::SensorRangeFinder shadow;
  shadow.setPitchOffset(p->rng_sens_pitch);
  shadow.setCosMaxTilt(p->range_cos_max_tilt);
  shadow.setQualityHysteresis(p->range_valid_quality_s);
  ekf->init(0);
  sim.runMicroseconds(100000);
  sim._rng.setRateHz(10);
  sim.stopRangeFinder();
  Guard guard;
  guard.state(false,true,false,true);
  Run r;
  int last_update=-1;
  bool selected=false, have_buffer=false;
  double prev_z{},prev_v{};
  bool started=false;
  unsigned previous_reset=0, previous_vz_reset=0;
  for (int i=100;i<(c.plateau ? 41000 : 33000);i+=10) {
    const bool air=i>=lift;
    ekf->set_in_air_status(air);
    ekf->set_vehicle_at_rest(!air);
    // On the staged trajectory the sensor never pauses. Only the motion
    // stops, for six seconds at 10 cm above the initial height.
    const bool second=c.plateau && i>=resume;
    const double t=std::clamp((i-(second ? resume : lift))/3000.,0.,1.);
    const double travel=c.plateau ? (second ? .5 : .1) : .6;
    const double h=(second ? .1 : 0.)+travel*(10*std::pow(t,3)-15*std::pow(t,4)+6*std::pow(t,5));
    const double a=travel*(60*t-180*t*t+120*t*t*t)/9.;
    sim._imu.setData(Vector3f{0.f,0.f,float(-CONSTANTS_ONE_G-a)},Vector3f{0.f,0.f,0.f});
    sim._baro.setData(122.2f+float(h));
    const int gap_at=c.interrupt_at ? c.interrupt_at : lift;
    const bool gap=i>=gap_at && i<gap_at+c.gap_ms;
    const bool due=i%100==0 && i>=begin_ms && !gap && c.input!=Input::Silent;
    Decision d{};
    if (due) {
      Sample s{c.floor_mm+int(std::lround(1000*h)),0,1,0,true};
      switch (c.input) {
        case Input::Clipped: if (s.mm<50) s.status=3; break;
        case Input::Wrap: if (s.mm<50) s.status=7; break;
        case Input::Fault: s.status=4; break;
        case Input::SignalFail: s.status=2; break;
        case Input::NoSignal: s.signal_ok=false; break;
        case Input::StuckReady: s.low_polls=i==begin_ms ? 1 : 0; break;
        case Input::UnknownReady: s.low_polls=-1; break;
        case Input::Delayed: if (i>=21000) s.age_ms=401; break;
        case Input::BadTimestamp: s.age_ms=-1; break;
        case Input::Spike: if (i==21500) s.mm=3500; break;
        case Input::FrozenMm: s.mm=c.floor_mm; break;
        case Input::SameCode: if (s.mm<50) s.mm=8; break;
        // Indistinguishable from a genuine stationary reading. The simulated
        // physical cause is different, no extra ground truth reaches the observer.
        case Input::AnotherSurface: if (!air || h<0.1) s.mm=10; break;
        default: break;
      }
      d=classify(c.path,s);
    }
    // Single downward uORB instance, fresh local reception, one generation per
    // update. EKF2::UpdateRangeSample consumes the first generation selecting
    // the instance. It reselects after more than one second without an update.
    if (selected && !d.estimator && i-last_update>1000) selected=false;
    const bool feed=d.estimator && selected;
    if (d.estimator) {
      if (!selected) ++r.selected;
      selected=true;
      last_update=i;
      if (!air) {
        ++r.inputs;
        if (Wire::cm(d.metres)==0) ++r.zero_cm;
      }
    }
    const uint64_t input_us=uint64_t(i)*1000;
    shadow.setDataReadiness(feed);
    if (feed) {
      have_buffer=true;
      shadow.setLimits(Wire::rx(d.lower_limit),Wire::rx(4.f));
      shadow.setSample({input_us,Wire::rx(d.metres),int8_t(Wire::quality(0))});
      if (!air) ++r.ekf_inputs;
      sim._rng.setLimits(Wire::rx(d.lower_limit),Wire::rx(4.f));
      sim._rng.setData(Wire::rx(d.metres),Wire::quality(0));
      sim.startRangeFinder();
    } else sim.stopRangeFinder();
    if (have_buffer) shadow.runChecks(input_us,matrix::Dcmf{});
    if (shadow.isDataHealthy()) {
      if (!air) ++r.healthy_before;
      else if (r.first_healthy_air<0) r.first_healthy_air=i;
    }
    sim.runMicroseconds(10000);
    auto status=ekf->control_status_flags();
    const unsigned ms=unsigned(sim.getTime()/1000);
    if (r.first_rng<0 && status.rng_hgt) r.first_rng=int(ms);
    if (air && r.ground_rng && status.baro_hgt && r.baro_return<0) r.baro_return=int(ms);
    if (r.baro_return>=0 && status.rng_hgt && r.rng_return<0) r.rng_return=int(ms);
    auto now=Guard::Time{Guard::Clock::time_point{}+milliseconds(ms),int64_t(ms)*1000000};
    if (d.ground) guard.invalidate("near-only rangefinder sample",now);
    if (d.primary) guard.range(now,now.ros,d.metres);
    if (d.estimator && c.input!=Input::MutedEcho) {
      // Model the values PX4 would encode after receiving the selected input.
      // No captured or fabricated FCU response enters a live timer or service.
      Wire wire(ms,Wire::rx(d.metres),Wire::rx(d.lower_limit));
      auto decoded=clover_core::decode_px4_range(wire);
      if (decoded) {
        if (d.metres<.05f) ++r.near_decoded;
        guard.echo(now,now.ros,*decoded);
      } else guard.invalidate("invalid PX4 DISTANCE_SENSOR",now);
    }
    const double z=-ekf->getPosition()(2), v=-ekf->getVelocity()(2);
    const auto counter=static_cast<uint8_t>(ekf->get_quat_reset_count()+
      ekf->get_velNE_reset_count()+ekf->get_velD_reset_count()+
      ekf->get_posNE_reset_count()+ekf->get_posD_reset_count());
    const double var=ekf->getPositionVariance()(2);
    // Ideal synchronous vertical projections at 25 Hz. No use of private
    // control_status flags or reset deltas in any guard decision.
    if (i%40==0) {
      guard.local(now,now.ros,z);
      guard.odometry(now,now.ros,clover_core::Px4Odometry{
        sim.getTime(),z,v,counter,var});
    }
    if (!air) {
      r.add(int(d.primary)); r.add(int(d.ground)); r.add(int(d.estimator));
      r.add(int(d.metres*1000)); r.add(int(z*1000)); r.add(counter);
      const bool ready=guard.problem(now,true)==nullptr;
      if (ready && i%100==0) ++r.ground_ok;
      if (i==lift-10) {
        r.before=ekf->get_posD_reset_count();
        r.ground_rng=status.rng_hgt;
        r.z0=z; r.sigma0=std::sqrt(var);
        if (ready) { guard.begin(); guard.position_stream(true); started=true; }
      }
    } else {
      r.max_residual=std::max(r.max_residual,std::abs(z-prev_z-.005*(v+prev_v)));
      if (started && guard.problem(now,false)) {
        if (r.fault_ms<0) r.fault_ms=int(ms);
        if (!guard.faulted()) guard.invalidate("loss of flight evidence");
        if (guard.active()) { guard.end(); ++r.invalidations; }
      }
      if (r.fault_ms>=0) {
        check(!guard.active() && guard.faulted() && guard.problem(now,false),
              "a failed stream resumed on sensor recovery");
      }
    }
    prev_z=z; prev_v=v;
    if (air) r.after+=static_cast<uint8_t>(ekf->get_posD_reset_count()-previous_reset);
    if (air && r.first_z_reset<0 && ekf->get_posD_reset_count()!=previous_reset) r.first_z_reset=int(ms);
    if (air && r.first_vz_reset<0 && ekf->get_velD_reset_count()!=previous_vz_reset) r.first_vz_reset=int(ms);
    previous_reset=ekf->get_posD_reset_count();
    previous_vz_reset=ekf->get_velD_reset_count();
    r.final_rng=status.rng_hgt;
  }
  check(r.near_decoded==0,"a below-limit echo counted as valid");
  check(r.invalidations<=1,"automatic retry");
  if (c.floor_mm<50) check(!started && r.ground_ok==0, "near or missing sensor admitted");
  if (c.input==Input::Normal && c.floor_mm==120 && !c.interrupt_at) {
    check(started && r.ground_ok>0,"positive control failed");
    if (c.gap_ms>350) check(r.invalidations==1,"lost range did not trip");
  }
  if (c.floor_mm==120 && c.input!=Input::Normal) check(!started,"bad evidence accepted");
  std::printf("%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%.5f,%.5f,%d,%d,%d,%d,%.5f,%d,%d,%d,%d,%d,%d\n",
    c.name,begin_ms,c.gap_ms,r.inputs,r.zero_cm,r.first_rng,r.ground_rng,
    r.before,r.after,r.final_rng,r.ground_ok,r.z0,r.sigma0,r.ekf_inputs,r.selected,
    r.fault_ms,r.invalidations,r.max_residual,r.healthy_before,r.first_healthy_air,
    r.baro_return,r.rng_return,r.first_z_reset,r.first_vz_reset);
  return r;
}

int main() {
  check(Wire::cm(.01f)==0 && Wire::cm(.008f)==0 && Wire::cm(.028f)==2,"cm conversion");
  check(Wire::cm(.05f)==5 && Wire::tx(Wire::rx(.05f))==4,"lower limit conversion");
  check(classify(Path::Old,{0,0,1,0,true}).estimator,"legacy zero");
  check(!classify(Path::Observe,{0,0,1,0,true}).estimator,"invalid zero");
  check(Wire::quality(0)==-1 && Wire::quality(1)==0,"unknown vs invalid quality");
  check(!classify(Path::Current,{10,0,1,0,true}).estimator,"RC4 near");
  check(!classify(Path::Observe,{10,3,1,0,true}).estimator,"clipped status");
  check(classify(Path::Observe,{10,0,1,0,true}).estimator,"observed ready edge");
  check(!classify(Path::Observe,{10,0,0,0,true}).estimator,"ready stayed high");
  std::puts("case,first_ms,gap_ms,ground_inputs,zero_cm,first_rng_ms,rng_before,resets_before,"
            "resets_after,rng_final,ready_polls,z_before_enu,sigma_before,ekf_inputs_before,selections,"
            "guard_fault_ms,cancellations,max_vertical_residual,shadow_healthy_ground,"
            "shadow_first_healthy_air_ms,baro_return_ms,rng_return_ms,first_air_z_reset_ms,first_air_vz_reset_ms");
  using P=Path;
  using I=Input;
  for (int first : {3000,14000}) {
    for (int gap : {0,1600,6000}) {
      auto old=run({"legacy_valid",P::Old,I::Normal,10,gap},first);
      auto rc=run({"rc4",P::Current,I::Normal,10,gap},first);
      auto probe=run({"below_min",P::Observe,I::Normal,10,gap},first);
      run({"stand",P::Current,I::Normal,120,gap},first);
      if (!gap) {
        check(!rc.ground_rng && rc.first_rng>lift && rc.after>0,"silent control");
        check(old.ground_rng && probe.ground_rng && probe.first_rng<lift,"ground selection");
        check(probe.inputs==probe.zero_cm,"nominal 10 mm quantization");
      }
    }
    auto near=run({"fresh",P::Observe},first);
    auto frozen=run({"frozen_values",P::Observe,I::FrozenMm},first);
    auto blocked=run({"obstruction",P::Observe,I::AnotherSurface},first);
    check(near.ground_rng && frozen.ground_rng && !frozen.final_rng,"frozen control");
    check(near.ekf_inputs==near.inputs-1 && near.selected==1,"first generation selection");
    check(near.fingerprint==frozen.fingerprint && near.fingerprint==blocked.fingerprint,
      "ground observations unexpectedly distinguish the physical causes");
    for (auto c : std::vector<Case>{
      {"legacy_clipped",P::Old,I::Clipped}, {"legacy_wrap",P::Old,I::Wrap},
      {"legacy_stuck_ready",P::Old,I::StuckReady}, {"clipped",P::Observe,I::Clipped},
      {"fault",P::Observe,I::Fault}, {"no_signal",P::Observe,I::NoSignal},
      {"status2",P::Observe,I::SignalFail}, {"wrap",P::Observe,I::Wrap},
      {"no_sensor",P::Observe,I::Silent}, {"stuck_ready",P::Observe,I::StuckReady},
      {"unknown_readiness",P::Observe,I::UnknownReady}, {"eight_mm",P::Observe,I::SameCode},
      {"near_28mm",P::Observe,I::Normal,28}, {"near_49mm",P::Observe,I::Normal,49},
      {"late",P::Observe,I::Delayed,120}, {"future",P::Observe,I::BadTimestamp,120},
      {"spike",P::Observe,I::Spike,120}, {"no_echo",P::Observe,I::MutedEcho,120},
      {"loss_before",P::Observe,I::Normal,10,1600,21000},
      {"loss_during",P::Observe,I::Normal,10,1600,22400},
      {"loss_after",P::Observe,I::Normal,10,6000,24100},
      {"stand_before",P::Current,I::Normal,120,1600,21000}}) {
      const auto a=run(c,first);
      if (c.input==I::Silent || c.input==I::Fault || c.input==I::NoSignal ||
          c.input==I::Clipped || c.input==I::SignalFail ||
          (c.input==I::Wrap && c.path!=P::Old) || c.input==I::UnknownReady)
        check(a.inputs==0 && !a.ground_rng,"invalid sample used as ground evidence");
      if (c.input==I::StuckReady && c.path==P::Observe)
        check(a.inputs==1 && a.ekf_inputs==0 && a.first_rng<0 && !a.ground_rng,"stuck-high ready used");
    }
  }
  // After ten seconds without an in-range sample, PX4's own stuck check
  // requires >0.1 m variation. Ground initialization can hide this from
  // rng_hgt until the height fusion timeout, despite continuous traffic.
  const auto timeout=[](const Run &r) {
    check(r.ground_rng && !r.healthy_before && r.first_healthy_air>resume,
          "ground initialization mistaken for a healthy physical sample");
    check(r.baro_return>lift && r.baro_return<resume && r.first_vz_reset==r.baro_return,
          "missing velocity reset during height timeout");
    check(r.final_rng && r.rng_return>resume && r.first_z_reset==r.rng_return && r.after==1,
          "missing range re-entry and Z reset after staged climb");
  };
  for (int first : {3000,14000}) {
    auto old=run({"plateau_old",P::Old,I::Normal,10,0,0,true},first);
    auto rc=run({"plateau_rc4",P::Current,I::Normal,10,0,0,true},first);
    auto probe=run({"plateau_observe",P::Observe,I::Normal,10,0,0,true},first);
    auto stand=run({"plateau_stand",P::Current,I::Normal,120,0,0,true},first);
    check(!rc.ground_rng && rc.first_rng>resume && rc.first_z_reset==rc.first_rng,
          "unexpected early selection in silent control");
    timeout(probe);
    if (first==3000) {
      for (const Run *r : {&old,&stand})
        check(r->healthy_before>0 && r->first_healthy_air==lift && r->baro_return<0 &&
              r->after==0 && r->final_rng && !r->invalidations,"early in-range control");
    } else {
      timeout(old);
      timeout(stand);
      check(stand.invalidations==1 && stand.fault_ms>=stand.baro_return &&
            stand.fault_ms<stand.rng_return,"guard missed the velocity reset before Z reset");
    }
  }
  return 0;
}
