#include <romujoco/stepper.hpp>

#include <array>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <vector>

namespace {
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
mjData* injection_target = nullptr;
bool inject_acceleration = false;
void inject_control(const mjModel*, mjData* data) {
  if (data == injection_target && inject_acceleration) {
    data->qfrc_applied[0] = std::numeric_limits<mjtNum>::quiet_NaN();
    inject_acceleration = false;
  }
}
void log_message(const mjLogMessage* message) {
  if (message->level >= mjLOG_WARNING) {
    std::cerr << message->subject << '\n';
  }
}
struct Callbacks {
  Callbacks() : control(mjcb_control), logger(mju_setLogHandler(log_message)) {
    mjcb_control = inject_control;
  }
  ~Callbacks() {
    mjcb_control = control;
    mju_setLogHandler(logger);
  }
  mjfGeneric control;
  mjfLogHandler logger;
};
enum class Fault { kNone, kPosition, kVelocity, kAcceleration };
void inject(mjData& data, Fault fault) {
  injection_target = &data;
  inject_acceleration = fault == Fault::kAcceleration;
  if (fault == Fault::kPosition) {
    data.qpos[0] = std::numeric_limits<mjtNum>::quiet_NaN();
  }
  if (fault == Fault::kVelocity) {
    data.qvel[0] = std::numeric_limits<mjtNum>::infinity();
  }
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  using Stepper = romujoco::Stepper;
  using Status = Stepper::Status;
  Callbacks callbacks;
  const auto timer = mjcb_time;
  for (bool autoreset : {true, false}) {
    for (bool historical : {false, true}) {
      for (Fault fault : {Fault::kPosition, Fault::kVelocity, Fault::kAcceleration, Fault::kNone}) {
        std::string error;
        auto simulation = romujoco::Simulation::load(argv[1], error);
        check(bool(simulation), error.c_str());
        auto& model = simulation->model();
        auto& data = simulation->data();
        std::vector<mjtNum> initial(mj_stateSize(&model, mjSTATE_INTEGRATION));
        mj_getState(&model, &data, initial.data(), mjSTATE_INTEGRATION);
        if (historical) {
          // Generate an actual prior native warning, then restore only integration
          // state: warning counters deliberately remain native, including at t=0.
          inject(data, fault == Fault::kNone ? Fault::kPosition : fault);
          simulation->step();
          mj_setState(&model, &data, initial.data(), mjSTATE_INTEGRATION);
          simulation->forward();
        } else {
          simulation->step();  // Test nonzero pre-time as well as t=0 collision.
        }
        if (!autoreset) {
          model.opt.disableflags |= mjDSBL_AUTORESET;
        }
        using DataOwner = std::unique_ptr<mjData, decltype(&mj_deleteData)>;
        DataOwner raw(mj_copyData(nullptr, &model, &data), mj_deleteData);
        check(bool(raw), "Raw native data copy");
        const auto before_time = data.time;
        inject(*raw, fault);
        mj_step(&model, raw.get());
        inject(data, fault);
        Stepper stepper;
        stepper.set_paced(false);
        const auto result = stepper.advance(*simulation);
        if (fault == Fault::kNone && !historical) {
          check(result == Status::kOk && !stepper.is_paused(), "Healthy step must be kOk");
        } else {
          check(result != Status::kOk && result != Status::kNotDue && stepper.is_paused(),
                "Observed numerical fault or ambiguity must pause");
          if (!autoreset) {
            check(result == Status::kDiverged, "Disabled autoreset cannot report reset");
          }
          if (autoreset && (fault == Fault::kPosition || fault == Fault::kVelocity)) {
            check(result == Status::kAutoReset, "Native checked pre-state proves autoreset");
          }
          if (fault == Fault::kNone) {
            check(result == Status::kDiverged,
                  "Historical t=0 collision is conservatively divergent");
          }
        }
        check(data.time == raw->time, "SDK time agrees with actual native behavior");
        for (const int warning : {mjWARN_BADQPOS, mjWARN_BADQVEL, mjWARN_BADQACC}) {
          check(data.warning[warning].number == raw->warning[warning].number &&
                    data.warning[warning].lastinfo == raw->warning[warning].lastinfo,
                "SDK must not clear or rewrite native warning observations");
        }
        const auto stopped_time = data.time;
        if (stepper.is_paused()) {
          check(stepper.advance(*simulation) == Status::kPaused && data.time == stopped_time,
                "Fault does not automatically resume");
          injection_target = nullptr;
          inject_acceleration = false;
          simulation->reset();
          simulation->forward();
          stepper.resync(*simulation);
          check(stepper.is_paused(), "Resync preserves fault pause");
          stepper.resume();
          check(stepper.advance(*simulation) == Status::kOk,
                "Explicit valid-state recovery resumes");
        }
        std::cout << "autoreset=" << autoreset << " historical=" << historical
                  << " fault=" << int(fault) << " before=" << before_time
                  << " native_after=" << raw->time << " status=" << int(result) << '\n';
      }
    }
  }
  // A stale pre-step qacc is overwritten by forward dynamics; it is not itself
  // proof that the native BADQACC check fired.
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  simulation->data().qacc[0] = std::numeric_limits<mjtNum>::quiet_NaN();
  Stepper healthy;
  healthy.set_paced(false);
  check(healthy.advance(*simulation) == Status::kOk,
        "Do not invent a qacc event from overwritten scratch");
  check(mjcb_time == timer, "Numerical observation must not replace global timer");
  std::cout << "Native numerical warnings/autoreset ambiguity and explicit recovery PASS\n";
}
