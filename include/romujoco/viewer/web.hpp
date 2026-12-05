#pragma once

#include <romujoco/simulation.hpp>

#include <cstdint>
#include <memory>
#include <string>

namespace romujoco::viewer {

// Non-owning presentation of one authoritative Simulation. Public calls are
// serialized by its application/physics writer; no network thread accesses it.
class __attribute__((visibility("default"))) Web {
 public:
  struct Config {
    std::string bind_address = "127.0.0.1";
    std::uint16_t port = 8080;
    std::string assets_directory;
    std::string allowed_origin;
  };
  enum class State { kRunning, kModelUnavailable, kFailed, kStopped };
  enum class RunIntent { kNone, kRun, kPause };
  enum class Event { kNone, kSingleStep, kReset };
  struct ControlRequest {
    RunIntent run = RunIntent::kNone;
    Event event = Event::kNone;
  };

  static std::unique_ptr<Web> start(Simulation& simulation, const Config& config,
                                     std::string& error);
  ~Web();
  Web(const Web&) = delete;
  Web& operator=(const Web&) = delete;
  Web(Web&&) = delete;
  Web& operator=(Web&&) = delete;

  // Freshness and cadence belong to the caller. True means immutable handoff,
  // including with no clients; no socket/ACK wait, implicit step or forward.
  bool publish();
  // Claim once per writer boundary and execute immediately; no cached replay.
  ControlRequest poll_control();
  // Same owner/model, explicit mutation: invalidate first, then rebuild.
  bool restart_model(std::string& error);
  // Stop/join before destroying/replacing Simulation; does not stop physics.
  void stop() noexcept;
  State state() const noexcept;
  std::string url() const;
  std::string last_error() const;

 private:
  __attribute__((visibility("hidden"))) Web();
  struct __attribute__((visibility("hidden"))) Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace romujoco::viewer
