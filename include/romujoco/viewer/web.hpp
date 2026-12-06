#pragma once

#include <romujoco/visibility.hpp>

#include <romujoco/simulation.hpp>

#include <cstdint>
#include <memory>
#include <string>

namespace romujoco::viewer {

// Non-owning presentation of one authoritative Simulation. Public calls are
// serialized by its application/physics writer; no network thread accesses it.
class Web {
 public:
  struct Config {
    std::string bind_address = "127.0.0.1";
    std::uint16_t port = 8080;
    // Empty locates the bundled client relative to the loaded Viewer library.
    std::string assets_directory;
    // Non-loopback binds require an explicit trusted HTTP(S) origin.
    std::string allowed_origin;
  };
  enum class State { kRunning, kModelUnavailable, kFailed, kStopped };
  enum class RunIntent { kNone, kRun, kPause };
  enum class Event { kNone, kSingleStep, kReset };
  struct ControlRequest {
    RunIntent run = RunIntent::kNone;
    Event event = Event::kNone;
  };

  [[nodiscard]] ROMUJOCO_VIEWER_PUBLIC static std::unique_ptr<Web> start(Simulation& simulation,
                                                                         const Config& config,
                                                                         std::string& error);
  ROMUJOCO_VIEWER_PUBLIC ~Web();
  Web(const Web&) = delete;
  Web& operator=(const Web&) = delete;
  Web(Web&&) = delete;
  Web& operator=(Web&&) = delete;

  // Freshness and cadence belong to the caller. True means immutable handoff,
  // including with no clients; no socket/ACK wait, implicit step or forward.
  ROMUJOCO_VIEWER_PUBLIC bool publish();
  // Claim once per writer boundary and execute immediately; no cached replay.
  ROMUJOCO_VIEWER_PUBLIC ControlRequest poll_control();
  // Same owner/model, explicit mutation: invalidate first, then rebuild.
  ROMUJOCO_VIEWER_PUBLIC bool restart_model(std::string& error);
  // Stop/join before destroying/replacing Simulation; does not stop physics.
  ROMUJOCO_VIEWER_PUBLIC void stop() noexcept;
  ROMUJOCO_VIEWER_PUBLIC State state() const noexcept;
  ROMUJOCO_VIEWER_PUBLIC std::string url() const;
  ROMUJOCO_VIEWER_PUBLIC std::string last_error() const;

 private:
  Web();
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace romujoco::viewer
