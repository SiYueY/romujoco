#include <romujoco/viewer/web_viewer.hpp>

#include "../model_load.hpp"

#include <App.h>
#include <arpa/inet.h>
#include <dlfcn.h>
#include "state_payload.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <mutex>
#include <new>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string_view>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

namespace romujoco::viewer {
namespace {
using Clock = std::chrono::steady_clock;
using Bytes = std::shared_ptr<const std::string>;
constexpr std::size_t kModelLimit = 256 * 1024 * 1024;
constexpr std::size_t kFrameLimit = 1024 * 1024;
constexpr std::size_t kTransferLimit = 24;
constexpr std::size_t kClientLimit = 4;
constexpr std::size_t kConnectionLimit = 32;
constexpr std::size_t kTicketLimit = 24;
constexpr std::size_t kQueueLimit = 32;
constexpr std::string_view kPageMarker = "window.romujocoSession = null;";

void library_anchor() {
}

bool parse_size(std::string_view value, std::size_t& result) {
  if (value.empty()) {
    return false;
  }
  const auto parsed = std::from_chars(value.data(), value.data() + value.size(), result);
  return parsed.ec == std::errc{} && parsed.ptr == value.data() + value.size();
}

std::string token() {
  std::random_device random;
  std::ostringstream stream;
  for (int i = 0; i < 4; ++i) {
    stream << std::hex << std::setw(8) << std::setfill('0') << random();
  }
  return stream.str();
}

std::uint32_t crc32(std::string_view bytes) {
  static constexpr auto table = [] {
    std::array<std::uint32_t, 256> values{};
    for (std::uint32_t i = 0; i < values.size(); ++i) {
      auto value = i;
      for (int bit = 0; bit < 8; ++bit) {
        value = (value >> 1) ^ ((value & 1) ? 0xedb88320u : 0u);
      }
      values[i] = value;
    }
    return values;
  }();
  auto value = 0xffffffffu;
  for (unsigned char byte : bytes) {
    value = table[(value ^ byte) & 255] ^ (value >> 8);
  }
  return value ^ 0xffffffffu;
}

std::string json_string(std::string_view input) {
  std::string output = "\"";
  for (unsigned char byte : input) {
    if (byte == '"' || byte == '\\') {
      output += '\\';
    }
    if (byte == '\n') {
      output += "\\n";
    } else if (byte == '\r') {
      output += "\\r";
    } else if (byte == '\t') {
      output += "\\t";
    } else if (byte < 32) {
      output += '?';
    } else {
      output += static_cast<char>(byte);
    }
  }
  return output + '"';
}

bool normalize_origin(const std::string& input, std::string& origin, std::string& authority) {
  const auto prefix = input.compare(0, 7, "http://") == 0    ? 7u
                      : input.compare(0, 8, "https://") == 0 ? 8u
                                                             : 0u;
  if (!prefix || input.find('\0') != std::string::npos) {
    return false;
  }
  auto host_port = input.substr(prefix);
  if (host_port.empty() || host_port.find_first_of("/@?#\\% \t\r\n") != std::string::npos) {
    return false;
  }
  std::string host, port;
  if (host_port.front() == '[') {
    const auto end = host_port.find(']');
    if (end == std::string::npos) {
      return false;
    }
    const auto literal = host_port.substr(1, end - 1);
    in6_addr address{};
    char normalized[INET6_ADDRSTRLEN]{};
    if (inet_pton(AF_INET6, literal.c_str(), &address) != 1 ||
        !inet_ntop(AF_INET6, &address, normalized, sizeof(normalized))) {
      return false;
    }
    host = "[" + std::string(normalized) + "]";
    if (end + 1 < host_port.size()) {
      if (host_port[end + 1] != ':') {
        return false;
      }
      port = host_port.substr(end + 2);
      if (port.empty()) {
        return false;
      }
    }
  } else {
    const auto colon = host_port.find(':');
    host = host_port.substr(0, colon);
    if (host.empty() || host.find_first_not_of(
                            "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789.-") !=
                            std::string::npos) {
      return false;
    }
    if (colon != std::string::npos) {
      port = host_port.substr(colon + 1);
      if (port.empty()) {
        return false;
      }
    }
    std::transform(host.begin(), host.end(), host.begin(), [](unsigned char c) {
      return c >= 'A' && c <= 'Z' ? static_cast<char>(c + 32) : static_cast<char>(c);
    });
  }
  if (!port.empty()) {
    std::size_t number = 0;
    if (!parse_size(port, number) || !number || number > 65535) {
      return false;
    }
    port = (number == (prefix == 7 ? 80u : 443u)) ? "" : std::to_string(number);
  }
  authority = host + (port.empty() ? "" : ":" + port);
  origin = input.substr(0, prefix) + authority;
  return true;
}

// POSIX cksum: detects accidental corruption, not malicious modification.
std::uint32_t asset_checksum(std::string_view bytes) {
  static constexpr auto table = [] {
    std::array<std::uint32_t, 256> values{};
    for (std::uint32_t i = 0; i < values.size(); ++i) {
      auto value = i << 24;
      for (int bit = 0; bit < 8; ++bit) {
        value = (value << 1) ^ ((value & 0x80000000u) ? 0x04c11db7u : 0u);
      }
      values[i] = value;
    }
    return values;
  }();
  std::uint32_t value = 0;
  for (unsigned char byte : bytes) {
    value = (value << 8) ^ table[(value >> 24) ^ byte];
  }
  for (auto length = bytes.size(); length; length >>= 8) {
    value = (value << 8) ^ table[(value >> 24) ^ (length & 255)];
  }
  return ~value;
}

struct AssetEntry {
  const char* path;
  std::size_t size;
  std::uint32_t checksum;
};
#include "web_asset_catalog.inc"

Bytes read_asset(const std::filesystem::path& path) {
  const auto length = std::filesystem::file_size(path);
  if (length > 128 * 1024 * 1024) {
    throw std::runtime_error("Web asset exceeds size bound: " + path.filename().string());
  }
  auto result = std::make_shared<std::string>(static_cast<std::size_t>(length), '\0');
  std::ifstream stream(path, std::ios::binary);
  stream.read(result->data(), static_cast<std::streamsize>(result->size()));
  if (!stream) {
    throw std::runtime_error("Web asset is unreadable: " + path.filename().string());
  }
  return result;
}
}  // namespace

struct WebViewer::Impl {
  struct ModelPacket {
    Bytes bytes;
    std::uint32_t crc;
    std::string generation;
  };
  struct Frame {
    Bytes bytes;
    std::string generation;
    std::uint64_t sequence;
  };
  struct PendingEvent {
    Event event;
    std::uint64_t epoch;
  };
  struct Page {
    std::string generation, sid;
    std::uint64_t epoch;
    Clock::time_point expires;
    bool connected = false, ready = false;
  };
  struct Client {
    std::string ticket;
    std::uint64_t epoch = 0;
    std::shared_ptr<const Frame> in_flight;
    Clock::time_point sent;
    std::uint64_t last_sequence = 0;
  };
  using Socket = uWS::WebSocket<false, true, Client>;
  using Response = uWS::HttpResponse<false>;
  struct Transfer {
    Bytes bytes;
    Clock::time_point expires;
  };

  Simulation* simulation = nullptr;  // Application owner only; never used by network().
  Config config;
  std::string access_origin, authority, instance = token(), generation, diagnostic;
  std::unordered_map<std::string, Bytes> assets;
  std::atomic<State> current_state{State::kModelUnavailable};
  std::atomic_bool stop_requested{false};
  std::mutex handoff;
  std::condition_variable changed;
  std::thread network_thread;
  uWS::Loop* loop = nullptr;  // Lifetime and wake flag protected by handoff.
  bool listener_ready = false, wake_queued = false;
  std::uint64_t generation_sequence = 0, frame_sequence = 0, invalidation = 0,
                invalidation_done = 0;
  std::shared_ptr<const ModelPacket> model;
  std::shared_ptr<const Frame> latest;
  RunIntent run_intent = RunIntent::kNone;
  std::uint64_t run_epoch = 0;
  std::deque<PendingEvent> events;

  // The following fields belong exclusively to the network thread.
  std::unordered_set<Socket*> clients;
  std::unordered_set<Response*> http_connections;
  std::unordered_map<std::string, Page> pages;
  std::unordered_map<Response*, std::shared_ptr<Transfer>> transfers;
  std::uint64_t next_epoch = 0;
  us_timer_t* timer = nullptr;
  uWS::App* app = nullptr;  // Borrowed from network() on the network thread.
  bool closing = false, roster_changed = false;
  Clock::time_point next_roster{};

  bool configure(std::string& error);
  bool prepare_model(std::string& error);
  std::shared_ptr<const Frame> capture(const ModelPacket& packet);
  void wake_locked();
  void network() noexcept;
  void tick();
  template <class Callback>
  void callback(Callback&& action) noexcept {
    try {
      action();
    } catch (const std::exception& exception) {
      fail(State::kFailed, exception.what());
    } catch (...) {
      fail(State::kFailed, "Web network callback failed");
    }
  }
  void cancel_epoch(std::uint64_t epoch);
  void invalidate_clients();
  void send_frame(Socket* socket);
  void send_roster();
  void respond(Response* response, Bytes bytes, std::size_t offset, std::size_t length,
               const char* type);
  void route(Response* response, uWS::HttpRequest* request);
  void route_control(Response* response, uWS::HttpRequest* request, std::string_view path);
  void route_status(Response* response, uWS::HttpRequest* request);
  void route_model(Response* response, uWS::HttpRequest* request);
  void route_asset(Response* response, std::string_view path);
  bool allowed(uWS::HttpRequest* request, bool origin) const;
  Page* page(uWS::HttpRequest* request);
  void fail(State state, std::string_view message);
  void stop() noexcept;
};

bool WebViewer::Impl::configure(std::string& error) {
  if (!config.port || config.bind_address.empty() ||
      config.bind_address.find('\0') != std::string::npos ||
      config.assets_directory.find('\0') != std::string::npos) {
    error = "Web requires a nonempty IPv4 literal, port 1..65535 and paths without NUL";
    return false;
  }
  in_addr address{};
  if (inet_pton(AF_INET, config.bind_address.c_str(), &address) != 1) {
    error = "Web bind_address must be an IPv4 literal";
    return false;
  }
  if (config.allowed_origin.empty() && (ntohl(address.s_addr) >> 24) != 127) {
    error = "Non-loopback Web requires explicit allowed_origin";
    return false;
  }
  const auto requested_origin =
      config.allowed_origin.empty()
          ? "http://" + config.bind_address + ":" + std::to_string(config.port)
          : config.allowed_origin;
  if (!normalize_origin(requested_origin, access_origin, authority)) {
    error = "Web allowed_origin must be an HTTP(S) origin without path/query/fragment/userinfo";
    return false;
  }
  try {
    std::filesystem::path directory;
    if (config.assets_directory.empty()) {
      Dl_info location{};
      if (!dladdr(reinterpret_cast<void*>(&library_anchor), &location) || !location.dli_fname) {
        error = "Cannot locate Web Viewer library assets";
        return false;
      }
      directory = std::filesystem::canonical(location.dli_fname).parent_path() /
                  ROMUJOCO_WEB_INSTALL_RELATIVE;
    } else {
      directory = config.assets_directory;
    }
    directory = std::filesystem::canonical(directory);
    for (const auto& entry : kAssets) {
      const auto actual = std::filesystem::canonical(directory / entry.path);
      const auto relative = actual.lexically_relative(directory);
      if (relative.empty() || *relative.begin() == "..") {
        error = std::string("Web asset escapes its directory: ") + entry.path;
        return false;
      }
      if (std::filesystem::file_size(actual) != entry.size) {
        error = std::string("Web asset size mismatch: ") + entry.path;
        return false;
      }
      auto bytes = read_asset(actual);
      if (asset_checksum(*bytes) != entry.checksum) {
        error = std::string("Web asset checksum mismatch: ") + entry.path;
        return false;
      }
      assets.emplace("/" + std::string(entry.path), std::move(bytes));
    }
  } catch (const std::filesystem::filesystem_error& exception) {
    error = exception.what();
    return false;
  } catch (const std::runtime_error& exception) {
    error = exception.what();
    return false;
  }
  return true;
}

std::shared_ptr<const WebViewer::Impl::Frame> WebViewer::Impl::capture(const ModelPacket& packet) {
  const auto& native_model = simulation->model();
  const auto& data = simulation->data();
  std::vector<mjtNum> physics(
      static_cast<std::size_t>(mj_stateSize(&native_model, mjSTATE_INTEGRATION)));
  mj_getState(&native_model, &data, physics.data(), mjSTATE_INTEGRATION);
  mjvCamera camera;
  mjv_defaultCamera(&camera);
  mju_copy3(camera.lookat, native_model.stat.center);
  camera.distance = 2.5 * native_model.stat.extent;
  mjvPerturb perturb;
  mjv_defaultPerturb(&perturb);
  mjvOption option;
  mjv_defaultOption(&option);
  mjvScene scene;
  mjv_defaultScene(&scene);
  const std::vector<std::uint8_t> flags(scene.flags, scene.flags + mjNRNDFLAG);
  const auto payload = mujoco::studio::SerializeStatePayload(
      packet.crc, mjSTATE_INTEGRATION, physics.data(), physics.size() * sizeof(mjtNum), camera,
      perturb, option, native_model.opt, native_model.vis, native_model.stat, flags, nullptr, 0);
  if (payload.size() > kFrameLimit) {
    throw std::runtime_error("Web state payload exceeds 1 MiB bound");
  }
  auto bytes = std::make_shared<const std::string>(reinterpret_cast<const char*>(payload.data()),
                                                   payload.size());
  return std::make_shared<const Frame>(
      Frame{std::move(bytes), packet.generation, ++frame_sequence});
}

bool WebViewer::Impl::prepare_model(std::string& error) {
  error.clear();
  // The fixed official web_client target links the engine/resource decoders,
  // not native simulation plugin libraries (upstream web/CMakeLists.txt).
  if (simulation->model().nplugin) {
    error = "Fixed official MuJoCo Web client does not contain native simulation plugins";
    return false;
  }
  const auto& native = simulation->model();
  detail::NativeModel copy =
      detail::needs_embedding(native)
          ? detail::embedded_copy(native, error)
          : detail::NativeModel(mj_copyModel(nullptr, &native), mj_deleteModel);
  if (!copy) {
    if (error.empty()) {
      error = "Web could not copy the compiled model";
    }
    return false;
  }
  const auto length = mj_sizeModel(copy.get());
  if (length <= 0 || static_cast<std::uintmax_t>(length) > kModelLimit) {
    error = "Web compiled MJB exceeds 256 MiB bound";
    return false;
  }
  auto bytes = std::make_shared<std::string>(static_cast<std::size_t>(length), '\0');
  mj_saveModel(copy.get(), nullptr, bytes->data(), length);
  auto packet = std::make_shared<const ModelPacket>(ModelPacket{bytes, crc32(*bytes), generation});
  try {
    auto frame = capture(*packet);
    const std::lock_guard<std::mutex> lock(handoff);
    model = std::move(packet);
    latest = std::move(frame);
  } catch (const std::runtime_error& exception) {
    error = exception.what();
    return false;
  }
  return true;
}

bool WebViewer::Impl::allowed(uWS::HttpRequest* request, bool origin) const {
  return request->getHeader("host") == authority &&
         (!origin || request->getHeader("origin") == access_origin);
}

WebViewer::Impl::Page* WebViewer::Impl::page(uWS::HttpRequest* request) {
  const auto found = pages.find(std::string(request->getQuery("ticket")));
  if (found == pages.end() || request->getQuery("epoch") != std::to_string(found->second.epoch)) {
    return nullptr;
  }
  if (!found->second.connected && Clock::now() >= found->second.expires) {
    pages.erase(found);
    return nullptr;
  }
  const std::lock_guard<std::mutex> lock(handoff);
  if (found->second.generation != generation || request->getQuery("generation") != generation) {
    return nullptr;
  }
  return &found->second;
}

void WebViewer::Impl::cancel_epoch(std::uint64_t epoch) {
  const std::lock_guard<std::mutex> lock(handoff);
  events.erase(std::remove_if(events.begin(), events.end(),
                              [epoch](const auto& item) { return item.epoch == epoch; }),
               events.end());
  if (run_epoch == epoch) {
    run_intent = RunIntent::kNone;
    run_epoch = 0;
  }
}

void WebViewer::Impl::invalidate_clients() {
  while (!clients.empty()) {
    (*clients.begin())->close();
  }
  while (!transfers.empty()) {
    transfers.begin()->first->close();
  }
  pages.clear();
}

void WebViewer::Impl::send_roster() {
  const auto roster = "viewers=" + std::to_string(clients.size()) +
                      ";role=spectator;queue_pos=0;queue_len=0;max_spectators=4";
  for (auto it = clients.begin(); it != clients.end();) {
    auto* socket = *it++;
    if (socket->send(roster, uWS::OpCode::TEXT) == Socket::DROPPED) {
      socket->close();
    }
  }
}

void WebViewer::Impl::send_frame(Socket* socket) {
  auto& client = *socket->getUserData();
  if (client.in_flight || current_state.load() != State::kRunning) {
    return;
  }
  std::shared_ptr<const Frame> frame;
  {
    const std::lock_guard<std::mutex> lock(handoff);
    frame = latest;
  }
  if (!frame || frame->sequence == client.last_sequence) {
    return;
  }
  if (socket->getBufferedAmount() > 2 * kFrameLimit) {
    socket->close();
    return;
  }
  const auto sent = socket->send(*frame->bytes, uWS::OpCode::BINARY);
  if (sent == Socket::DROPPED) {
    socket->close();
    return;
  }
  client.last_sequence = frame->sequence;
  client.in_flight = std::move(frame);
  client.sent = Clock::now();
}

void WebViewer::Impl::respond(Response* response, Bytes bytes, std::size_t offset,
                              std::size_t length, const char* type) {
  if (transfers.size() >= kTransferLimit) {
    response->writeStatus("503 Service Unavailable")->end("HTTP transfer limit");
    return;
  }
  auto transfer = std::make_shared<Transfer>(
      Transfer{std::move(bytes), Clock::now() + std::chrono::seconds(30)});
  transfers.emplace(response, transfer);
  response->writeHeader("Content-Type", type)
      ->writeHeader("Cache-Control", "no-store")
      ->writeHeader("Cross-Origin-Opener-Policy", "same-origin")
      ->writeHeader("Cross-Origin-Embedder-Policy", "require-corp");
  response->onAborted([this, response] { transfers.erase(response); });
  const auto written =
      response->tryEnd(std::string_view(transfer->bytes->data() + offset, length), length);
  if (written.second) {
    transfers.erase(response);
    return;
  }
  response->onWritable([this, response, transfer, offset, length](std::uintmax_t consumed) {
    bool writable = false;
    callback([&] {
      if (consumed > length) {
        response->close();
        return;
      }
      const auto result = response->tryEnd(
          std::string_view(transfer->bytes->data() + offset + consumed, length - consumed), length);
      if (result.second) {
        transfers.erase(response);
      }
      writable = result.first;
    });
    return writable;
  });
}

void WebViewer::Impl::route(Response* response, uWS::HttpRequest* request) {
  if (!allowed(request, false)) {
    response->writeStatus("403 Forbidden")->end("Host rejected");
    return;
  }
  const auto method = request->getMethod(), path = request->getUrl();
  if (method == "post" && path.size() > 9 && path.substr(0, 9) == "/control/") {
    route_control(response, request, path);
    return;
  }
  if (method != "get" || path == "/drop" || path == "/ui" || path == "/state") {
    response->writeStatus("404 Not Found")->end("Unsupported route");
    return;
  }
  if (path == "/status") {
    route_status(response, request);
    return;
  }
  if (path == "/model") {
    route_model(response, request);
    return;
  }
  route_asset(response, path);
}

void WebViewer::Impl::route_control(Response* response, uWS::HttpRequest* request,
                                    std::string_view path) {
  if (!allowed(request, true)) {
    response->writeStatus("403 Forbidden")->end("Origin rejected");
    return;
  }
  if ((!request->getHeader("content-length").empty() &&
       request->getHeader("content-length") != "0") ||
      !request->getHeader("transfer-encoding").empty()) {
    response->writeStatus("400 Bad Request")->end("Control body must be empty");
    return;
  }
  if (current_state.load() != State::kRunning) {
    response->writeStatus("503 Service Unavailable")->end("Model unavailable");
    return;
  }
  const auto found = pages.find(std::string(request->getHeader("x-romujoco-ticket")));
  if (found == pages.end() || !found->second.ready || !found->second.connected ||
      request->getHeader("x-romujoco-generation") != found->second.generation ||
      request->getHeader("x-romujoco-epoch") != std::to_string(found->second.epoch) ||
      request->getHeader("x-romujoco-sid") != found->second.sid) {
    response->writeStatus("409 Conflict")->end("Ready page epoch required");
    return;
  }
  const auto command = path.substr(9);
  if (command != "run" && command != "pause" && command != "step" && command != "reset") {
    response->writeStatus("400 Bad Request")->end("Unknown control");
    return;
  }
  bool full = false, stale = false;
  {
    const std::lock_guard<std::mutex> lock(handoff);
    stale = current_state.load() != State::kRunning || found->second.generation != generation;
    if (!stale) {
      if (command == "run" || command == "pause") {
        run_intent = command == "run" ? RunIntent::kRun : RunIntent::kPause;
        run_epoch = found->second.epoch;
      } else if (events.size() >= kQueueLimit) {
        full = true;
      } else {
        events.push_back(
            {command == "step" ? Event::kSingleStep : Event::kReset, found->second.epoch});
      }
    }
  }
  if (stale) {
    response->writeStatus("409 Conflict")->end("Stale generation");
  } else if (full) {
    response->writeStatus("429 Too Many Requests")->end("Control queue full");
  } else {
    response->writeStatus("202 Accepted")->writeHeader("Cache-Control", "no-store")->end("Queued");
  }
}

void WebViewer::Impl::route_status(Response* response, uWS::HttpRequest* request) {
  const auto* bound = page(request);
  if (!bound) {
    response->writeStatus("409 Conflict")->end("Stale page");
    return;
  }
  std::string message;
  State status;
  {
    const std::lock_guard<std::mutex> lock(handoff);
    message = diagnostic;
    status = current_state.load();
  }
  const bool available = status == State::kRunning;
  if (!available) {
    response->writeStatus("503 Service Unavailable");
  }
  response->writeHeader("Content-Type", "application/json")
      ->writeHeader("Cache-Control", "no-store")
      ->end("{\"generation\":" + json_string(bound->generation) +
            ",\"epoch\":" + std::to_string(bound->epoch) +
            ",\"ready\":" + (available && bound->ready ? "true" : "false") + ",\"available\":" +
            (available ? "true" : "false") + ",\"diagnostic\":" + json_string(message) + "}");
}

void WebViewer::Impl::route_model(Response* response, uWS::HttpRequest* request) {
  if (!page(request)) {
    response->writeStatus("409 Conflict")->end("Stale model page");
    return;
  }
  std::shared_ptr<const ModelPacket> packet;
  {
    const std::lock_guard<std::mutex> lock(handoff);
    packet = model;
  }
  if (current_state.load() != State::kRunning || !packet) {
    response->writeStatus("503 Service Unavailable")->end("Model unavailable");
    return;
  }
  bool total = false, chunk = false;
  auto query = request->getQuery();
  while (!query.empty()) {
    const auto end = query.find('&');
    const auto field = query.substr(0, end);
    const auto key = field.substr(0, field.find('='));
    if (key == "total_bytes") {
      total = true;
    }
    if (key == "offset_bytes" || key == "size_bytes") {
      chunk = true;
    }
    if (end == std::string_view::npos) {
      break;
    }
    query.remove_prefix(end + 1);
  }
  if (total) {
    response->writeHeader("Content-Type", "application/json")
        ->writeHeader("Cache-Control", "no-store")
        ->end("{\"total_bytes\":" + std::to_string(packet->bytes->size()) + "}");
    return;
  }
  std::size_t offset = 0, length = packet->bytes->size();
  if (chunk) {
    if (!parse_size(request->getQuery("offset_bytes"), offset) ||
        !parse_size(request->getQuery("size_bytes"), length) || offset > packet->bytes->size() ||
        !length || length > packet->bytes->size() - offset || length > 64 * 1024 * 1024) {
      response->writeStatus("400 Bad Request")->end("Invalid model chunk");
      return;
    }
  }
  respond(response, packet->bytes, offset, length, "application/octet-stream");
}

void WebViewer::Impl::route_asset(Response* response, std::string_view path) {
  const auto key = path == "/" ? std::string("/index.html") : std::string(path);
  const auto asset = assets.find(key);
  if (asset == assets.end()) {
    response->writeStatus("404 Not Found")->end("Unknown asset");
    return;
  }
  if (key == "/index.html") {
    for (auto it = pages.begin(); it != pages.end();) {
      if (!it->second.connected && Clock::now() >= it->second.expires) {
        it = pages.erase(it);
      } else {
        ++it;
      }
    }
    if (pages.size() >= kTicketLimit || next_epoch == std::numeric_limits<std::uint64_t>::max()) {
      response->writeStatus("503 Service Unavailable")->end("Page limit");
      return;
    }
    std::string key_generation;
    {
      const std::lock_guard<std::mutex> lock(handoff);
      key_generation = generation;
    }
    const auto ticket = token();
    const auto epoch = ++next_epoch;
    pages.emplace(ticket,
                  Page{key_generation, {}, epoch, Clock::now() + std::chrono::seconds(120)});
    auto html = std::make_shared<std::string>(*asset->second);
    html->replace(html->find(kPageMarker), kPageMarker.size(),
                  "window.romujocoSession = {generation:" + json_string(key_generation) +
                      ",epoch:" + std::to_string(epoch) + ",ticket:" + json_string(ticket) + "};");
    respond(response, html, 0, html->size(), "text/html");
    return;
  }
  const auto extension = std::filesystem::path(key).extension();
  const char* type = extension == ".js"     ? "text/javascript"
                     : extension == ".wasm" ? "application/wasm"
                                            : "application/octet-stream";
  respond(response, asset->second, 0, asset->second->size(), type);
}

void WebViewer::Impl::wake_locked() {
  if (loop && !wake_queued) {
    wake_queued = true;
    us_wakeup_loop(reinterpret_cast<us_loop_t*>(loop));
  }
}

void WebViewer::Impl::tick() {
  if (closing) {
    return;
  }
  if (stop_requested.load() || current_state.load() == State::kFailed) {
    closing = true;
    invalidate_clients();
    if (timer) {
      us_timer_close(timer);
      timer = nullptr;
    }
    if (app) {
      app->close();
    }
    return;
  }
  std::uint64_t requested = 0;
  {
    const std::lock_guard<std::mutex> lock(handoff);
    requested = invalidation;
  }
  if (requested != invalidation_done) {
    invalidate_clients();
    {
      const std::lock_guard<std::mutex> lock(handoff);
      model.reset();
      latest.reset();
      invalidation_done = requested;
    }
    changed.notify_all();
  }
  const auto now = Clock::now();
  // The official client can receive the first roster while /ui is still
  // connecting. Repeat it so its later closed/error state settles spectator.
  if (roster_changed || now >= next_roster) {
    roster_changed = false;
    next_roster = now + std::chrono::milliseconds(200);
    send_roster();
  }
  for (auto it = transfers.begin(); it != transfers.end();) {
    auto* response = it->first;
    const bool expired = now >= it->second->expires;
    ++it;
    if (expired) {
      response->close();
    }
  }
  for (auto it = clients.begin(); it != clients.end();) {
    auto* socket = *it++;
    const auto& client = *socket->getUserData();
    if (client.in_flight && now - client.sent >= std::chrono::seconds(5)) {
      socket->close();
    } else {
      send_frame(socket);
    }
  }
}

void WebViewer::Impl::fail(State state, std::string_view message) {
  {
    const std::lock_guard<std::mutex> lock(handoff);
    // A writer-side capture failure must not downgrade a terminal transport failure.
    if (current_state.load() == State::kFailed && state != State::kFailed) {
      return;
    }
    current_state.store(state);
    try {
      diagnostic.assign(message);
    } catch (const std::bad_alloc&) {
      diagnostic.clear();
    }
    events.clear();
    run_intent = RunIntent::kNone;
    run_epoch = 0;
  }
  changed.notify_all();
}

void WebViewer::Impl::network() noexcept {
  std::unique_ptr<uWS::App> owner;
  try {
    owner = std::make_unique<uWS::App>();
    if (owner->constructorFailed()) {
      throw std::runtime_error("Web could not create the network context");
    }
    app = owner.get();
    app->getLoop()->addPostHandler(this, [this](uWS::Loop*) {
      bool pending;
      {
        const std::lock_guard<std::mutex> lock(handoff);
        pending = wake_queued;
        wake_queued = false;
      }
      if (pending) {
        callback([this] { tick(); });
      }
    });
    {
      const std::lock_guard<std::mutex> lock(handoff);
      loop = app->getLoop();
    }
    app->filter([this](Response* response, int event) {
      callback([&] {
        if (event < 0) {
          http_connections.erase(response);
          return;
        }
        if (http_connections.size() + clients.size() >= kConnectionLimit) {
          response->close();
          return;
        }
        http_connections.insert(response);
      });
    });
    uWS::App::WebSocketBehavior<Client> behavior;
    behavior.compression = uWS::DISABLED;
    behavior.maxPayloadLength = 1024;
    behavior.maxBackpressure = 2 * kFrameLimit;
    behavior.closeOnBackpressureLimit = true;
    behavior.upgrade = [this](Response* response, uWS::HttpRequest* request, auto* context) {
      callback([&] {
        if (!allowed(request, true)) {
          response->writeStatus("403 Forbidden")->end("Host/Origin rejected");
          return;
        }
        if (current_state.load() != State::kRunning) {
          response->writeStatus("503 Service Unavailable")->end("Model unavailable");
          return;
        }
        auto* bound = page(request);
        const auto sid = request->getQuery("sid");
        if (!bound || bound->connected) {
          response->writeStatus("409 Conflict")->end("Fresh page epoch required");
          return;
        }
        if (sid.empty() || sid.size() > 128 ||
            sid.find_first_not_of(
                "abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_.") !=
                std::string_view::npos) {
          response->writeStatus("400 Bad Request")->end("Invalid sid");
          return;
        }
        if (clients.size() >= kClientLimit) {
          response->writeStatus("503 Service Unavailable")->end("Viewer limit");
          return;
        }
        bound->connected = true;
        bound->sid = std::string(sid);
        Client client;
        client.ticket = std::string(request->getQuery("ticket"));
        client.epoch = bound->epoch;
        // uSockets adoption changes the socket/context and does not emit an
        // HTTP close callback. Remove before upgrade; open accounts for WS.
        http_connections.erase(response);
        response->template upgrade<Client>(std::move(client),
                                           request->getHeader("sec-websocket-key"),
                                           request->getHeader("sec-websocket-protocol"),
                                           request->getHeader("sec-websocket-extensions"), context);
      });
    };
    behavior.open = [this](Socket* socket) {
      callback([&] {
        clients.insert(socket);
        send_roster();
        if (clients.count(socket)) {
          send_frame(socket);
        }
      });
    };
    behavior.message = [this](Socket* socket, std::string_view message, uWS::OpCode opcode) {
      callback([&] {
        auto& client = *socket->getUserData();
        if (opcode != uWS::OpCode::TEXT) {
          socket->close();
          return;
        }
        if (message == "state_ack") {
          if (!client.in_flight) {
            socket->close();
            return;
          }
          client.in_flight.reset();
          const auto bound = pages.find(client.ticket);
          if (bound != pages.end()) {
            bound->second.ready = true;
          }
          send_frame(socket);
        } else if (message == "request_control" || message == "release_control") {
          socket->send("viewers=" + std::to_string(clients.size()) +
                           ";role=spectator;queue_pos=0;queue_len=0;max_spectators=4",
                       uWS::OpCode::TEXT);
        } else if (message != "heartbeat") {
          socket->close();
        }
      });
    };
    behavior.close = [this](Socket* socket, int, std::string_view) {
      callback([&] {
        const auto& client = *socket->getUserData();
        clients.erase(socket);
        pages.erase(client.ticket);
        cancel_epoch(client.epoch);
        roster_changed = true;
      });
    };
    behavior.drain = [this](Socket* socket) { callback([&] { send_frame(socket); }); };
    app->ws<Client>("/state", std::move(behavior));
    app->any("/*", [this](Response* response, uWS::HttpRequest* request) {
      try {
        route(response, request);
      } catch (const std::exception& exception) {
        // Do not unwind through the native HTTP parser. Close this request
        // and let the lifecycle timer shut down the failed transport.
        fail(State::kFailed, exception.what());
        response->close();
      } catch (...) {
        fail(State::kFailed, "Web HTTP handler failed");
        response->close();
      }
    });
    bool bound = false;
    app->listen(config.bind_address, config.port, LIBUS_LISTEN_EXCLUSIVE_PORT,
                [&bound](auto* listener) { bound = listener != nullptr; });
    if (!bound) {
      throw std::runtime_error("Web listener could not bind " + config.bind_address + ":" +
                               std::to_string(config.port));
    }
    // The timer extension stores one Impl pointer, not an Impl object.
    // NOLINTNEXTLINE(bugprone-sizeof-expression)
    timer = us_create_timer(reinterpret_cast<us_loop_t*>(loop), 0, sizeof(Impl*));
    if (!timer) {
      throw std::runtime_error("Web could not create its lifecycle timer");
    }
    *static_cast<Impl**>(us_timer_ext(timer)) = this;
    us_timer_set(
        timer,
        [](us_timer_t* handle) {
          auto* self = *static_cast<Impl**>(us_timer_ext(handle));
          self->callback([self] { self->tick(); });
        },
        100, 100);
    {
      const std::lock_guard<std::mutex> lock(handoff);
      listener_ready = true;
      current_state.store(State::kRunning);
    }
    changed.notify_all();
    app->run();
    if (!stop_requested.load() && current_state.load() != State::kFailed) {
      fail(State::kFailed, "Web event loop exited unexpectedly");
    }
  } catch (const std::exception& exception) {
    fail(State::kFailed, exception.what());
  } catch (...) {
    fail(State::kFailed, "Web network thread failed");
  }
  {
    const std::lock_guard<std::mutex> lock(handoff);
    loop = nullptr;
    wake_queued = false;
    listener_ready = true;
  }
  changed.notify_all();
  // No writer can enqueue work on the exiting loop after this point.
  // Close the listener and sockets even when setup or an event handler throws.
  closing = true;
  if (timer) {
    us_timer_close(timer);
    timer = nullptr;
  }
  if (app) {
    app->getLoop()->removePostHandler(this);
    app->close();
    app = nullptr;
  }
  transfers.clear();
  pages.clear();
  clients.clear();
  http_connections.clear();
  owner.reset();
}

void WebViewer::Impl::stop() noexcept {
  stop_requested.store(true);
  try {
    const std::lock_guard<std::mutex> lock(handoff);
    events.clear();
    run_intent = RunIntent::kNone;
    wake_locked();
  } catch (...) {
  }
  if (network_thread.joinable()) {
    network_thread.join();
  }
  {
    const std::lock_guard<std::mutex> lock(handoff);
    model.reset();
    latest.reset();
    assets.clear();
    current_state.store(State::kStopped);
  }
}

WebViewer::WebViewer() = default;
WebViewer::~WebViewer() {
  stop();
}

std::unique_ptr<WebViewer> WebViewer::start(Simulation& simulation, const Config& config,
                                            std::string& error) {
  error.clear();
  try {
    auto web = std::unique_ptr<WebViewer>(new WebViewer);
    web->impl_ = std::make_unique<Impl>();
    auto& impl = *web->impl_;
    impl.simulation = &simulation;
    impl.config = config;
    if (!impl.configure(error)) {
      return nullptr;
    }
    impl.generation = impl.instance + "-" + std::to_string(++impl.generation_sequence);
    if (!impl.prepare_model(error)) {
      return nullptr;
    }
    impl.network_thread = std::thread([&impl] { impl.network(); });
    {
      std::unique_lock<std::mutex> lock(impl.handoff);
      impl.changed.wait(lock, [&impl] { return impl.listener_ready; });
      if (impl.current_state.load() != State::kRunning) {
        error = impl.diagnostic.empty() ? "Web network startup failed" : impl.diagnostic;
        return nullptr;
      }
    }
    return web;
  } catch (const std::bad_alloc&) {
    throw;
  } catch (const std::exception& exception) {
    error = exception.what();
    return nullptr;
  }
}

bool WebViewer::publish() {
  auto& impl = *impl_;
  if (impl.current_state.load() != State::kRunning) {
    return false;
  }
  std::shared_ptr<const Impl::ModelPacket> packet;
  {
    const std::lock_guard<std::mutex> lock(impl.handoff);
    packet = impl.model;
  }
  if (!packet) {
    return false;
  }
  try {
    auto frame = impl.capture(*packet);
    const std::lock_guard<std::mutex> lock(impl.handoff);
    if (impl.current_state.load() != State::kRunning || impl.model != packet) {
      return false;
    }
    impl.latest = std::move(frame);
    impl.wake_locked();
    return true;
  } catch (const std::runtime_error& exception) {
    impl.fail(State::kModelUnavailable, exception.what());
    return false;
  }
}

WebViewer::ControlRequest WebViewer::poll_control() {
  auto& impl = *impl_;
  const std::lock_guard<std::mutex> lock(impl.handoff);
  ControlRequest request;
  if (impl.current_state.load() != State::kRunning) {
    return request;
  }
  request.run = impl.run_intent;
  impl.run_intent = RunIntent::kNone;
  impl.run_epoch = 0;
  if (!impl.events.empty()) {
    request.event = impl.events.front().event;
    impl.events.pop_front();
  }
  return request;
}

bool WebViewer::refresh_model(std::string& error) {
  error.clear();
  auto& impl = *impl_;
  {
    std::unique_lock<std::mutex> lock(impl.handoff);
    const auto state = impl.current_state.load();
    if (state == State::kStopped || state == State::kFailed) {
      error = "Stopped/failed Web cannot restart";
      return false;
    }
    auto generation = impl.instance + "-" + std::to_string(impl.generation_sequence + 1);
    impl.current_state.store(State::kModelUnavailable);
    impl.events.clear();
    impl.run_intent = RunIntent::kNone;
    impl.run_epoch = 0;
    impl.generation = std::move(generation);
    ++impl.generation_sequence;
    const auto request = ++impl.invalidation;
    impl.wake_locked();
    impl.changed.wait(lock,
                      [&impl, request] { return impl.invalidation_done >= request || !impl.loop; });
    if (!impl.loop || impl.current_state.load() == State::kFailed) {
      error = impl.diagnostic.empty() ? "Web network thread is unavailable" : impl.diagnostic;
      return false;
    }
  }
  if (!impl.prepare_model(error)) {
    impl.fail(State::kModelUnavailable, error);
    if (impl.current_state.load() == State::kFailed) {
      error = last_error();
      if (error.empty()) {
        error = "Web network thread is unavailable";
      }
    }
    return false;
  }
  {
    const std::lock_guard<std::mutex> lock(impl.handoff);
    // Model preparation runs outside the mutex and can overlap transport exit.
    if (!impl.loop || impl.current_state.load() == State::kFailed) {
      impl.model.reset();
      impl.latest.reset();
      error = impl.diagnostic.empty() ? "Web network thread is unavailable" : impl.diagnostic;
      return false;
    }
    impl.diagnostic.clear();
    impl.current_state.store(State::kRunning);
    impl.wake_locked();
  }
  return true;
}

void WebViewer::stop() noexcept {
  if (impl_) {
    impl_->stop();
  }
}
WebViewer::State WebViewer::state() const noexcept {
  return impl_->current_state.load();
}
std::string WebViewer::url() const {
  return impl_->access_origin;
}
std::string WebViewer::last_error() const {
  const std::lock_guard<std::mutex> lock(impl_->handoff);
  return impl_->diagnostic;
}

}  // namespace romujoco::viewer
