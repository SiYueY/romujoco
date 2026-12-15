#include <romujoco/viewer/web_viewer.hpp>

#include <arpa/inet.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <new>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>

namespace {
const auto kWriterThread = std::this_thread::get_id();
std::atomic_size_t failed_allocation_size{0};
std::atomic_int allocation_failures{0};

void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
struct Socket {
  int descriptor = socket(AF_INET, SOCK_STREAM, 0);
  Socket() { check(descriptor >= 0, "socket"); }
  ~Socket() { close(descriptor); }
};
std::uint16_t free_port() {
  Socket socket;
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  check(bind(socket.descriptor, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0,
        "bind ephemeral");
  socklen_t length = sizeof(address);
  check(getsockname(socket.descriptor, reinterpret_cast<sockaddr*>(&address), &length) == 0,
        "getsockname");
  return ntohs(address.sin_port);
}
std::string get(std::uint16_t port, const std::string& path, const std::string& host = {}) {
  Socket socket;
  timeval timeout{5, 0};
  setsockopt(socket.descriptor, SOL_SOCKET, SO_RCVTIMEO, &timeout, sizeof(timeout));
  sockaddr_in address{};
  address.sin_family = AF_INET;
  address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  address.sin_port = htons(port);
  check(connect(socket.descriptor, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0,
        "connect");
  const auto request = "GET " + path + " HTTP/1.1\r\nHost: " +
                       (host.empty() ? "127.0.0.1:" + std::to_string(port) : host) +
                       "\r\nConnection: close\r\n\r\n";
  std::size_t offset = 0;
  while (offset < request.size()) {
    auto count =
        send(socket.descriptor, request.data() + offset, request.size() - offset, MSG_NOSIGNAL);
    check(count > 0, "send");
    offset += static_cast<std::size_t>(count);
  }
  std::string response;
  char buffer[8192];
  for (;;) {
    auto count = recv(socket.descriptor, buffer, sizeof(buffer), 0);
    check(count >= 0, "HTTP read timeout/error");
    if (!count) {
      break;
    }
    response.append(buffer, static_cast<std::size_t>(count));
  }
  return response;
}
std::string bootstrap(const std::string& html, const std::string& key, char end) {
  auto start = html.find(key);
  check(start != std::string::npos, "bootstrap key");
  start += key.size();
  auto finish = html.find(end, start);
  check(finish != std::string::npos, "bootstrap end");
  return html.substr(start, finish - start);
}
}  // namespace

// Fail one actual network-thread allocation in the SDK's page copy. No SDK
// test hook, fake transport, or changed upstream allocator is required.
void* operator new(std::size_t size) {
  auto expected = size;
  if (size && std::this_thread::get_id() != kWriterThread &&
      failed_allocation_size.compare_exchange_strong(expected, 0)) {
    ++allocation_failures;
    throw std::bad_alloc();
  }
  if (auto* pointer = std::malloc(size ? size : 1)) {
    return pointer;
  }
  throw std::bad_alloc();
}

void operator delete(void* pointer) noexcept {
  std::free(pointer);
}
void operator delete(void* pointer, std::size_t) noexcept {
  std::free(pointer);
}
void* operator new[](std::size_t size) {
  return ::operator new(size);
}
void operator delete[](void* pointer) noexcept {
  std::free(pointer);
}
void operator delete[](void* pointer, std::size_t) noexcept {
  std::free(pointer);
}

void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
  try {
    return ::operator new(size);
  } catch (...) {
    return nullptr;
  }
}
void operator delete(void* pointer, const std::nothrow_t&) noexcept {
  std::free(pointer);
}
void* operator new[](std::size_t size, const std::nothrow_t& tag) noexcept {
  return ::operator new(size, tag);
}
void operator delete[](void* pointer, const std::nothrow_t&) noexcept {
  std::free(pointer);
}

int main(int argc, char** argv) {
  using Web = romujoco::viewer::WebViewer;
  static_assert(!std::is_default_constructible_v<Web> && !std::is_copy_constructible_v<Web> &&
                !std::is_move_constructible_v<Web>);
  check(argc == 3 || argc == 4, "usage: web_test model assets|- [negative-directory]");
  std::string error;
  auto simulation = romujoco::Simulation::load(argv[1], error);
  check(bool(simulation), error.c_str());
  Web::Config config;
  config.port = free_port();
  if (std::string(argv[2]) != "-") {
    config.assets_directory = argv[2];
  }
  auto reject = [&](const Web::Config& bad) {
    error = "stale";
    auto web = Web::start(*simulation, bad, error);
    check(!web && !error.empty() && error != "stale", "invalid config accepted or no diagnostic");
  };
  for (const auto& address : {std::string{}, std::string("localhost"),
                              std::string("127.0.0.1\0bad", 13), std::string("0.0.0.0")}) {
    auto bad = config;
    bad.bind_address = address;
    reject(bad);
  }
  {
    auto bad = config;
    bad.port = 0;
    reject(bad);
  }
  for (const auto& origin :
       {std::string("http://example.com/"), std::string("https://a?x"), std::string("http://u@a"),
        std::string("http://a#x"), std::string("http://a:0"), std::string("http://a\0bad", 12)}) {
    auto bad = config;
    bad.allowed_origin = origin;
    reject(bad);
  }
  {
    auto bad = config;
    bad.assets_directory = "/romujoco/nonexistent/assets";
    reject(bad);
  }
  if (argc == 4) {
    const std::filesystem::path bad_directory = argv[3];
    check(!std::filesystem::exists(bad_directory), "negative directory must be fresh");
    std::filesystem::create_directories(bad_directory);
    auto bad = config;
    bad.assets_directory = bad_directory.string();
    reject(bad);
    std::ofstream(bad_directory / "romujoco-web.json") << "{\"mujoco_version\":\"0\"}";
    reject(bad);
    std::filesystem::copy_file(std::filesystem::path(argv[2]) / "romujoco-web.json",
                               bad_directory / "romujoco-web.json",
                               std::filesystem::copy_options::overwrite_existing);
    reject(bad);
    std::filesystem::copy(argv[2], bad_directory,
                          std::filesystem::copy_options::recursive |
                              std::filesystem::copy_options::overwrite_existing);
    const auto js = bad_directory / "web_client.js";
    const auto size = std::filesystem::file_size(js);
    std::ofstream(js, std::ios::binary | std::ios::trunc) << std::string(size, '!');
    reject(bad);
    std::filesystem::copy_file(std::filesystem::path(argv[2]) / "web_client.js", js,
                               std::filesystem::copy_options::overwrite_existing);
    std::filesystem::remove(bad_directory / "assets/AtkinsonHyperlegibleMono-Regular.ttf");
    reject(bad);
    std::filesystem::remove_all(bad_directory);
  }
  const auto timer = mjcb_time;
  for (int cycle = 0; cycle < 8; ++cycle) {
    error = "stale";
    auto web = Web::start(*simulation, config, error);
    check(web && error.empty() && web->state() == Web::State::kRunning, error.c_str());
    check(web->last_error().empty() &&
              web->url() == "http://127.0.0.1:" + std::to_string(config.port),
          "initial status/url");
    reject(config);  // Exclusive listener; failure must join/clean before returning.
    simulation->data().qpos[0] = .3;
    const auto position = simulation->data().xpos[3], time = simulation->time();
    check(web->publish() && simulation->time() == time && simulation->data().xpos[3] == position &&
              mjcb_time == timer,
          "publish changed physics/forward/global callback");
    auto command = web->poll_control();
    check(command.run == Web::RunIntent::kNone && command.event == Web::Event::kNone,
          "empty controls");
    auto html = get(config.port, "/");
    check(html.find("200 OK") != std::string::npos, "page HTTP");
    const auto generation = bootstrap(html, "window.romujocoSession = {generation:\"", '"');
    const auto epoch = bootstrap(html, ",epoch:", ',');
    const auto ticket = bootstrap(html, ",ticket:\"", '"');
    const auto query = "?generation=" + generation + "&epoch=" + epoch + "&ticket=" + ticket;
    check(get(config.port, "/status" + query).find("\"ready\":false,\"available\":true") !=
              std::string::npos,
          "listener readiness independent of browser");
    check(get(config.port, "/", "evil.example").find("403 Forbidden") != std::string::npos,
          "Host isolation");
    check(get(config.port, "/web_client.wasm").find("Content-Type: application/wasm") !=
              std::string::npos,
          "WASM MIME");
    const auto model = get(config.port, "/model" + query);
    const auto body = model.find("\r\n\r\n");
    check(body != std::string::npos && model.find("200 OK") != std::string::npos, "MJB download");
    mjVFS vfs;
    mj_defaultVFS(&vfs);
    check(mj_addBufferVFS(&vfs, "web.mjb", model.data() + body + 4,
                          static_cast<int>(model.size() - body - 4)) == 0,
          "MJB VFS");
    romujoco::mjModelPtr decoded(mj_loadModel("web.mjb", &vfs));
    mj_deleteVFS(&vfs);
    check(decoded && decoded->nq == simulation->model().nq, "native model decode");
    error = "stale";
    check(web->refresh_model(error) && error.empty() && web->last_error().empty(), "restart");
    check(get(config.port, "/model" + query).find("409 Conflict") != std::string::npos,
          "old generation remained valid");
    check(get(config.port, "/").find("generation:\"" + generation + "\"") == std::string::npos,
          "restart reused generation");
    check(web->url() == "http://127.0.0.1:" + std::to_string(config.port), "restart changed URL");
    Socket idle;
    sockaddr_in idle_address{};
    idle_address.sin_family = AF_INET;
    idle_address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    idle_address.sin_port = htons(config.port);
    check(connect(idle.descriptor, reinterpret_cast<sockaddr*>(&idle_address),
                  sizeof(idle_address)) == 0,
          "idle connection");
    const auto before_stop = std::chrono::steady_clock::now();
    web->stop();
    web->stop();
    check(std::chrono::steady_clock::now() - before_stop < std::chrono::seconds(2),
          "stop waited for idle HTTP timeout");
    check(web->state() == Web::State::kStopped && !web->publish(), "stop idempotence");
    check(!web->refresh_model(error) && !error.empty(), "stopped restart");
    command = web->poll_control();
    check(command.run == Web::RunIntent::kNone && command.event == Web::Event::kNone,
          "stopped commands");
    simulation->step();
    check(simulation->time() > time && mjcb_time == timer, "Web stopped physics");
  }
  if (argc == 4) {
    auto failing = Web::start(*simulation, config, error);
    check(bool(failing), error.c_str());
    failed_allocation_size.store(
        std::filesystem::file_size(std::filesystem::path(argv[2]) / "index.html") + 1);
    try {
      get(config.port, "/");
    } catch (const std::runtime_error&) {
      // The failing HTTP request may be reset rather than answered.
    }
    failed_allocation_size.store(0);
    check(allocation_failures.load() == 1, "network allocation failure was not injected");
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (failing->state() == Web::State::kRunning &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(1));
    }
    check(failing->state() == Web::State::kFailed && !failing->last_error().empty(),
          "network allocation failure must be terminal and diagnosed");
    check(!failing->refresh_model(error) && !error.empty() && !failing->publish(),
          "failed transport must not resume on model restart");
    failing->stop();
    check(failing->state() == Web::State::kStopped, "failed transport must join");
    auto recovered = Web::start(*simulation, config, error);
    check(bool(recovered) && error.empty(), "failed transport must release the listener");
    recovered->stop();
    std::cout << "Actual network allocation failure / terminal state / listener recovery PASS\n";
  }
  auto proxy = config;
  proxy.allowed_origin = "https://EXAMPLE.com:443";
  auto web = Web::start(*simulation, proxy, error);
  check(web && web->url() == "https://example.com" &&
            get(config.port, "/", "example.com").find("200 OK") != std::string::npos,
        "normalized proxy origin");
  web->stop();
  std::cout << "Web config, native MJB HTTP, lifecycle, restart, physics isolation PASS\n";
}
