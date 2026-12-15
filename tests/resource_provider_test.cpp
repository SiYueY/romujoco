#include <romujoco/simulation.hpp>
#ifdef ROMUJOCO_TEST_WEB
#include <romujoco/viewer/web_viewer.hpp>
#endif
#include <lodepng.h>
#include <mujoco/mjplugin.h>

#include <iostream>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
// Application-owned native provider: real encoded PNG and MJCF resources.
// No SDK provider registration, runtime loader or resource framework exists.
std::map<std::string, std::vector<unsigned char>> resources;
bool available = true;
int opened = 0, closed = 0;
int open_resource(mjResource* resource) {
  const auto found = resources.find(resource->name);
  if (!available || found == resources.end()) {
    return 0;
  }
  resource->data = &found->second;
  ++opened;
  return 1;
}
int read_resource(mjResource* resource, const void** buffer) {
  const auto& bytes = *static_cast<const std::vector<unsigned char>*>(resource->data);
  *buffer = bytes.data();
  return static_cast<int>(bytes.size());
}
void close_resource(mjResource* resource) {
  resource->data = nullptr;
  ++closed;
}
void check(bool value, const char* message) {
  if (!value) {
    throw std::runtime_error(message);
  }
}
}  // namespace

int main(int argc, char** argv) {
  if (argc != 2) {
    return 1;
  }
  try {
    const std::string xml = R"(<mujoco>
      <compiler passthrough="textures"/>
      <asset><texture name="texture" type="2d" file="romujoco-resource:texture.png"/>
        <material name="material" texture="texture"/></asset>
      <worldbody><body><joint type="slide"/><geom size=".1" material="material"/></body></worldbody>
    </mujoco>)";
    resources["romujoco-resource:model.xml"] = {xml.begin(), xml.end()};
    std::vector<unsigned char> pixels(4 * 4 * 4, 255);
    check(lodepng::encode(resources["romujoco-resource:texture.png"], pixels, 4, 4) == 0,
          "Encode real PNG");
    mjpResourceProvider provider{};
    provider.prefix = "romujoco-resource";
    provider.open = open_resource;
    provider.read = read_resource;
    provider.close = close_resource;
    check(mjp_registerProvider(&provider) > 0, "Application native provider registration");
    std::string error;
    auto embedded = romujoco::Simulation::load("romujoco-resource:model.xml", error);
    check(embedded && embedded->model().ntex == 1 && embedded->model().tex_adr[0] >= 0,
          error.empty() ? "SDK embeds application provider texture" : error.c_str());
    check(opened > 0 && opened == closed, "No open provider resources escape load");
    char diagnostic[2048]{};
    std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
        mj_parse("romujoco-resource:model.xml", nullptr, nullptr, diagnostic, sizeof(diagnostic)),
        mj_deleteSpec);
    check(bool(spec), diagnostic);
    romujoco::mjModelPtr model(mj_compile(spec.get(), nullptr));
    check(model && model->tex_adr[0] < 0, "Native by-reference provider texture");
    auto borrowed_resources = romujoco::Simulation::from_model(model, error);
    check(borrowed_resources && borrowed_resources->model().tex_adr[0] < 0,
          "from_model retains application resource ownership");
    spec.reset();
    check(opened == closed, "Native parse/compile resource handles closed");
    available = false;
    const int reads_before = opened;
    embedded->step();
    embedded->reset();
    embedded->step();
    check(opened == reads_before, "Embedded owner runs after provider becomes unavailable");
    check(!romujoco::Simulation::load("romujoco-resource:model.xml", error) && !error.empty(),
          "Unavailable application provider gives actual load diagnostic");
#ifdef ROMUJOCO_TEST_WEB
    romujoco::viewer::WebViewer::Config config;
    config.assets_directory = argv[1];
    config.port = 18117;
    auto web = romujoco::viewer::WebViewer::start(*embedded, config, error);
    check(bool(web), error.c_str());
    web->publish();
    web->stop();
    web.reset();
    check(!romujoco::viewer::WebViewer::start(*borrowed_resources, config, error) && !error.empty(),
          "Web diagnoses unavailable by-reference native provider");
    check(borrowed_resources->model().tex_adr[0] < 0, "Web does not mutate authoritative model");
    borrowed_resources->step();
    available = true;
    web = romujoco::viewer::WebViewer::start(*borrowed_resources, config, error);
    check(bool(web) && error.empty(),
          "Provider restored: independent model copy embeds and starts");
    check(borrowed_resources->model().tex_adr[0] < 0, "Successful bootstrap embeds only its copy");
    available = false;
    web->publish();
    web->stop();
    web.reset();
#else
    (void)argv;
#endif
    check(opened == closed, "All successful provider opens close across every boundary");
    std::cout << "Native application provider/real PNG/embedding/from_model/lifetime PASS; opens="
              << opened << " closes=" << closed << '\n';
  } catch (const std::exception& exception) {
    std::cerr << exception.what() << '\n';
    return 1;
  }
}
