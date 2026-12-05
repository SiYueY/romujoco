// Current fixed-transport feasibility probe. Not the production Web SDK.
#include <App.h>
#include <romujoco/simulation.hpp>
#include <romujoco/stepper.hpp>
#include "state_payload.h"

#include <array>
#include <algorithm>
#include <atomic>
#include <charconv>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <filesystem>
#include <fstream>
#include <functional>
#include <iostream>
#include <memory>
#include <iomanip>
#include <mutex>
#include <random>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace {
using Blob = std::shared_ptr<const std::string>;
struct Client { bool in_flight = false; Blob last; std::string ticket; };
struct Ticket { std::size_t epoch; bool connected=false, ready=false; std::chrono::steady_clock::time_point issued; };
struct Command { int event; std::string owner; };
using Socket = uWS::WebSocket<false, true, Client>;
using Response = uWS::HttpResponse<false>;

std::uint32_t crc32(std::string_view bytes) {
  static constexpr auto table = [] {
    std::array<std::uint32_t,256> values{};
    for (std::uint32_t i=0;i<256;++i) {
      auto value=i;
      for (int bit=0;bit<8;++bit) value=(value>>1)^((value&1)?0xedb88320u:0u);
      values[i]=value;
    }
    return values;
  }();
  std::uint32_t value=0xffffffffu;
  for (const unsigned char byte : bytes) value=table[(value^byte)&255]^(value>>8);
  return value^0xffffffffu;
}

bool number(std::string_view value, std::size_t& result) {
  const auto parsed=std::from_chars(value.data(),value.data()+value.size(),result);
  return !value.empty() && parsed.ec==std::errc{} && parsed.ptr==value.data()+value.size();
}

void send_blob(Response* response, Blob blob, std::size_t start, std::size_t length,
               const char* type, int& transfers) {
  if (transfers>=24) { response->writeStatus("503 Service Unavailable")->end("transfer limit"); return; }
  ++transfers;
  auto finished=std::make_shared<bool>(false);
  const auto finish=[finished,&transfers] { if (!*finished) { *finished=true; --transfers; } };
  response->writeHeader("Content-Type",type)->writeHeader("Cache-Control","no-store")
      ->writeHeader("Cross-Origin-Opener-Policy","same-origin")
      ->writeHeader("Cross-Origin-Embedder-Policy","require-corp");
  response->onAborted([finish]{ finish(); });
  const auto result=response->tryEnd(std::string_view(blob->data()+start,length),length);
  if (result.second) { finish(); return; }
  response->onWritable([response,blob,start,length,finish](std::uintmax_t offset) {
    const auto result=response->tryEnd(std::string_view(blob->data()+start+offset,length-offset),length);
    if (result.second) finish();
    return result.first;
  });
}
}  // namespace

extern "C" __attribute__((visibility("default"))) int romujoco_w0_run(int argc,char** argv) {
  if (argc!=5) { std::cerr<<"Usage: w0_host MODEL ASSETS PORT SECONDS\n"; return 1; }
  try {
    std::string error;
    auto sim=romujoco::Simulation::load(argv[1],error);
    if (!sim) { std::cerr<<error<<'\n'; return 1; }
    sim->reset("stand"); sim->forward();
    auto model=std::make_shared<std::string>(static_cast<std::size_t>(mj_sizeModel(&sim->model())),'\0');
    mj_saveModel(&sim->model(),nullptr,model->data(),static_cast<mjtSize>(model->size()));
    const auto crc=crc32(*model);
    const auto timestep=sim->model().opt.timestep;
    std::unordered_map<std::string,Blob> assets;
    for (const auto& entry : std::filesystem::recursive_directory_iterator(argv[2])) {
      if (!entry.is_regular_file()) continue;
      const auto name=std::filesystem::relative(entry.path(),argv[2]).generic_string();
      auto bytes=std::make_shared<std::string>(entry.file_size(),'\0');
      std::ifstream stream(entry.path(),std::ios::binary); stream.read(bytes->data(),static_cast<std::streamsize>(bytes->size()));
      if (!stream) throw std::runtime_error("Cannot read verified asset: "+name);
      assets.emplace("/"+name,std::move(bytes));
    }
    if (!assets.count("/index.html") || !assets.count("/web_client.wasm")) return 1;
    std::size_t port=0,seconds=0;
    if (!number(argv[3],port) || !port || port>65535 || !number(argv[4],seconds) || !seconds || seconds>600) return 1;
    const std::string origin="http://127.0.0.1:"+std::to_string(port),host_header="127.0.0.1:"+std::to_string(port);
    const std::string marker="window.romujocoSession = null;";
    const bool protected_page=assets.at("/index.html")->find(marker)!=std::string::npos;
    std::mutex setup_mutex,payload_mutex,control_mutex;
    std::deque<Command> commands;
    int desired_run=-1;
    std::string run_owner;
    std::condition_variable setup;
    bool ready=false,listen_ok=false;
    uWS::Loop* loop=nullptr;
    std::function<void()> close_network;
    Blob latest;
    std::atomic_bool pending{false},stop{false};
    std::atomic<double> simulation_time{0};
    std::atomic_size_t executed{0};
    std::atomic_bool paused{true};
    std::size_t acks=0,frames=0,chunks=0,model_fetches=0;
    std::thread network([&] {
      uWS::App app;
      std::unordered_set<Socket*> clients;
      std::unordered_map<std::string,Ticket> tickets;
      std::size_t next_epoch=0;
      std::random_device random;
      int transfers=0;
      loop=uWS::Loop::get();
      close_network=[&app]{ app.close(); };
      const auto allowed=[&](uWS::HttpRequest* request,bool require_origin) {
        return request->getHeader("host")==host_header &&
            (!require_origin || request->getHeader("origin")==origin);
      };
      const auto page_ticket=[&](uWS::HttpRequest* request) {
        const auto found=tickets.find(std::string(request->getQuery("ticket")));
        if (request->getQuery("generation")!="1" || found==tickets.end() ||
            request->getQuery("epoch")!=std::to_string(found->second.epoch)) return tickets.end();
        return found;
      };
      const auto send_latest=[&](Socket* socket) {
        auto& client=*socket->getUserData();
        Blob snapshot;
        { const std::lock_guard<std::mutex> lock(payload_mutex); snapshot=latest; }
        if (!snapshot || client.in_flight || snapshot==client.last) return;
        const auto status=socket->send(*snapshot,uWS::OpCode::BINARY);
        if (status==Socket::SendStatus::DROPPED) { socket->end(4008,"backpressure"); return; }
        client.in_flight=true; client.last=std::move(snapshot); ++frames;
      };
      uWS::App::WebSocketBehavior<Client> behavior;
      behavior.compression=uWS::DISABLED;
      behavior.maxPayloadLength=1024;
      behavior.maxBackpressure=65536;
      behavior.closeOnBackpressureLimit=true;
      behavior.upgrade=[&](Response* response,uWS::HttpRequest* request,auto* context) {
        if (!allowed(request,true)) { response->writeStatus("403 Forbidden")->end("Host/Origin rejected"); return; }
        Client client;
        if (protected_page) {
          const auto ticket=page_ticket(request);
          if (ticket==tickets.end() || ticket->second.connected) { response->writeStatus("409 Conflict")->end("page session rejected"); return; }
          ticket->second.connected=true; client.ticket=ticket->first;
        }
        response->template upgrade<Client>(std::move(client),request->getHeader("sec-websocket-key"),
            request->getHeader("sec-websocket-protocol"),request->getHeader("sec-websocket-extensions"),context);
      };
      behavior.open=[&](Socket* socket) {
        if (clients.size()>=4) { socket->end(4008,"client limit"); return; }
        clients.insert(socket);
        socket->send("viewers=1;role=spectator;queue_pos=0;queue_len=0;max_spectators=4",uWS::OpCode::TEXT);
        send_latest(socket);
      };
      behavior.message=[&](Socket* socket,std::string_view message,uWS::OpCode opcode) {
        if (opcode!=uWS::OpCode::TEXT) { socket->end(1003,"text protocol required"); return; }
        if (message=="state_ack") {
          if (!socket->getUserData()->in_flight) { socket->end(1008,"unexpected ACK"); return; }
          socket->getUserData()->in_flight=false; ++acks;
          const auto ticket=tickets.find(socket->getUserData()->ticket); if (ticket!=tickets.end()) ticket->second.ready=true;
          send_latest(socket);
        }
        else if (message=="request_control") socket->send("viewers=1;role=spectator;queue_pos=0;queue_len=0;max_spectators=4",uWS::OpCode::TEXT);
        else if (message!="heartbeat" && message!="release_control") socket->end(1008,"unknown message");
      };
      behavior.close=[&](Socket* socket,int,std::string_view) {
        clients.erase(socket);
        const auto& owner=socket->getUserData()->ticket;
        tickets.erase(owner);
        const std::lock_guard<std::mutex> lock(control_mutex);
        commands.erase(std::remove_if(commands.begin(),commands.end(),[&](const auto& item){return item.owner==owner;}),commands.end());
        if (run_owner==owner) { desired_run=-1; run_owner.clear(); }
      };
      app.ws<Client>("/state",std::move(behavior));
      app.get("/model",[&](Response* response,uWS::HttpRequest* request) {
        ++model_fetches;
        if (!allowed(request,false)) { response->writeStatus("403 Forbidden")->end("Host rejected"); return; }
        if (protected_page && page_ticket(request)==tickets.end()) { response->writeStatus("409 Conflict")->end("page session rejected"); return; }
        if (request->getQuery().find("total_bytes")!=std::string_view::npos) {
          response->writeHeader("Content-Type","application/json")->writeHeader("Cache-Control","no-store")
              ->end("{\"total_bytes\":"+std::to_string(model->size())+"}"); return;
        }
        std::size_t start=0,length=model->size();
        if (!request->getQuery("offset_bytes").empty() || !request->getQuery("size_bytes").empty()) {
          if (!number(request->getQuery("offset_bytes"),start) || !number(request->getQuery("size_bytes"),length) ||
              start>model->size() || !length || length>model->size()-start || length>64*1024*1024) {
            response->writeStatus("400 Bad Request")->end("invalid chunk"); return;
          }
          ++chunks;
        }
        send_blob(response,model,start,length,"application/octet-stream",transfers);
      });
      app.get("/probe",[&](Response* response,uWS::HttpRequest*) {
        response->writeHeader("Content-Type","application/json")->end("{\"acks\":"+std::to_string(acks)+
            ",\"frames\":"+std::to_string(frames)+",\"clients\":"+std::to_string(clients.size())+
            ",\"chunks\":"+std::to_string(chunks)+",\"model_bytes\":"+std::to_string(model->size())+
            ",\"crc32\":"+std::to_string(crc)+",\"executed\":"+std::to_string(executed.load())+
            ",\"paused\":"+(paused.load()?"true":"false")+",\"timestep\":"+std::to_string(timestep)+",\"time\":"+std::to_string(simulation_time.load())+"}");
      });
      app.post("/control/:command",[&](Response* response,uWS::HttpRequest* request) {
        if (!allowed(request,true)) { response->writeStatus("403 Forbidden")->end("Host/Origin rejected"); return; }
        const auto ticket=tickets.find(std::string(request->getHeader("x-romujoco-ticket")));
        if (request->getHeader("x-romujoco-generation")!="1" || ticket==tickets.end() || !ticket->second.ready ||
            request->getHeader("x-romujoco-epoch")!=std::to_string(ticket->second.epoch)) {
          response->writeStatus("409 Conflict")->end("ready page session required"); return;
        }
        const auto command=request->getParameter(0);
        if (command!="run" && command!="pause" && command!="step" && command!="reset") {
          response->writeStatus("404 Not Found")->end("unknown control"); return;
        }
        bool full=false;
        {
          const std::lock_guard<std::mutex> lock(control_mutex);
          if (command=="run" || command=="pause") { desired_run=command=="run"; run_owner=ticket->first; }
          else if (commands.size()>=32) full=true;
          else commands.push_back({command=="step"?1:2,ticket->first});
        }
        if (full) { response->writeStatus("429 Too Many Requests")->end("command queue full"); return; }
        response->writeHeader("Cache-Control","no-store")->end("queued");
      });
      app.post("/stop",[&](Response* response,uWS::HttpRequest*) { response->end("stopping"); stop.store(true); });
      app.get("/*",[&](Response* response,uWS::HttpRequest* request) {
        if (!allowed(request,false)) { response->writeStatus("403 Forbidden")->end("Host rejected"); return; }
        const auto url=request->getUrl()=="/" ? std::string("/index.html") : std::string(request->getUrl());
        const auto found=assets.find(url);
        if (found==assets.end()) { response->writeStatus("404 Not Found")->end("not found"); return; }
        if (url=="/index.html" && protected_page) {
          const auto now=std::chrono::steady_clock::now();
          for (auto it=tickets.begin();it!=tickets.end();) {
            if (!it->second.connected && now-it->second.issued>std::chrono::seconds(120)) it=tickets.erase(it); else ++it;
          }
          if (tickets.size()>=24) { response->writeStatus("503 Service Unavailable")->end("page limit"); return; }
          std::ostringstream token; for (int i=0;i<4;++i) token<<std::hex<<std::setw(8)<<std::setfill('0')<<random();
          const auto value=token.str(); const auto epoch=++next_epoch;
          tickets.emplace(value,Ticket{epoch,false,false,now});
          auto page=std::make_shared<std::string>(*found->second);
          page->replace(page->find(marker),marker.size(),"window.romujocoSession = {generation:1,epoch:"+std::to_string(epoch)+",ticket:\""+value+"\"};");
          send_blob(response,page,0,page->size(),"text/html",transfers); return;
        }
        const auto extension=std::filesystem::path(url).extension();
        const char* type=extension==".html" ? "text/html" : extension==".js" ? "text/javascript" : extension==".wasm" ? "application/wasm" : "application/octet-stream";
        send_blob(response,found->second,0,found->second->size(),type,transfers);
      });
      app.listen("127.0.0.1",static_cast<int>(port),[&](auto* listener) {
        { const std::lock_guard<std::mutex> lock(setup_mutex); listen_ok=listener!=nullptr; ready=true; }
        setup.notify_one();
      });
      // Wakeups are coalesced; the network owns every socket and never reads
      // authoritative model/data. No physics waiting for a socket or ACK.
      loop->addPostHandler(&app,[&](uWS::Loop*) {
        for (auto it=clients.begin();it!=clients.end();) { auto* client=*it++; send_latest(client); }
      });
      app.run();
      loop->removePostHandler(&app);
    });
    {
      std::unique_lock<std::mutex> lock(setup_mutex); setup.wait(lock,[&]{ return ready; });
    }
    if (!listen_ok) { network.join(); std::cerr<<"W0 listen failed\n"; return 1; }
    std::cout<<"W0 ready port="<<port<<" model_bytes="<<model->size()<<" crc32="<<crc<<std::endl;
    mjvCamera camera; mjv_defaultCamera(&camera);
    mju_copy3(camera.lookat,sim->model().stat.center); camera.distance=2.5*sim->model().stat.extent;
    mjvPerturb perturb; mjv_defaultPerturb(&perturb);
    mjvOption option; mjv_defaultOption(&option);
    std::vector<std::uint8_t> flags(mjNRNDFLAG,0);
    std::vector<mjtNum> physics(mj_stateSize(&sim->model(),mjSTATE_INTEGRATION));
    using Clock=std::chrono::steady_clock;
    const auto deadline=Clock::now()+std::chrono::seconds(seconds);
    auto next=Clock::now();
    std::size_t captures=0;
    romujoco::Stepper stepper; stepper.set_paced(false); stepper.pause();
    while (!stop.load() && Clock::now()<deadline) {
      int event=0,run=-1;
      {
        const std::lock_guard<std::mutex> lock(control_mutex);
        run=desired_run; desired_run=-1; run_owner.clear();
        if (!commands.empty()) { event=commands.front().event; commands.pop_front(); }
      }
      if (run==1) stepper.resume(); else if (run==0) stepper.pause();
      if (event==2) { sim->reset(); stepper.resync(*sim); ++executed; }
      else {
        if (event==1) { stepper.pause(); stepper.request_single_step(); ++executed; }
        if (stepper.step_due(*sim)) stepper.advance(*sim);
      }
      sim->forward();
      mj_getState(&sim->model(),&sim->data(),physics.data(),mjSTATE_INTEGRATION);
      const auto payload=mujoco::studio::SerializeStatePayload(crc,mjSTATE_INTEGRATION,physics.data(),physics.size()*sizeof(mjtNum),
          camera,perturb,option,sim->model().opt,sim->model().vis,sim->model().stat,flags,nullptr,0);
      auto bytes=std::make_shared<const std::string>(reinterpret_cast<const char*>(payload.data()),payload.size());
      { const std::lock_guard<std::mutex> lock(payload_mutex); latest=std::move(bytes); }
      simulation_time.store(sim->time()); ++captures;
      paused.store(stepper.is_paused());
      if (!pending.exchange(true)) loop->defer([&]{ pending.store(false); });
      next+=std::chrono::microseconds(16667); std::this_thread::sleep_until(next);
    }
    // Only the loop-owned closure closes the app; its listener keeps the loop
    // alive until this queued request. Join before destroying captured state.
    loop->defer(close_network);
    network.join();
    std::cout<<"W0 stopped captures="<<captures<<" ACKs="<<acks<<" frames="<<frames<<" chunks="<<chunks<<" requests="<<model_fetches<<'\n';
    return 0;
  } catch (const std::exception& exception) { std::cerr<<exception.what()<<'\n'; return 1; }
}
