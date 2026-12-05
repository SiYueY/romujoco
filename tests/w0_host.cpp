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
#include <future>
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
#include <sys/resource.h>

namespace {
using Blob = std::shared_ptr<const std::string>;
struct Client { bool in_flight = false; Blob last; std::string ticket; std::chrono::steady_clock::time_point sent; };
struct Ticket { std::size_t epoch; bool connected=false, ready=false; std::chrono::steady_clock::time_point issued; std::string sid; std::size_t acks=0,generation=1; };
struct Command { int event; std::string owner; };
struct Bootstrap { Blob model; std::uint32_t crc; std::size_t generation; };
using Socket = uWS::WebSocket<false, true, Client>;
using Response = uWS::HttpResponse<false>;
struct Transfer { Blob blob; std::size_t start,length; std::chrono::steady_clock::time_point deadline; };
using Transfers = std::unordered_map<Response*,std::shared_ptr<Transfer>>;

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

std::shared_ptr<const Bootstrap> bootstrap_model(const mjModel& model,std::size_t generation,bool invalid_asset,std::string& error) {
  error.clear();
  romujoco::mjModelPtr copy(mj_copyModel(nullptr,&model));
  if (!copy) { error="native model copy failed"; return nullptr; }
  if (invalid_asset) {
    // Actual native resource failure on the copy only: a generated texture is
    // replaced by a by-reference mesh filename, which cannot decode as image.
    if (!copy->ntex || !copy->nmesh || copy->mesh_pathadr[0]<0) { error="fixed fixture has no asset failure case"; return nullptr; }
    copy->tex_adr[0]=-1; copy->tex_pathadr[0]=copy->mesh_pathadr[0];
  }
  for(int i=0;i<copy->ntex;++i) if(copy->tex_adr[i]<0) {
    char diagnostic[2048]{};
    romujoco::mjModelPtr embedded(mj_embedAssets(copy.get(),diagnostic,sizeof(diagnostic)));
    if(!embedded) { error=diagnostic; return nullptr; }
    copy=std::move(embedded); break;
  }
  const auto size=mj_sizeModel(copy.get());
  if(size<=0 || size>256*1024*1024) { error="MJB exceeds W0 256 MiB bound"; return nullptr; }
  auto bytes=std::make_shared<std::string>(static_cast<std::size_t>(size),'\0');
  mj_saveModel(copy.get(),nullptr,bytes->data(),size);
  return std::make_shared<const Bootstrap>(Bootstrap{bytes,crc32(*bytes),generation});
}

std::string json_string(std::string_view value) {
  std::string result="\"";
  for(unsigned char byte:value) {
    if(byte=='"' || byte=='\\') result+='\\';
    if(byte=='\n') result+="\\n";
    else if(byte=='\r') result+="\\r";
    else if(byte=='\t') result+="\\t";
    else if(byte>=32) result+=static_cast<char>(byte);
    else result+='?';
  }
  return result+'"';
}

void send_blob(Response* response, Blob blob, std::size_t start, std::size_t length,
               const char* type, Transfers& transfers,std::size_t& aborts,std::size_t& writable_calls) {
  if (transfers.size()>=24) { response->writeStatus("503 Service Unavailable")->end("transfer limit"); return; }
  auto transfer=std::make_shared<Transfer>(Transfer{std::move(blob),start,length,std::chrono::steady_clock::now()+std::chrono::seconds(30)});
  transfers.emplace(response,transfer);
  const auto finish=[response,&transfers] { transfers.erase(response); };
  response->writeHeader("Content-Type",type)->writeHeader("Cache-Control","no-store")
      ->writeHeader("Cross-Origin-Opener-Policy","same-origin")
      ->writeHeader("Cross-Origin-Embedder-Policy","require-corp");
  response->onAborted([finish,&aborts]{ ++aborts; finish(); });
  const auto result=response->tryEnd(std::string_view(transfer->blob->data()+start,length),length);
  if (result.second) { finish(); return; }
  response->onWritable([response,transfer,start,length,finish,&writable_calls](std::uintmax_t offset) {
    ++writable_calls;
    const auto result=response->tryEnd(std::string_view(transfer->blob->data()+start+offset,length-offset),length);
    if (result.second) finish();
    return result.first;
  });
}
}  // namespace

extern "C" __attribute__((visibility("default"))) int romujoco_w0_run(int argc,char** argv) {
  if (argc!=5 && argc!=6) { std::cerr<<"Usage: w0_host MODEL ASSETS PORT SECONDS [30|60]\n"; return 1; }
  try {
    std::string error;
    auto sim=romujoco::Simulation::load(argv[1],error);
    if (!sim) { std::cerr<<error<<'\n'; return 1; }
    sim->reset("stand"); sim->forward();
    auto bootstrap=bootstrap_model(sim->model(),1,false,error);
    if(!bootstrap) { std::cerr<<error<<'\n'; return 1; }
    const auto initial_size=bootstrap->model->size(),initial_crc=static_cast<std::size_t>(bootstrap->crc);
    auto current_crc=bootstrap->crc;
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
    std::size_t port=0,seconds=0,rate=60;
    if (!number(argv[3],port) || !port || port>65535 || !number(argv[4],seconds) || !seconds || seconds>600) return 1;
    if(argc==6 && (!number(argv[5],rate) || (rate!=30 && rate!=60))) return 1;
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
    std::function<void()> invalidate_network;
    Blob latest;
    std::atomic_bool pending{false},stop{false};
    std::atomic<double> simulation_time{0};
    std::atomic_size_t executed{0};
    std::atomic_bool paused{true};
    std::atomic_bool claim_paused{false};
    std::atomic_size_t captures{0},wakeups{0};
    std::atomic_size_t generation{1};
    std::atomic_bool available{true};
    std::atomic_bool rebuilding{false};
    std::atomic_int rebuild_requested{0};
    std::atomic<double> publish_us_total{0},publish_us_max{0},rebuild_ms{0};
    std::string model_error;
    std::size_t acks=0,frames=0,chunks=0,model_fetches=0,ack_timeouts=0,drains=0,http_timeouts=0,http_aborts=0,http_writable=0;
    std::thread network([&] {
      uWS::App app;
      std::unordered_set<Socket*> clients;
      std::unordered_map<std::string,Ticket> tickets;
      std::size_t next_epoch=0;
      std::random_device random;
      Transfers transfers;
      loop=uWS::Loop::get();
      close_network=[&app]{ app.close(); };
      invalidate_network=[&] {
        while(!clients.empty()) (*clients.begin())->end(4001,"model generation changed");
        while(!transfers.empty()) transfers.begin()->first->close();
        tickets.clear();
        const std::lock_guard<std::mutex> lock(payload_mutex);
        latest.reset(); bootstrap.reset();
      };
      const auto current_bootstrap=[&] {
        const std::lock_guard<std::mutex> lock(payload_mutex); return bootstrap;
      };
      const auto allowed=[&](uWS::HttpRequest* request,bool require_origin) {
        return request->getHeader("host")==host_header &&
            (!require_origin || request->getHeader("origin")==origin);
      };
      const auto page_ticket=[&](uWS::HttpRequest* request) {
        const auto found=tickets.find(std::string(request->getQuery("ticket")));
        if (request->getQuery("generation")!=std::to_string(generation.load()) || found==tickets.end() || found->second.generation!=generation.load() ||
            request->getQuery("epoch")!=std::to_string(found->second.epoch)) return tickets.end();
        return found;
      };
      const auto send_latest=[&](Socket* socket) {
        if(!available.load()) return;
        auto& client=*socket->getUserData();
        Blob snapshot;
        { const std::lock_guard<std::mutex> lock(payload_mutex); snapshot=latest; }
        if (!snapshot || client.in_flight || snapshot==client.last) return;
        const auto status=socket->send(*snapshot,uWS::OpCode::BINARY);
        if (status==Socket::SendStatus::DROPPED) { socket->end(4008,"backpressure"); return; }
        client.in_flight=true; client.last=std::move(snapshot); client.sent=std::chrono::steady_clock::now(); ++frames;
      };
      uWS::App::WebSocketBehavior<Client> behavior;
      behavior.compression=uWS::DISABLED;
      behavior.maxPayloadLength=1024;
      behavior.maxBackpressure=65536;
      behavior.closeOnBackpressureLimit=true;
      behavior.upgrade=[&](Response* response,uWS::HttpRequest* request,auto* context) {
        if (!allowed(request,true)) { response->writeStatus("403 Forbidden")->end("Host/Origin rejected"); return; }
        if(!available.load()) { response->writeStatus("503 Service Unavailable")->end("model unavailable"); return; }
        Client client;
        if (protected_page) {
          const auto ticket=page_ticket(request);
          if (ticket==tickets.end() || ticket->second.connected) { response->writeStatus("409 Conflict")->end("page session rejected"); return; }
          const auto sid=request->getQuery("sid");
          if (sid.empty() || sid.size()>128 || sid.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_.")!=std::string_view::npos) {
            response->writeStatus("400 Bad Request")->end("invalid official sid"); return;
          }
          ticket->second.sid=std::string(sid);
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
          const auto ticket=tickets.find(socket->getUserData()->ticket);
          if (ticket!=tickets.end()) { ticket->second.ready=true; ++ticket->second.acks; }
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
      behavior.drain=[&](Socket*) { ++drains; };
      app.ws<Client>("/state",std::move(behavior));
      app.get("/model",[&](Response* response,uWS::HttpRequest* request) {
        ++model_fetches;
        if (!allowed(request,false)) { response->writeStatus("403 Forbidden")->end("Host rejected"); return; }
        if (protected_page && page_ticket(request)==tickets.end()) { response->writeStatus("409 Conflict")->end("page session rejected"); return; }
        const auto snapshot=current_bootstrap();
        if(!available.load() || !snapshot || snapshot->generation!=generation.load()) { response->writeStatus("503 Service Unavailable")->end("model unavailable"); return; }
        const auto& model=snapshot->model;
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
        send_blob(response,model,start,length,"application/octet-stream",transfers,http_aborts,http_writable);
      });
      app.get("/probe",[&](Response* response,uWS::HttpRequest* request) {
        if (!allowed(request,false)) { response->writeStatus("403 Forbidden")->end("Host rejected"); return; }
        const auto snapshot=current_bootstrap();
        rusage usage{}; getrusage(RUSAGE_SELF,&usage);
        const auto cpu=usage.ru_utime.tv_sec+usage.ru_utime.tv_usec*1e-6+usage.ru_stime.tv_sec+usage.ru_stime.tv_usec*1e-6;
        std::size_t queued=0;
        { const std::lock_guard<std::mutex> lock(control_mutex); queued=commands.size(); }
        std::size_t in_flight=0; for(auto* socket : clients) in_flight+=socket->getUserData()->in_flight;
        response->writeHeader("Content-Type","application/json")->end("{\"acks\":"+std::to_string(acks)+
            ",\"frames\":"+std::to_string(frames)+",\"clients\":"+std::to_string(clients.size())+
            ",\"chunks\":"+std::to_string(chunks)+",\"model_bytes\":"+std::to_string(snapshot?snapshot->model->size():0)+
            ",\"crc32\":"+std::to_string(snapshot?snapshot->crc:0)+",\"generation\":"+std::to_string(generation.load())+
            ",\"available\":"+(available.load()?"true":"false")+",\"rebuilding\":"+(rebuilding.load()?"true":"false")+",\"executed\":"+std::to_string(executed.load())+
            ",\"paused\":"+(paused.load()?"true":"false")+",\"timestep\":"+std::to_string(timestep)+",\"time\":"+std::to_string(simulation_time.load())+
            ",\"queue\":"+std::to_string(queued)+",\"in_flight\":"+std::to_string(in_flight)+",\"ack_timeouts\":"+std::to_string(ack_timeouts)+
            ",\"transfers\":"+std::to_string(transfers.size())+",\"http_timeouts\":"+std::to_string(http_timeouts)+",\"http_aborts\":"+std::to_string(http_aborts)+
            ",\"http_writable\":"+std::to_string(http_writable)+",\"captures\":"+std::to_string(captures.load())+",\"wakeups\":"+std::to_string(wakeups.load())+
            ",\"drains\":"+std::to_string(drains)+",\"cpu_seconds\":"+std::to_string(cpu)+",\"maxrss_kib\":"+std::to_string(usage.ru_maxrss)+
            ",\"publish_us_total\":"+std::to_string(publish_us_total.load())+",\"publish_us_max\":"+std::to_string(publish_us_max.load())+
            ",\"rebuild_ms\":"+std::to_string(rebuild_ms.load())+"}");
      });
      app.post("/probe/claim/:mode",[&](Response* response,uWS::HttpRequest* request) {
        if (!allowed(request,true)) { response->writeStatus("403 Forbidden")->end("Host/Origin rejected"); return; }
        claim_paused.store(request->getParameter(0)=="pause"); response->end("claim boundary changed");
      });
      app.post("/probe/rebuild/:mode",[&](Response* response,uWS::HttpRequest* request) {
        if (!allowed(request,true)) { response->writeStatus("403 Forbidden")->end("Host/Origin rejected"); return; }
        rebuild_requested.store(request->getParameter(0)=="fail"?2:1); response->writeStatus("202 Accepted")->end("rebuild queued");
      });
      app.post("/probe/stall",[&](Response* response,uWS::HttpRequest* request) {
        if (!allowed(request,true)) { response->writeStatus("403 Forbidden")->end("Host/Origin rejected"); return; }
        response->end("controlled loop stall"); std::this_thread::sleep_for(std::chrono::milliseconds(250));
      });
      app.get("/status",[&](Response* response,uWS::HttpRequest* request) {
        if (!allowed(request,false)) { response->writeStatus("403 Forbidden")->end("Host rejected"); return; }
        const auto ticket=page_ticket(request);
        if (ticket==tickets.end()) { response->writeStatus("409 Conflict")->end("stale page"); return; }
        std::string diagnostic;
        { const std::lock_guard<std::mutex> lock(payload_mutex); diagnostic=model_error; }
        if(!available.load()) response->writeStatus("503 Service Unavailable");
        response->writeHeader("Content-Type","application/json")->writeHeader("Cache-Control","no-store")
            ->end("{\"generation\":"+std::to_string(generation.load())+",\"epoch\":"+std::to_string(ticket->second.epoch)+",\"ready\":"+(available.load()&&ticket->second.ready?"true":"false")+
                ",\"available\":"+(available.load()?"true":"false")+",\"acks\":"+std::to_string(ticket->second.acks)+",\"diagnostic\":"+json_string(diagnostic)+"}");
      });
      app.post("/control/:command",[&](Response* response,uWS::HttpRequest* request) {
        if (!allowed(request,true)) { response->writeStatus("403 Forbidden")->end("Host/Origin rejected"); return; }
        if ((!request->getHeader("content-length").empty() && request->getHeader("content-length")!="0") || !request->getHeader("transfer-encoding").empty()) {
          response->writeStatus("400 Bad Request")->end("control requires empty body"); return;
        }
        if(!available.load()) { response->writeStatus("503 Service Unavailable")->end("model unavailable"); return; }
        const auto ticket=tickets.find(std::string(request->getHeader("x-romujoco-ticket")));
        if (request->getHeader("x-romujoco-generation")!=std::to_string(generation.load()) || ticket==tickets.end() || !ticket->second.ready ||
            request->getHeader("x-romujoco-epoch")!=std::to_string(ticket->second.epoch) || request->getHeader("x-romujoco-sid")!=ticket->second.sid) {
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
        response->writeStatus("202 Accepted")->writeHeader("Cache-Control","no-store")->end("queued");
      });
      app.post("/stop",[&](Response* response,uWS::HttpRequest* request) {
        if (!allowed(request,true)) { response->writeStatus("403 Forbidden")->end("Host/Origin rejected"); return; }
        response->end("stopping"); stop.store(true);
      });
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
          tickets.emplace(value,Ticket{epoch,false,false,now,{},0,generation.load()});
          auto page=std::make_shared<std::string>(*found->second);
          page->replace(page->find(marker),marker.size(),"window.romujocoSession = {generation:"+std::to_string(generation.load())+",epoch:"+std::to_string(epoch)+",ticket:\""+value+"\"};");
          send_blob(response,page,0,page->size(),"text/html",transfers,http_aborts,http_writable); return;
        }
        const auto extension=std::filesystem::path(url).extension();
        const char* type=extension==".html" ? "text/html" : extension==".js" ? "text/javascript" : extension==".wasm" ? "application/wasm" : "application/octet-stream";
        send_blob(response,found->second,0,found->second->size(),type,transfers,http_aborts,http_writable);
      });
      app.listen("127.0.0.1",static_cast<int>(port),LIBUS_LISTEN_EXCLUSIVE_PORT,[&](auto* listener) {
        { const std::lock_guard<std::mutex> lock(setup_mutex); listen_ok=listener!=nullptr; ready=true; }
        setup.notify_one();
      });
      // Wakeups are coalesced; the network owns every socket and never reads
      // authoritative model/data. No physics waiting for a socket or ACK.
      loop->addPostHandler(&app,[&](uWS::Loop*) {
        const auto now=std::chrono::steady_clock::now();
        for (auto it=transfers.begin();it!=transfers.end();) {
          auto* response=it->first; const bool expired=now>=it->second->deadline; ++it;
          if(expired) { ++http_timeouts; response->close(); }
        }
        for (auto it=clients.begin();it!=clients.end();) {
          auto* client=*it++;
          if (client->getUserData()->in_flight && now-client->getUserData()->sent>=std::chrono::seconds(5)) {
            ++ack_timeouts; client->end(4008,"ACK deadline");
          } else if(client->getBufferedAmount()>65536) client->end(4008,"backpressure limit");
          else send_latest(client);
        }
      });
      app.run();
      loop->removePostHandler(&app);
    });
    {
      std::unique_lock<std::mutex> lock(setup_mutex); setup.wait(lock,[&]{ return ready; });
    }
    if (!listen_ok) { network.join(); std::cerr<<"W0 listen failed\n"; return 1; }
    std::cout<<"W0 ready port="<<port<<" model_bytes="<<initial_size<<" crc32="<<initial_crc<<std::endl;
    mjvCamera camera; mjv_defaultCamera(&camera);
    mju_copy3(camera.lookat,sim->model().stat.center); camera.distance=2.5*sim->model().stat.extent;
    mjvPerturb perturb; mjv_defaultPerturb(&perturb);
    mjvOption option; mjv_defaultOption(&option);
    std::vector<std::uint8_t> flags(mjNRNDFLAG,0);
    std::vector<mjtNum> physics(mj_stateSize(&sim->model(),mjSTATE_INTEGRATION));
    using Clock=std::chrono::steady_clock;
    const auto deadline=Clock::now()+std::chrono::seconds(seconds);
    auto next=Clock::now();
    romujoco::Stepper stepper; stepper.set_paced(false); stepper.pause();
    bool publish_model=true;
    std::exception_ptr writer_error;
    try {
    while (!stop.load() && Clock::now()<deadline) {
      if(const int mode=rebuild_requested.exchange(0)) {
        const auto rebuild_start=Clock::now();
        rebuilding.store(true);
        { const std::lock_guard<std::mutex> lock(payload_mutex); model_error="Rebuilding model"; }
        available.store(false); const auto next_generation=++generation;
        { const std::lock_guard<std::mutex> lock(control_mutex); commands.clear(); desired_run=-1; run_owner.clear(); }
        auto barrier=std::make_shared<std::promise<void>>(); auto completed=barrier->get_future();
        loop->defer([&,barrier] { invalidate_network(); barrier->set_value(); });
        if(completed.wait_for(std::chrono::seconds(10))!=std::future_status::ready) throw std::runtime_error("W0 invalidation deadline");
        auto rebuilt=bootstrap_model(sim->model(),next_generation,mode==2,error);
        publish_model=bool(rebuilt);
        if(rebuilt) current_crc=rebuilt->crc;
        { const std::lock_guard<std::mutex> lock(payload_mutex); bootstrap=std::move(rebuilt); model_error=error; }
        rebuilding.store(false);
        std::cout<<"W0 rebuild generation="<<next_generation<<" success="<<publish_model<<" error="<<error<<std::endl;
        rebuild_ms.store(std::chrono::duration<double,std::milli>(Clock::now()-rebuild_start).count());
        next=Clock::now();
      }
      int event=0,run=-1;
      {
        const std::lock_guard<std::mutex> lock(control_mutex);
        if (!claim_paused.load()) {
          run=desired_run; desired_run=-1; run_owner.clear();
          if (!commands.empty()) { event=commands.front().event; commands.pop_front(); }
        }
      }
      if (run==1) stepper.resume(); else if (run==0) stepper.pause();
      if (event==2) { sim->reset(); stepper.resync(*sim); ++executed; }
      else {
        if (event==1) { stepper.pause(); stepper.request_single_step(); ++executed; }
        if (stepper.step_due(*sim)) stepper.advance(*sim);
      }
      sim->forward();
      if(publish_model) {
      const auto publish_start=Clock::now();
      mj_getState(&sim->model(),&sim->data(),physics.data(),mjSTATE_INTEGRATION);
      const auto payload=mujoco::studio::SerializeStatePayload(current_crc,mjSTATE_INTEGRATION,physics.data(),physics.size()*sizeof(mjtNum),
          camera,perturb,option,sim->model().opt,sim->model().vis,sim->model().stat,flags,nullptr,0);
      auto bytes=std::make_shared<const std::string>(reinterpret_cast<const char*>(payload.data()),payload.size());
      { const std::lock_guard<std::mutex> lock(payload_mutex); latest=std::move(bytes); }
      available.store(true); ++captures;
      const auto cost=std::chrono::duration<double,std::micro>(Clock::now()-publish_start).count();
      publish_us_total.store(publish_us_total.load()+cost); publish_us_max.store(std::max(publish_us_max.load(),cost));
      }
      simulation_time.store(sim->time());
      paused.store(stepper.is_paused());
      if (!pending.exchange(true)) { ++wakeups; loop->defer([&]{ pending.store(false); }); }
      const auto interval=std::chrono::microseconds(rate==30?33333:16667);
      next+=interval;
      if(next<=Clock::now()) next=Clock::now()+interval;
      std::this_thread::sleep_until(next);
    }
    } catch(...) { writer_error=std::current_exception(); }
    // Only the loop-owned closure closes the app; its listener keeps the loop
    // alive until this queued request. Join before destroying captured state.
    loop->defer(close_network);
    network.join();
    if(writer_error) std::rethrow_exception(writer_error);
    std::cout<<"W0 stopped captures="<<captures.load()<<" ACKs="<<acks<<" frames="<<frames<<" chunks="<<chunks<<" requests="<<model_fetches<<'\n';
    return 0;
  } catch (const std::exception& exception) { std::cerr<<exception.what()<<'\n'; return 1; }
}
