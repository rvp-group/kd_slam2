#include "srrg_boss/serializable.h"
#include "core/dev_server.h"
#include "core/packet_logger.h"
#include "kd_net/json_parser.h"
#include <signal.h>
#include <iostream>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <chrono>

using namespace std;
using namespace kd_net;

static volatile sig_atomic_t running=true;

static void sigintHandler(int){
  running=false;
}

static std::string timestampPrefix() {
  auto t=std::chrono::system_clock::to_time_t(std::chrono::system_clock::now());
  std::ostringstream os;
  os << std::put_time(std::localtime(&t), "%Y%m%d_%H%M%S");
  return os.str();
}

static HTTPResponse jsonResponse(const std::string& body) {
  HTTPResponse resp;
  resp.status=200;
  resp.reason="OK";
  resp.payload.assign(body.begin(), body.end());
  resp.headers.insert({"Content-Type", "application/json"});
  return resp;
}

std::unique_ptr<JsonMapItem> DevStats::toJson() const {
  auto m=std::make_unique<JsonMapItem>();
  auto num=[](long long v){ return std::make_unique<JsonSingleItem>(JsonItemBase::JsonItemType::NUMBER, std::to_string(v)); };
  auto dnum=[](double v){ return std::make_unique<JsonSingleItem>(JsonItemBase::JsonItemType::NUMBER, std::to_string(v)); };
  (*m)["ts"]=num(ts);
  (*m)["frames"]=num(frames);
  (*m)["freq"]=dnum(freq);
  (*m)["size(MB)"]=dnum(double(bytes)/(1024*1024));
  (*m)["drops"]=num(drops);
  return m;
}

std::string DevServer::_statsJson() {
  std::lock_guard<std::mutex> lk(_stats_mtx);
  JsonMapItem root;
  root["status"]=std::make_unique<JsonSingleItem>(JsonItemBase::JsonItemType::STRING, _status);
  root["filename"]=std::make_unique<JsonSingleItem>(JsonItemBase::JsonItemType::STRING, _prefix);
  for (size_t i=0; i<_stats.size() && i<param_devices.size(); ++i)
    root[param_devices.value(i)->name()]=_stats[i].toJson();
  ostringstream os;
  int lev=0;
  root.print(os, lev);
  return os.str();
}

void DevServer::_session() {
  auto prefix=timestampPrefix();
  const size_t n=param_devices.size();
  std::vector<std::unique_ptr<PacketLogger>> loggers;
  std::vector<uint64_t> prev_ts(n, 0);
  {
    std::lock_guard<std::mutex> lk(_stats_mtx);
    _stats.assign(n, DevStats());
    _status="Running";
    _prefix=prefix;
  }
  cerr << "Start " << prefix << endl;
  std::string status="Stopped";
  try {
    for (size_t i=0; i<n; ++i) {
      auto dev=param_devices.value(i);
      if (dev->name().empty())
        throw std::runtime_error("every device needs a name");
      std::string base=prefix+"_"+dev->name();
      loggers.push_back(std::make_unique<PacketLogger>());
      PacketLogger* logger=loggers.back().get();
      dev->on_data=[&, i, logger](uint64_t ts, int channel, const uint8_t* buf, size_t len){
        logger->push(ts, channel, buf, len);
        uint64_t dt=1e9;
        if (prev_ts[i]>0)
          dt=ts-prev_ts[i];
        prev_ts[i]=ts;
        std::lock_guard<std::mutex> lk(_stats_mtx);
        DevStats& s=_stats[i];
        s.ts=ts;
        s.freq=1e9/dt;
        s.bytes+=len;
        s.drops=logger->numDrops();
        ++s.frames;
      };
      // the device metadata goes to the json, the .ts stays pure
      dev->on_config=[base](JsonMapItem& config) {
        std::ofstream os(base+".json");
        int lev=0;
        config.print(os, lev);
      };
      dev->open();
      // files are created only once the device is up, no empty dumps on errors
      logger->open(base);
    }
    for (size_t i=0; i<n; ++i)
      param_devices.value(i)->start(1000);
    while (_session_run && running)
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
  } catch (const std::exception& e) {
    cerr << "session error: " << e.what() << endl;
    status=std::string("Error: ")+e.what();
  }
  for (size_t i=0; i<n; ++i) {
    auto dev=param_devices.value(i);
    dev->close(); // stops the spin too, safe if open failed
    // the callbacks capture this scope
    dev->on_data=nullptr;
    dev->on_config=nullptr;
  }
  for (auto& logger: loggers)
    logger->close();
  std::lock_guard<std::mutex> lk(_stats_mtx);
  _status=status;
}
void DevServer::_start() {
  if (_session_run)
    return;
  if (_session_th.joinable()) // a session that ended on its own (error)
    _session_th.join();
  _session_run=true;
  _session_th=std::thread(&DevServer::_session, this);
}

void DevServer::_stop() {
  if (!_session_run)
    return;
  cerr << "Stop!" << endl;
  _session_run=false;
  if (_session_th.joinable())
    _session_th.join();
}

HTTPResponse DevServer::_onRequest(const HTTPRequest& req) {
  if (req.path=="/stats")
    return jsonResponse(_statsJson());
  if (req.path=="/start" || req.path=="/stop") {
    if (req.path=="/start")
      _start();
    else
      _stop();
    auto resp=jsonResponse("{\"ok\":true}");
    resp.headers.insert({"Connection", "close"});
    return resp;
  }
  HTTPResponse resp;
  if (req.path=="/") {
    static const std::string body =
      "<button onclick=\"fetch('/start',{method:'POST'})\">Start</button>"
      "<button onclick=\"fetch('/stop',{method:'POST'})\">Stop</button>"
      "<pre id=s></pre><script>"
      "setInterval(function(){"
      "fetch('/stats').then(function(r){return r.json()}).then(function(j){"
      "document.getElementById('s').textContent=JSON.stringify(j,null,2)})}"
      ",100)</script>";
    resp.status=200;
    resp.reason="OK";
    resp.payload.assign(body.begin(), body.end());
    resp.headers.insert({"Content-Type", "text/html"});
  } else {
    resp.status=404;
    resp.reason="Not Found";
  }
  return resp;
}

void DevServer::run() {
  HttpServer http_server;
  if (!http_server.listen(param_http_port.constValue())) {
    cerr << "failed to bind http port " << param_http_port.constValue() << endl;
    return;
  }
  http_server.on_request=[this](const HTTPRequest& req) { return _onRequest(req); };
  std::thread http_thr([&]{ http_server.spin(); });
  cerr << "http stats on port " << param_http_port.constValue() << endl;
  signal(SIGINT, sigintHandler);
  while (running)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
  _stop();
  http_server._run=false;
  cerr << "shutting down web server" << endl;
  http_server.stop();
  http_thr.join();
}

static void __attribute__((constructor)) registerDevServer() {
  BOSS_REGISTER_CLASS(DevServer);
}
