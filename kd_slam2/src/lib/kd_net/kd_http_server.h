#pragma once
#include <thread>
#include <map>
#include <memory>
#include "tiny_http.h"
#include "kd_slam/utils/runnable.h"
#include "kd_slam/map/map_frame_collector_.h"
#include "kd_slam/map/map_event_.h"
#include <mutex>

namespace kd_slam {
  using namespace kd_net;
  using namespace map;
  // [claudio] er server E' un collector, come er viewer: la coda e' quella der dispatcher (capacita' -1), drain() dar flush thread.
  // [claudio] keep_geometry falso (default): de ogni frame se tiene posa e header, la nuvola no.
  template <typename NodeType_>
  struct KDHttpServer_ :
    public map::MapFrameCollector_<NodeType_>
  {
    KDHttpServer_(uint16_t port=8080);
    kd_slam::utils::Runnable* runnable=nullptr;
    HttpServer http_server;
    uint16_t http_port;
    // spawns a dangling thread
    std::thread http_th;
    std::thread flush_th;
    void run();
    void stop();
    ~KDHttpServer_();
    std::map<int, std::unique_ptr<TCPSocket> > event_clients;
    std::mutex conn_mutex;

    std::ostringstream os_log;
    // one hud stream per event kind, sent as "hud_<kind>"
    std::map<std::string, std::ostringstream> os_hud;
    std::list<std::unique_ptr<TCPSocket>> pending_clients;
    void registerEvents();
    std::string client_payload;
  };
}
