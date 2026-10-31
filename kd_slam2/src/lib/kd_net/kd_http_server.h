#pragma once
#include <thread>
#include <map>
#include <memory>
#include "tiny_http.h"
#include "kd_slam/utils/runnable.h"
#include "kd_slam/event/event_dispatcher.h"
#include "kd_slam/event/event_queue.h"
#include "kd_slam/map/map_event_.h"
#include <mutex>

namespace kd_slam {
  using namespace kd_net;
  using namespace map;
  struct KDHttpServer :
    public kd_slam::event::EventSink
  {

    
    KDHttpServer(uint16_t port=8080);
    kd_slam::utils::Runnable* runnable=nullptr;
    HttpServer http_server;
    uint16_t http_port;
    // spawns a dangling thread
    std::thread http_th;
    std::thread flush_th;
    void run();
    void stop();
    ~KDHttpServer();
    std::map<int, std::unique_ptr<TCPSocket> > event_clients;
    std::mutex conn_mutex;

    // invoked by the kd_slam thread or by the drainer
    // adds items to the queue;
    void pushEvent(event::EventBasePtr e) override;
    void setDone() override;
    // this is the dispatcher that routes the events
    std::shared_ptr<event::EventDispatcher> dispatcher;
    kd_slam::event::EventQueue event_queue;
    std::ostringstream os_log;
    // one hud stream per event kind, sent as "hud_<kind>"
    std::map<std::string, std::ostringstream> os_hud;
    std::list<std::unique_ptr<TCPSocket>> pending_clients;
    template <typename NodeType_>
    void registerEvents();
    std::string client_payload;
  };
}
