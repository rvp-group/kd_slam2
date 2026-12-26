#include "kd_http_server.h"
#include <iostream>
#include <string>
#include "kd_slam/d2/typedefs.h"
#include "kd_slam/d3/typedefs.h"
#include "kd_http_server_html.h"
#include "kd_slam/map/map_frame_collector_impl_.h"
using namespace std;


namespace kd_slam {
  using namespace kd_net;

  // the hud shows only the latest event of each kind: constant block height, no flicker
  std::ostringstream& latest(std::ostringstream& os) {
    os.str("");
    os.clear();
    return os;
  }

  // one indented line per candidate, shared by the loop search and the reloc
  void printMatches(std::ostream& os, const std::vector<LoopMatch>& matches) {
    for (const auto& m : matches) {
      os << "\t (ref: " << m.ref
         << fixed << setprecision(1)
         << " chi: " << m.chi2_spatial
         << " dst: " << m.descriptor_distance
         << " ang: " << m.rotation_delta*(180.f/M_PI)
         << " trs: " << m.translation_delta
         << " scr: " << m.score
         << " nscr: " << setprecision(3) << m.nscore << setprecision(1)
         << " cov[%]: " << m.coverage*100
         << " ovp[%]: " << m.overlap*100
         << " inl: " << m.inlier_ratio * 100
         << setprecision(3)
         << " lt: " << m.lambda_t
         << " it: " << m.info_t
         << " lr: " << m.lambda_r
         << " res: " << MatchLabelResultStr[m.match_result]
         << ") " << endl;
    }
  }

  std::string sseChunk(const std::string& event, const std::string& text, bool split=false) {
    std::string preamble = "event: " + event + "\n";
    std::string out;
    size_t b = 0;
    bool first_printed=false;
    while (b < text.size()) {
      if (!first_printed || split) {
        out += preamble;
      }
      size_t e = text.find_first_of("\r\n", b);
      if (e == std::string::npos) e = text.size();
      if (e > b) out += "data: " + text.substr(b, e - b) + "\n";
      b = e + 1;
      if (split) {
        out += "\n";
      }
      first_printed=true;
    }
    return out + "\n"; 
  }

  template <typename NodeType_>
  void KDHttpServer_<NodeType_>::registerEvents() {
    using EvAdded = EventFrameAdded_<NodeType_>;
    using EvKF    = EventKeyframeAdded_<NodeType_>;
    using EvOdom  = EventOdometry_<NodeType_>;
    using EvFact  = EventFactorAdded_<NodeType_>;
    using EvPGO   = EventPGOOptimized_<NodeType_>;
    using EvLoop  = EventLoopSearch;
    using EvReloc = EventRelocalize;
    using EvProc  = EventFrameProcessed;
    using EvTree  = EventLoadTree;
    using EvMop  =  EventMop;
    using EvVel   = EventVelocity_<NodeType_>;

    this->template registerCallback<EvAdded>([this](std::shared_ptr<EvAdded> ev) {
      if (ev->reason==FrameAddedPlaceholder
          || ev->reason==FrameAddedDeskew)
        return;
      ev->print(latest(os_hud["frame"]));
      os_hud["frame"] << endl;
    });
    this->template registerCallback<EvOdom>([this](std::shared_ptr<EvOdom> ev) {
      ev->print(latest(os_hud["odom"]));
      os_hud["odom"] << endl;
    });
    this->template registerCallback<EvMop>([this](std::shared_ptr<EvMop> ev) {
      ev->print(latest(os_hud["mop"]));
      os_hud["mop"] << endl;
    });
    // predicted and correction in separate blocks, latest of each
    this->template registerCallback<EvVel>([this](std::shared_ptr<EvVel> ev) {
      auto& os=os_hud[ev->kind==EvVel::Predicted ? "vel_pred" : "vel_corr"];
      ev->print(latest(os));
      os << endl;
    });
    this->template registerCallback<EvTree>([this](std::shared_ptr<EvTree> ev) {
      ev->print(latest(os_hud["tree"]));
      os_hud["tree"] << endl;
    });
      
    this->template registerCallback<EvKF>([this](std::shared_ptr<EvKF> ev) {
      ev->print(os_log);
      os_log << endl;
    });
    this->template registerCallback<EvFact>([this](std::shared_ptr<EvFact> ev) {
      ev->print(os_log);
      os_log << endl;
    });
    this->template registerCallback<EvPGO>([this](std::shared_ptr<EvPGO> ev) {
      ev->print(os_log);
      os_log << endl;
      if (! ev->message.empty()){
        os_log << ev->message;
      }
    });
    this->template registerCallback<EvLoop>([this](std::shared_ptr<EvLoop> ev){
      if (ev->matches.size()) {
        os_log << "[Loop] " << fixed << setprecision(5) << ev->ts << endl;
        printMatches(os_log, ev->matches);
      }
    });

    this->template registerCallback<EvProc>([this](std::shared_ptr<EvProc> ev) {
      ev->print(latest(os_hud["proc"]));
      os_hud["proc"] << endl;
      for (auto& [kind, os]: os_hud) {
        const std::string text=os.str();
        if (text.empty())
          continue;
        client_payload.append(sseChunk("hud_"+kind, text));
        os.str("");
        os.clear();
      }
      client_payload.append(sseChunk("log", os_log.str(),true));
      os_log.str("");
      os_log.clear();
    });
    
    this->template registerCallback<EvReloc>([this](std::shared_ptr<EvReloc> ev) {
      // only the current kf, no real candidate: nothing to show
      if (ev->matches.empty())
        return;
      ev->print(os_log);
      os_log << endl;
      printMatches(os_log, ev->matches);
    });
    
    this->on_unknown_event=[this](EventBasePtr ev){
      ev->print(latest(os_hud["other"]));
      os_hud["other"]<<endl;
    };
  }
 

  template <typename NodeType_>
  KDHttpServer_<NodeType_>::KDHttpServer_(uint16_t port) :
    http_port(port){
    this->setCapacity(-1);
    registerEvents();
  }
  
    
  template <typename NodeType_>
  void KDHttpServer_<NodeType_>::run() {
    auto flush_fn = [&] () {
      while (http_server._run) {
        {
          std::lock_guard<std::mutex> guard(conn_mutex);
          for (auto& p: pending_clients) {
            event_clients[p->_socket_fd]=std::move(p);
          }
          pending_clients.clear();
        }
        this->drain();
        for(auto it=event_clients.begin(); it!=event_clients.end();){
          auto& conn=it->second;
          int ret=conn->sendData((const uint8_t*) client_payload.data(), client_payload.length());
          if (ret<0) {
            cerr << "closing connection " << it->first << endl;
            it=event_clients.erase(it);
            continue;
          }
          ++it;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
        client_payload.clear();
      }
    };

    flush_th=std::thread(flush_fn);
    if (http_server.listen(http_port)) {
      http_server.on_request = [&](HTTPRequest& req) {
        HTTPResponse resp;
        if (req.path=="/events") {
          resp.status=200;
          resp.reason="OK";
          resp.headers.insert({"Content-Type", "text/event-stream"});
          resp.headers.insert({"Connection", "keep-alive"});
          resp.headers.insert({"Cache-Control", "no-cache"});
          auto bytes=resp.toByteArray(false);
          if (req.conn) {
            req.conn->sendData((const uint8_t*)bytes.data(), bytes.size());
            cerr << "new connection, sock fd: " << req.conn->_socket_fd << endl;
            std::lock_guard<std::mutex> guard(conn_mutex);
            pending_clients.push_back(std::move(req.conn));
          }
                          
        } else if (req.path=="/start") {
          if (runnable)
            runnable->run(true);
          std::string body="{\"ok\":true}";
          resp.status=200;
          resp.reason="OK";
          resp.payload.assign(body.begin(), body.end());
          resp.headers.insert({"Content-Type", "application/json"});
        } else if (req.path=="/stop") {
          if (runnable)
            runnable->run(false);
          std::string body="{\"ok\":true}";
          resp.status=200;
          resp.reason="OK";
          resp.payload.assign(body.begin(), body.end());
          resp.headers.insert({"Content-Type", "application/json"});
        } else if (req.path=="/") {
          resp.status=200;
          resp.reason="OK";
          resp.payload.assign(static_page_body.begin(), static_page_body.end());
          resp.headers.insert({"Content-Type", "text/html"});
        } else {
          resp.status=404;
          resp.reason="Not Found";
        }
        return resp;
      };
      http_th= std::thread([&]{ http_server.spin(); });
      cerr << "http stats on port " << http_port << endl;
    } else {
      cerr << "failed to bind http port " << http_port << endl;
    }
  }  
  template <typename NodeType_>
  void KDHttpServer_<NodeType_>::stop() {
    http_server._run=false;
  }
  
  template <typename NodeType_>
  KDHttpServer_<NodeType_>::~KDHttpServer_(){
    stop();
    if (flush_th.joinable()){
      flush_th.join();
    }
    if (http_th.joinable()){
      http_th.join();
    }
  }

  template struct KDHttpServer_<d2::NodeType>;
  template struct KDHttpServer_<d3::NodeType>;
}
