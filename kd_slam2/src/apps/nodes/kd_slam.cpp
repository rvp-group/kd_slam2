
#include "kd_app_common_.h"
#include "kd_slam/slam/slam_proc_.h"
#include "kd_io/kd_state_writer_.h"
#include "instances_2d.h"
#include "instances_3d.h"
#include "kd_net/kd_http_server.h"

using namespace srrg2_core;
using namespace kd_slam;
using namespace kd_slam::frame;
using namespace kd_slam::event;
using namespace kd_slam::apps;

const char* banner[] = {
  "kd_slam2_runner: config-driven SLAM/odometry pipeline",
  "usage: kd_slam2_runner [options]",
  nullptr
};

template <typename N>
struct AppTraits_ : public AppTraitsBase_<N, kd_slam::slam::SLAM_<N>> {
  using StateWriterType = kd_slam::KDStateWriter_<N>;
};

using AppTraits2D = AppTraits_<d2::NodeType>;
using AppTraits3D = AppTraits_<d3::NodeType>;

template <typename AppTraits>
static int run(PropertyContainerManager& manager,
               const std::string&        loader_name,
               const std::string&        proc_name,
               bool                      a_gl,
               bool                      a_logger,
               ArgumentString& a_input,
               ArgumentString& a_output_tum,
               ArgumentString& a_output_state,
               ArgumentString& a_output_map,
               bool                      a_web) {
  using namespace std;
  using ProcType        = typename AppTraits::ProcType;
  using LoaderType      = typename AppTraits::LoaderType;
  using FrameTree       = typename AppTraits::FrameTree;
  using StateWriterType = typename AppTraits::StateWriterType;
  using TUMWriterType   = typename AppTraits::TUMWriterType;

  auto loader_ = manager.getByName(loader_name);
  if (!loader_) {
    cerr << "loader '" << loader_name << "' not found\n";
    return 1;
  }
  auto loader = dynamic_pointer_cast<LoaderType>(loader_);
  if (!loader) {
    cerr << "wrong loader type: " << loader_->className() << "\n";
    return 1;
  }

  if (a_input.isSet())
    if (auto reader = loader->param_reader.value())
      reader->param_bag_path.setValue(a_input.value());

  auto proc = manager.getByName<ProcType>(proc_name);
  if (!proc) {
    cerr << "proc '" << proc_name << "' not found or wrong type\n";
    return 1;
  }
  proc->syncParams();

  FrameQueueBounded queue(4);
  loader->setFrameQueue(queue);

  KDAppRunner_<AppTraits> runner;
  runner.on_map_save = [&]() {
    if (a_output_map.isSet() && !a_output_map.value().empty())
      saveMap(a_output_map.value(), *proc->map());
  };

  list<event::EventSinkPtr> sinks;
  std::shared_ptr<KDHttpServer> web_server;
  if (a_web) {
    web_server.reset(new KDHttpServer);
    web_server->runnable=proc.get();
    auto collector=std::make_shared<kd_slam::map::MapFrameCollector_<typename ProcType::NodeType>>();
    web_server->event_queue.event_sinks.push_back(collector);
    collector->keep_geometry=true;
    sinks.push_back(web_server);
    
  }
  
  if (a_gl)     sinks.push_back(make_shared<typename AppTraits::GLDrawableType>());
  if (a_logger) sinks.push_back(make_shared<typename AppTraits::LoggerType>());

  shared_ptr<TUMWriterType> tum_writer;
  ofstream os_tum;
  if (a_output_tum.isSet()) {
    os_tum.open(a_output_tum.value());
    tum_writer = make_shared<TUMWriterType>();
    tum_writer->output_stream = &os_tum;
    sinks.push_back(tum_writer);
  }

  shared_ptr<StateWriterType> state_writer;
  ofstream os_state;
  if (a_output_state.isSet()) {
    os_state.open(a_output_state.value());
    state_writer = make_shared<StateWriterType>();
    state_writer->output_stream = &os_state;
    sinks.push_back(state_writer);
  }

  runner.setup(proc, loader, sinks);

  bool reset_requested=false;
  auto on_reset = [&]() {
    reset_requested=true;
  };

  if (runner.viewer) {
    //runner.viewer->on_bundle    = [&]() { proc->bundle(); };
    //runner.viewer->on_ct_bundle = [&]() { proc->bundleCT(); };
    runner.viewer->on_map_save  = runner.on_map_save;
    runner.viewer->on_reset  = on_reset;
  }

  bool first_frame=true;
  auto proc_loop = [&]() {
    pthread_setname_np(pthread_self(), "runner");
    while (true) {
      if (reset_requested) {
        proc->reset();
        first_frame=true;
        reset_requested=false;
      }
      FrameQueueBounded::ItemType frame;
      if (!queue.pop(frame)) {
        proc->push(frame);
        break;
      }
      if (first_frame) {
        if (runner.viewer)
          proc->run(false);
        else
          proc->run(true);
        first_frame=false;
      }
      auto ft = dynamic_pointer_cast<FrameTree>(frame);
      if (!ft || !ft->tree)
        continue;
      proc->push(ft);
    }
    proc->printLoopStats(cerr);
  };

  if (web_server)
    web_server->run();
  loader->run();
  runner.run(proc, loader, proc_loop);
  return 0;
}

int main(int argc, char** argv) {
  setupMain(argc, argv);
  ParseCommandLine cmd(argv, banner);
  ArgumentString a_config      (&cmd, "c",    "config",          "pipeline config file",          "config.json");
  ArgumentString a_loader      (&cmd, "L",    "loader",          "name of loader in config",      "loader");
  ArgumentString a_proc        (&cmd, "p",    "proc",            "name of processor in config",   "sink");
  ArgumentFlag   a_2d          (&cmd, "2",    "two-dim",         "use 2D pipeline");
  ArgumentFlag   a_gl          (&cmd, "g",    "gl",              "enable GL viewer");
  ArgumentFlag   a_web          (&cmd, "web",    "web-server",   "http for controlling the thing");
  ArgumentFlag   a_logger      (&cmd, "l",    "logger",          "enable event logger to stderr");
  ArgumentString a_input       (&cmd, "i",    "input",           "input bag or mcap file",        "");
  ArgumentString a_output_tum  (&cmd, "ot",   "output-tum",      "output TUM trajectory",         "");
  ArgumentString a_output_state(&cmd, "os",   "output-state",    "output state filename",         "");
  ArgumentString a_output_map  (&cmd, "om",   "output-map",      "output map filename",           "");
  cmd.parse();

  PropertyContainerManager manager;
  cmd.summary();
  manager.read(a_config.value());

  if (a_2d.isSet())
    return run<AppTraits2D>(manager, a_loader.value(), a_proc.value(),
                            a_gl.isSet(), a_logger.isSet(),
                            a_input, a_output_tum, a_output_state, a_output_map, a_web.isSet());
  return run<AppTraits3D>(manager, a_loader.value(), a_proc.value(),
                          a_gl.isSet(), a_logger.isSet(),
                          a_input, a_output_tum, a_output_state, a_output_map, a_web.isSet());
}
