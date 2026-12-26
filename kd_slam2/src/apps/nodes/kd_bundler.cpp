#include "kd_app_common_.h"
#include "kd_slam/bundler/bundler_proc_.h"
#include "instances_2d.h"
#include "instances_3d.h"
#include "kd_net/kd_http_server.h"

using namespace srrg2_core;
using namespace kd_slam;
using namespace kd_slam::frame;
using namespace kd_slam::event;
using namespace kd_slam::apps;

const char* banner[] = {
  "kd_bundler: load a saved map and runs optional bundle adjustment",
  "usage: kd_bundler [options]",
  nullptr
};

template <typename N>
using AppTraits_ = AppTraitsBase_<N, kd_slam::slam::Bundler_<N>>;

using AppTraits2D = AppTraits_<d2::NodeType>;
using AppTraits3D = AppTraits_<d3::NodeType>;

template <typename AppTraits>
static int run(const std::string&        proc_config,
               const std::string&        proc_name,
               bool                      a_gl,
               bool                      a_logger,
               ArgumentString& a_input_map,
               ArgumentString& a_output_map,
               ArgumentString& a_ply,
               ArgumentFlag&   a_bundle,
               ArgumentFlag&   a_ct_bundle,
               ArgumentInt&    a_rounds,
               bool a_web) {
  using namespace std;
  using ProcType   = typename AppTraits::ProcType;
  using NodeType   = typename AppTraits::NodeType;
  using LoaderType = typename AppTraits::LoaderType;
  PropertyContainerManager manager;
  manager.read(proc_config);
  
  if (!a_input_map.isSet()) {
    cerr << "input map (-im) required\n";
    return -1;
  }

  auto proc = manager.getByName<ProcType>(proc_name);
  if (!proc) { cerr << "proc '" << proc_name << "' not found or wrong type\n"; return 1; }
  proc->syncParams();

  KDAppRunner_<AppTraits> runner;
  runner.on_map_save = [&]() {
    if (a_output_map.isSet() && !a_output_map.value().empty())
      proc->map()->write(a_output_map.value());
  };

  list<event::EventSinkPtr> sinks;
  std::shared_ptr<KDHttpServer_<NodeType>> web_server;
  if (a_web) {
    web_server.reset(new KDHttpServer_<NodeType>);
    web_server->runnable=proc.get();
    sinks.push_back(web_server);
  }

  if (a_gl)     sinks.push_back(make_shared<typename AppTraits::GLDrawableType>());
  if (a_logger) sinks.push_back(make_shared<typename AppTraits::LoggerType>());
  if (a_ply.isSet() && !a_ply.value().empty()) {  // [cl/gg] er ply se scrive a setDone, da riga de comando e basta
    auto ply = make_shared<typename AppTraits::PLYWriterType>();
    ply->filename = a_ply.value();
    sinks.push_back(ply);
  }
  runner.setup(proc, shared_ptr<LoaderType>(), sinks);

  if (runner.viewer) {
    runner.viewer->on_bundle         = [&]() { proc->bundle(); };
    runner.viewer->on_ct_bundle      = [&]() { proc->bundleCT(); };
    runner.viewer->on_map_doctor     = [&]() { proc->cure(); };
    runner.viewer->on_map_save       = runner.on_map_save;
    runner.viewer->on_add_pose_noise = [&]() { proc->addPoseNoise(0.1f, 0.05f); };
    runner.viewer->on_add_vel_noise      = [&]() {
        proc->addVelNoise(2.0f, 1.f);
        runner.viewer->on_add_vel_noise = nullptr;
      };
    runner.viewer->on_ct_bundle_vel_only = [&]() { proc->bundleCTVelocityOnly(); };
  }

  auto proc_loop = [&]() {
    auto m = std::make_shared<Map_<NodeType>>();
    m->read(a_input_map.value(), proc->isGPU());
    proc->setMap(m);
    int rounds=1;
    if (a_rounds.isSet())
      rounds=a_rounds.value();
    for (int i=0; i<rounds; ++i)
      if (a_bundle.isSet())
        proc->bundle();
    
    for (int i=0; i<rounds; ++i)
      if (a_ct_bundle.isSet())
        proc->bundleCT();
  };

  if (web_server)
    web_server->run();

  runner.run(proc, nullptr, proc_loop);
  return 0;
}

int main(int argc, char** argv) {
  srrgInit(argc, argv);
  ConfigurableManager::initFactory(crawlForFile("dl.conf"));

  ParseCommandLine cmd(argv, banner);
  ArgumentString a_config    (&cmd, "c",  "config",     "pipeline config file",          "config.json");
  ArgumentString a_proc      (&cmd, "p",  "proc",       "name of processor in config",   "sink");
  ArgumentFlag   a_2d        (&cmd, "2",  "two-dim",    "use 2D pipeline");
  ArgumentFlag   a_gl        (&cmd, "g",  "gl",         "enable GL viewer");
  ArgumentFlag   a_logger    (&cmd, "l",  "logger",     "enable event logger to stderr");
  ArgumentString a_input_map (&cmd, "im", "input-map",  "input map file (.kd)",          "");
  ArgumentString a_output_map(&cmd, "om", "output-map", "output map filename",           "");
  ArgumentString a_ply       (&cmd, "ply","output-ply", "output ply of the keyframes (written at the end)", "");
  ArgumentFlag   a_bundle    (&cmd, "b",  "bundle",     "run ICP bundle adjustment");
  ArgumentFlag   a_ct_bundle (&cmd, "cb", "ct-bundle",  "run CT-ICP bundle adjustment"); 
  ArgumentInt    a_rounds    (&cmd, "nr", "rounds",  "run n iterations", 1); 
  ArgumentFlag   a_web          (&cmd, "web",    "web-server",   "http for controlling the thing");
  cmd.parse();
  cmd.summary();

  if (a_2d.isSet())
    return run<AppTraits2D>(a_config.value(),  a_proc.value(), a_gl.isSet(), a_logger.isSet(),
                            a_input_map, a_output_map, a_ply, a_bundle, a_ct_bundle, a_rounds, a_web.isSet());
  return run<AppTraits3D>(a_config.value(),  a_proc.value(), a_gl.isSet(), a_logger.isSet(),
                          a_input_map, a_output_map, a_ply, a_bundle, a_ct_bundle, a_rounds, a_web.isSet());
}
