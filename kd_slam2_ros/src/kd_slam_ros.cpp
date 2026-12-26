// [cl/gg] kd_slam co' er cacatore ROS attaccato: stesso config, stesso runner. Copia de kd_slam.cpp senza web,
// [cl/gg] pe' fa converge'; quanno se capisce cosa resta se scorpora.
#include "apps/kd_app_common_.h"
#include "kd_slam/slam/slam_proc_.h"
#include "kd_io/kd_state_writer_.h"
#include "instances_2d.h"
#include "instances_3d.h"
#include "kd_ros_publisher_.h"
#include "ros_init.h"

using namespace srrg2_core;
using namespace kd_slam;
using namespace kd_slam::frame;
using namespace kd_slam::event;
using namespace kd_slam::apps;

const char* banner[] = {
  "kd_slam_ros: kd_slam that also publishes to ROS (keyframes, edges, current cloud, tf)",
  "usage: kd_slam_ros [options] [--ros-args ...]",
  nullptr
};

template <typename N>
struct AppTraits_ : public AppTraitsBase_<N, kd_slam::slam::SLAM_<N>> {
  using StateWriterType = kd_slam::KDStateWriter_<N>;
  using PublisherType   = kd_slam::KDRosPublisher_<N>;
};

using AppTraits2D = AppTraits_<d2::NodeType>;
using AppTraits3D = AppTraits_<d3::NodeType>;

template <typename AppTraits>
static int run(rclcpp::Node::SharedPtr   node,
               const std::string&        proc_config,
               const std::string&        prod_name,
               const std::string&        proc_name,
               bool                      a_gl,
               bool                      a_logger,
               ArgumentString& a_input,
               ArgumentString& a_output_tum,
               ArgumentString& a_output_state,
               ArgumentString& a_output_map,
               ArgumentString& a_reader) {
  using namespace std;
  using ProcType        = typename AppTraits::ProcType;
  using LoaderType      = typename AppTraits::LoaderType;
  using StateWriterType = typename AppTraits::StateWriterType;
  using TUMWriterType   = typename AppTraits::TUMWriterType;
  using PublisherType   = typename AppTraits::PublisherType;
  PropertyContainerManager manager;
  manager.read(proc_config);

  auto proc = manager.getByName<ProcType>(proc_name);
  if (!proc) {
    cerr << "proc '" << proc_name << "' not found or wrong type\n";
    return 1;
  }
  proc->syncParams();

  auto producer = manager.getByName<LoaderType>(prod_name);
  if (!producer) {
    cerr << "producer '" << prod_name << "' not found or wrong type\n";
    return 1;
  }

  std::shared_ptr <MessageReader> reader;
  if (a_reader.isSet()) {
    manager.read(a_reader.value());
    reader=manager.getByName<MessageReader>("reader");
  } else {
    reader = producer->param_reader.constValue();
  }
  if (! reader) {
    cerr << "config does not have an ingest layer" << endl;
    return 2;
  }
  producer->param_reader.setValue(reader);
  if (a_input.isSet())
    reader->param_bag_path.setValue(a_input.value());

  using QueueType = FrameQueueBounded_<typename AppTraits::NodeType>;
  QueueType queue(4);
  producer->setFrameQueue(queue);

  KDAppRunner_<AppTraits> runner;
  runner.on_map_save = [&]() {
    if (a_output_map.isSet() && !a_output_map.value().empty())
      proc->map()->write(a_output_map.value());
  };

  list<event::EventSinkPtr> sinks;
  sinks.push_back(make_shared<PublisherType>(node));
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

  runner.setup(proc, producer, sinks);

  bool reset_requested=false;
  if (runner.viewer) {
    runner.viewer->on_map_save = runner.on_map_save;
    runner.viewer->on_reset    = [&]() { reset_requested=true; };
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
      typename QueueType::ItemType frame;
      if (!queue.pop(frame)) {
        proc->push(frame);
        break;
      }
      if (first_frame) {
        proc->run(! runner.viewer);
        first_frame=false;
      }
      if (!frame || !frame->tree)
        continue;
      proc->push(frame);
    }
    proc->printLoopStats(cerr);
  };

  producer->run();
  runner.run(proc, producer, proc_loop);
  return 0;
}

int main(int argc, char** argv) {
  srrgInit(argc, argv);
  kd_ros::initOnce();
  ConfigurableManager::initFactory(crawlForFile("dl.conf"));

  ParseCommandLine cmd(argv, banner);
  ArgumentString a_config      (&cmd, "c",    "config",          "pipeline config file",          "config.json");
  ArgumentString a_prod        (&cmd, "L",    "pre",             "name of producer in config",    "preproc");
  ArgumentString a_proc        (&cmd, "p",    "proc",            "name of processor in config",   "sink");
  ArgumentFlag   a_2d          (&cmd, "2",    "two-dim",         "use 2D pipeline");
  ArgumentFlag   a_gl          (&cmd, "g",    "gl",              "enable GL viewer");
  ArgumentFlag   a_logger      (&cmd, "l",    "logger",          "enable event logger to stderr");
  ArgumentString a_input       (&cmd, "i",    "input",           "input bag or mcap file",        "");
  ArgumentString a_output_tum  (&cmd, "ot",   "output-tum",      "output TUM trajectory",         "");
  ArgumentString a_output_state(&cmd, "os",   "output-state",    "output state filename",         "");
  ArgumentString a_output_map  (&cmd, "om",   "output-map",      "output map filename",           "");
  ArgumentString a_reader      (&cmd, "r",    "reader config",   "config file for the ingest layer, if not specified in producer via config", "");
  cmd.parse();
  cmd.summary();

  auto node = std::make_shared<rclcpp::Node>("kd_slam");
  int ret = 0;
  if (a_2d.isSet())
    ret = run<AppTraits2D>(node, a_config.value(), a_prod.value(), a_proc.value(),
                           a_gl.isSet(), a_logger.isSet(),
                           a_input, a_output_tum, a_output_state, a_output_map, a_reader);
  else
    ret = run<AppTraits3D>(node, a_config.value(), a_prod.value(), a_proc.value(),
                           a_gl.isSet(), a_logger.isSet(),
                           a_input, a_output_tum, a_output_state, a_output_map, a_reader);
  return ret;
}
