#include "kd_app_common_.h"
#include "kd_tools/kd_tumtool_.h"

using namespace srrg2_core;
using namespace kd_slam;
using namespace kd_slam::frame;
using namespace kd_slam::event;

const char* banner[] = {
  "kd_tumtool: checks a TUM trajectory against the scans of its bag: relations, heat map, or map without dynamics",
  "usage: kd_tumtool [options]",
  nullptr
};

template <typename N>
using AppTraits_ = kd_slam::apps::AppTraitsBase_<N, KDTumTool_<N> >;

using AppTraits2D = AppTraits_<d2::NodeType>;
using AppTraits3D = AppTraits_<d3::NodeType>;

template <typename AppTraits>
static int run(const std::string&        proc_config,
               const std::string&        proc_name,
               const std::string&        prod_name,
               ArgumentString& a_input,
               ArgumentString& a_input_tum,
               ArgumentDouble& a_time_offset,
               ArgumentInt&    a_mode,
               ArgumentString& a_reader,
               ArgumentString& a_output) {
  using namespace std;
  using ProcType        = typename AppTraits::ProcType;
  using LoaderType      = typename AppTraits::LoaderType;
  PropertyContainerManager manager;
  manager.read(proc_config);

  // load the proc pipeline
  auto proc = manager.getByName<ProcType>(proc_name);
  if (!proc) {
    cerr << "proc '" << proc_name << "' not found or wrong type\n";
    return 1;
  }
  if (a_mode.isSet()) {  // [claudio/gg] er modo da fori, cosi' la config resta una a sensore
    proc->param_mode.setValue(a_mode.value());
  }
  proc->syncParams();
  cerr <<  "proc found" << proc->className() << endl;
  if (a_input_tum.isSet()) {
    proc->tum_traj.read(a_input_tum.value(), a_time_offset.value());
  }
  if (a_output.isSet()) {
    proc->param_rel_filename.setValue(a_output.value());
  }
  // load the ingest layer (preprocessing)
  auto producer = manager.getByName<LoaderType>(prod_name);
  if (!producer) {
    cerr << "producer '" << prod_name << "' not found or wrong type\n";
    return 1;
  }
  
  // load the reader, if specified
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
  
  if (a_input.isSet()) {
    reader->param_bag_path.setValue(a_input.value());
  } 

  using QueueType = FrameQueueBounded_<typename AppTraits::NodeType>;  // [claudio/gg]
  QueueType queue(4);
  producer->setFrameQueue(queue);

  kd_slam::apps::KDAppRunner_<AppTraits> runner;


  auto proc_loop = [&]() {
    pthread_setname_np(pthread_self(), "runner");
    while (true) {
      typename QueueType::ItemType frame;
      if (!queue.pop(frame)) {
        break;
      }
      proc->run(true);
      if (!frame)  // [claudio/gg] er cast e' morto, viva er payload
        continue;
      proc->push(frame);
    }
    proc->finalize();
  };

  producer->run();
  runner.run(proc, producer, proc_loop);
  return 0;
}

int main(int argc, char** argv) {
  srrgInit(argc, argv);
  ConfigurableManager::initFactory(crawlForFile("dl.conf"));

  ParseCommandLine cmd(argv, banner);
  ArgumentString a_config      (&cmd, "c",    "config",          "pipeline config file",          "config.json");
  ArgumentString a_prod        (&cmd, "L",    "preproc"     ,    "name of producer in config",    "preproc");
  ArgumentString a_proc        (&cmd, "p",    "proc",            "name of processor in config",   "sink");
  ArgumentString a_output      (&cmd, "or",   "output-rel",    "output rel file",        "");
  ArgumentString a_input       (&cmd, "i",    "input",           "input bag or mcap file",        "");
  ArgumentString a_input_tum   (&cmd, "it",   "input-tum",       "input TUM trajectory",         "");
  ArgumentDouble a_time_offset (&cmd, "to",   "time-offset",     "seconds added to the TUM stamps (0.05 if poses are at mid scan, as in VBR gt)", 0.);
  ArgumentInt    a_mode        (&cmd, "m",    "mode",            "0: relations, 1: heat map, 2: map without dynamics, 3: raw map; if not set, the one in the config", 0);
  ArgumentString a_reader      (&cmd, "r",    "reader config",   "config file for the ingest layer, if not specified in producer via config", "");
  ArgumentFlag   a_2d          (&cmd, "2",    "2D",   "use 2D rels");
  cmd.parse();

  cmd.summary();
  
  if (a_2d.isSet())
    return run<AppTraits2D>(a_config.value(), a_proc.value(), a_prod.value(),
                            a_input, a_input_tum, a_time_offset, a_mode, a_reader, a_output);
  return run<AppTraits3D>(a_config.value(), a_proc.value(), a_prod.value(),
                          a_input, a_input_tum, a_time_offset, a_mode, a_reader, a_output);
}
