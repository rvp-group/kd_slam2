#include <iostream>
#include <string>
#include "kd_app_common_.h"
#include "srrg_system_utils/parse_command_line.h"
#include "srrg_system_utils/system_utils.h"
#include "srrg_property/property_container_manager.h"
#include "kd_io/reader_factory.h"

using namespace srrg2_core;
using namespace kd_io;

const char* banner[] = {
  "kd_translator: converts messages between ros and boss",
  "usage: kd_translator [options]",
  nullptr
};

int main(int argc, char** argv) {
  using namespace std;

  srrgInit(argc, argv);
  ConfigurableManager::initFactory(crawlForFile("dl.conf"));

  srrg2_core::ParseCommandLine cmd(argv, banner);
  srrg2_core::ArgumentString a_config(&cmd, "c",  "config",       "pipeline config file",                                "config.json");
  srrg2_core::ArgumentString a_input (&cmd, "i",  "input",        "name of input bag or mcap file",                      "");
  srrg2_core::ArgumentString a_output (&cmd, "o",  "output",        "name of output mcap",                      "");
  srrg2_core::ArgumentString a_reader (&cmd, "r",  "reader",        "name of message reader",                  "boh");
  srrg2_core::ArgumentString a_writer (&cmd, "w",  "writer",        "name of message writer",                  "mah");
  srrg2_core::ArgumentFlag a_list (&cmd, "l",  "list", "list reader and writers");
  cmd.parse();
  PropertyContainerManager manager;
  cmd.summary();
  manager.read(a_config.value());
  if (a_list.isSet()) {
    cerr << "List mode" << endl;
    auto named_instances=manager.namedInstances();
    for (auto [name, val]: named_instances) {
      auto r=std::dynamic_pointer_cast<MessageReader>(val);
      if (r) {
        cerr << "name: " << name << "\t type: " << val->className() << endl;
        continue;
      }
      auto w=std::dynamic_pointer_cast<MessageWriter>(val);
      if (w) {
        cerr << "name: " << name << "\t type: " << val->className() << endl;
        continue;
      }
    }
    return 0;
  }
  auto _reader = manager.getByName(a_reader.value());
  if (!_reader) {
    cerr << "cannot find a reader named [" << a_reader.value() << "] in config" << endl;
    return -1;
  }
  auto reader=std::dynamic_pointer_cast<MessageReader>(_reader);
  if (! reader) {
    cerr << "unable of upcast object [" << a_reader.value() << "] of type" << _reader->className() << " to MessageReader" << endl;
    return -1;
  }
  auto _writer = manager.getByName(a_writer.value());
  if (!_writer) {
    cerr << "cannot find a writer named [" << a_writer.value() << "] in config" << endl;
    return -1;
  }
  auto writer=std::dynamic_pointer_cast<MessageWriter>(_writer);
  if (! writer) {
    cerr << "unable of upcast object [" << a_writer.value() << "] of type" << _writer->className() << " to MessageWriter" << endl;
    return -1;
  }
  reader->param_bag_path.setValue(a_input.value());
  writer->param_out_path.setValue(a_output.value());
  reader->open();
  writer->open();
  while (reader->isGood()){
    auto m=reader->readOne();
    if (! m)
      break;
    writer->write(m->topic, m->log_stamp_ns, *m);
  }
}
