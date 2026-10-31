#include "core/dev_server.h"
#include "srrg_system_utils/parse_command_line.h"
#include "srrg_property/property_container_manager.h"
#include <iostream>

const char* banner[]={
  "devserver: logs the devices of a config in one session, controlled via web page",
  "usage: devserver -c <config> [-n <name of the DevServer in the config>]",
  0
};

int main(int argc, char** argv) {
  srrg2_core::ParseCommandLine cmd(argv, banner);
  srrg2_core::ArgumentString a_config(&cmd, "c", "config", "config file", "devserver.conf");
  srrg2_core::ArgumentString a_name  (&cmd, "n", "name",   "name of the DevServer in the config", "server");
  cmd.parse();
  srrg2_core::PropertyContainerManager manager;
  manager.read(a_config.value());
  auto server=manager.getByName<DevServer>(a_name.value());
  if (!server)
    return -1;
  server->run();
}
