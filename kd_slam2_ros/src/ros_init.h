#pragma once
#include <rclcpp/rclcpp.hpp>
#include "srrg_system_utils/system_utils.h"

namespace kd_ros {
  // [claudio] accenne rclcpp si nun l'ha gia' acceso nisuno; prima lo faceva er bridge de srrg2, pace all'anima sua.
  // [claudio] solo SIGTERM a rclcpp: er Ctrl-C resta nostro, come cor bridge
  inline void initOnce() {
    if (rclcpp::ok())
      return;
    rclcpp::init(srrg2_core::srrg_argc, srrg2_core::srrg_argv,
                 rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::SigTerm);
  }
}
