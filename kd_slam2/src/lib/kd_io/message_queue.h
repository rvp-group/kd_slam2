#pragma once
#include "slam_messages.h"
#include "kd_slam/utils/tqueue_.h"

// multithreaded message queue of fixed capacity, blocking
using MessageQueueBounded = kd_slam::utils::TQueue_<std::shared_ptr<MessageBase>>;
