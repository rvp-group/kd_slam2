#pragma once
#include "ouster/ouster_profile.h"

// RNG19_RFL8_SIG16_NIR16 single-return profile
struct Rng19LidarProfile: public Profile {
  explicit Rng19LidarProfile(OusterParser& parser);
  int parsePacket(const uint8_t* p, size_t size, uint64_t host_ts) override;
};
