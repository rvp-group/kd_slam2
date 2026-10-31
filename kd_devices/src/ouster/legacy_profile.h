#pragma once
#include "ouster/ouster_profile.h"

struct LegacyLidarProfile: public Profile {
  explicit LegacyLidarProfile(OusterParser& parser);
  int parsePacket(const uint8_t* p, size_t size, uint64_t host_ts) override;
};

struct LegacyImuProfile: public Profile {
  explicit LegacyImuProfile(OusterParser& parser);
  int parsePacket(const uint8_t* p, size_t size, uint64_t host_ts) override;
};
