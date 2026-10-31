#pragma once
#include <cstdint>

// a point of a raw ouster cloud, as found in a bag
struct OusterRawPoint {
  using Other = uint8_t;
  float x=0, y=0, z=0;  // [m] sensor frame
  int64_t t=0;          // [ns] column stamp
  int ring=-1;          // beam index (row), -1 if not available
  int column=-1;        // column index, -1 if not available
  Other other=0;        // e.g. reflectivity, carried along
};
