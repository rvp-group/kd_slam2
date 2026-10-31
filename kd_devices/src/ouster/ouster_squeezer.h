#pragma once
#include "ouster/ouster_geometry.h"
#include "ouster/ouster_raw_point.h"
#include <Eigen/Core>
#include <cstdint>
#include <vector>

// one squeezed scan: columns x beams pixels, column-major
struct OusterScan {
  int columns=0;
  int beams=0;
  std::vector<int64_t> stamps;   // [ns] one per column, as it came (also if empty)
  std::vector<uint32_t> pixels;  // [column*beams+row]: range/range_quantum (20 bits)
                                 // | other<<20, 0 = no return
};

// squeezes a raw cloud into a scan and back, given the geometry.
// A point is stored as the range along its beam in quanta, shifted by the
// range offset and rounded
struct OusterSqueezer {
  static constexpr int range_bits=20;

  explicit OusterSqueezer(const OusterGeometry& geometry);

  // the cloud is organized: columns*beams points, empty ones have zero
  // coords and still carry the stamp of their column.
  // false if it is not organized, a point lacks ring/column, or the stamps
  // are not one per column
  bool squeeze(const std::vector<OusterRawPoint>& cloud, OusterScan& scan);
  // gives back the organized cloud, row major: cloud[row*columns+column]
  void unsqueeze(const OusterScan& scan, std::vector<OusterRawPoint>& cloud) const;

  // quality of the last squeeze, the caller decides
  double out_of_model_threshold=0.001;  // [m]
  double rms=0;                          // point to beam [m]
  double max_residual=0;                 // point to beam [m]
  int out_of_model=0;                    // points beyond the threshold
  int out_of_range=0;                    // ranges not fitting in range_bits
  int no_return=0;                       // range <= 0: no return written as the beam origin, stored empty

protected:
  OusterGeometry _geometry;
  std::vector<Eigen::Matrix3d> _rotations;  // one per column
};
