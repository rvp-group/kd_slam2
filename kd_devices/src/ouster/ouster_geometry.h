#pragma once
#include <Eigen/Core>
#include <vector>

// the beam model of an ouster. In the frame of a column (the sensor frame
// rotated back by the column angle) every beam is a fixed ray:
//   p = R_z(columnAngle(k)) * (origin + rho * directions[row])
// origin has y=0, which fixes the gauge between theta0 and the directions
struct OusterGeometry {
  int columns=0;                                    // per revolution
  int beams=0;
  double theta0=0;                                  // [rad] angle of column 0
  double sign=-1;                                   // direction of rotation
  Eigen::Vector3d origin=Eigen::Vector3d::Zero();   // optical center [m]
  std::vector<Eigen::Vector3d> directions;          // unit, outward, one per beam
  double range_quantum=0.001;                       // [m] of the squeezed ranges
  double range_offset=0;                            // [quanta] phase of the sensor range grid

  double columnAngle(int column) const;
};
