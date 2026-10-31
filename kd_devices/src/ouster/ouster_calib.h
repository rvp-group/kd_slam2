#pragma once
#include "ouster/ouster_geometry.h"
#include "ouster/ouster_raw_point.h"
#include <Eigen/Core>
#include <cstdint>
#include <vector>

// estimates the geometry of an ouster from one complete cloud, see OusterGeometry
struct OusterCalib {
  using Point = OusterRawPoint;

  OusterGeometry geometry;   // the result

  // quality of the fit
  double rms=0;              // point to beam [m]
  double max_residual=0;     // point to beam [m]
  int iterations=0;

  // columns: of the cloud (its width). Every point needs ring and column.
  // min_range: closer points are ignored. false if it cannot calibrate
  bool calibrate(const std::vector<Point>& cloud, int columns, double min_range=0.3);

  // after calibrate: the sensor ranges are whole quanta, so the fractional
  // part of every range (in quanta) is the same. Their mean, taken as phasors,
  // is geometry.range_offset; it is set only if the phasors agree (their mean
  // length >= min_concentration). Returns the mean length
  double estimateRangeOffset(const std::vector<Point>& cloud, double min_concentration=0.9);

protected:
  bool _assignUV(const std::vector<Point>& cloud, int columns);
  void _initialGuess(const std::vector<Point>& cloud);
  double _fitStep(const std::vector<Point>& cloud);

  std::vector<Eigen::Vector2i> _uv;  // (column, row) per point, -1 if not assigned
  double _min_range=0.3;             // [m] closer points are ignored by the fit
};
