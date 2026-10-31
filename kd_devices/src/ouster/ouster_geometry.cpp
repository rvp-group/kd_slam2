#include "ouster/ouster_geometry.h"
#include <cmath>

double OusterGeometry::columnAngle(int column) const {
  return theta0+sign*2*M_PI*column/columns;
}
