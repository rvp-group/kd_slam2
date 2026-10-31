#include "ouster/ouster_squeezer.h"
#include <Eigen/Geometry>
#include <cmath>

using namespace std;

OusterSqueezer::OusterSqueezer(const OusterGeometry& geometry):
  _geometry(geometry) {
  _rotations.resize(_geometry.columns);
  for (int k=0; k<_geometry.columns; ++k)
    _rotations[k]=Eigen::AngleAxisd(_geometry.columnAngle(k), Eigen::Vector3d::UnitZ()).toRotationMatrix();
}

bool OusterSqueezer::squeeze(const std::vector<OusterRawPoint>& cloud, OusterScan& scan) {
  rms=0;
  max_residual=0;
  out_of_model=0;
  out_of_range=0;
  no_return=0;
  scan.columns=_geometry.columns;
  scan.beams=_geometry.beams;
  scan.stamps.assign(scan.columns, 0);
  scan.pixels.assign(scan.columns*scan.beams, 0);
  if ((int)cloud.size()!=scan.columns*scan.beams)
    return false;

  const uint32_t max_range=(1u<<range_bits)-1;
  vector<bool> stamped(scan.columns, false);
  int n=0;
  for (const auto& p: cloud) {
    if (p.ring<0 || p.ring>=scan.beams || p.column<0 || p.column>=scan.columns)
      return false;
    // all the points of a column share its stamp, empty ones included
    if (!stamped[p.column]) {
      scan.stamps[p.column]=p.t;
      stamped[p.column]=true;
    }
    else if (scan.stamps[p.column]!=p.t)
      return false;
    if (p.x==0 && p.y==0 && p.z==0)
      continue;
    const Eigen::Vector3d& d=_geometry.directions[p.ring];
    const Eigen::Vector3d a=_rotations[p.column].transpose()*Eigen::Vector3d(p.x, p.y, p.z)-_geometry.origin;
    const double rho=a.dot(d);
    const long q=lround(rho/_geometry.range_quantum-_geometry.range_offset);
    if (q<=0) {  // no return, some drivers write it as the beam origin
      ++no_return;
      continue;
    }
    const double residual=a.cross(d).norm();
    rms+=residual*residual;
    max_residual=std::max(max_residual, residual);
    if (residual>out_of_model_threshold)
      ++out_of_model;
    ++n;
    if (q>(long)max_range) {
      ++out_of_range;
      continue;
    }
    scan.pixels[p.column*scan.beams+p.ring]=uint32_t(q) | (uint32_t(p.other)<<range_bits);
  }
  rms=n ? sqrt(rms/n) : 0;
  return true;
}

void OusterSqueezer::unsqueeze(const OusterScan& scan, std::vector<OusterRawPoint>& cloud) const {
  const uint32_t range_mask=(1u<<range_bits)-1;
  cloud.assign(scan.columns*scan.beams, OusterRawPoint());
  for (int k=0; k<scan.columns; ++k) {
    for (int row=0; row<scan.beams; ++row) {
      OusterRawPoint& rp=cloud[row*scan.columns+k];
      rp.t=scan.stamps[k];
      rp.ring=row;
      rp.column=k;
      const uint32_t pixel=scan.pixels[k*scan.beams+row];
      if (!pixel)
        continue;
      const double rho=((pixel & range_mask)+_geometry.range_offset)*_geometry.range_quantum;
      const Eigen::Vector3d p=_rotations[k]*(_geometry.origin+rho*_geometry.directions[row]);
      rp.x=p.x();
      rp.y=p.y();
      rp.z=p.z();
      rp.other=pixel>>range_bits;
    }
  }
}
