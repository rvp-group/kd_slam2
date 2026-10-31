#include "ouster/ouster_calib.h"
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <complex>

using namespace std;

// (column, row) of every point, from the point itself
bool OusterCalib::_assignUV(const std::vector<Point>& cloud, int columns) {
  geometry.columns=columns;
  geometry.beams=0;
  _uv.resize(cloud.size());
  for (size_t i=0; i<cloud.size(); ++i) {
    const Point& p=cloud[i];
    if (p.ring<0 || p.column<0 || p.column>=columns)
      return false;
    _uv[i]=Eigen::Vector2i(p.column, p.ring);
    geometry.beams=std::max(geometry.beams, p.ring+1);
  }
  return true;
}

// directions: per beam, the mean of the unit vectors of its points in the
// column frame. The sign of the rotation is the one where they are closer
// (larger norm of the sum). theta0=0 and origin=0: the fit settles them
void OusterCalib::_initialGuess(const std::vector<Point>& cloud) {
  geometry.theta0=0;
  geometry.origin.setZero();
  double best_score=-1;
  for (double s=-1; s<=1; s+=2) {
    geometry.sign=s;
    vector<Eigen::Vector3d> sums(geometry.beams, Eigen::Vector3d::Zero());
    for (size_t i=0; i<cloud.size(); ++i) {
      const Eigen::Vector2i& uv=_uv[i];
      if (uv.x()<0 || uv.y()<0)
        continue;
      Eigen::Vector3d p(cloud[i].x, cloud[i].y, cloud[i].z);
      double r=p.norm();
      if (r<=0)
        continue;
      double th=geometry.columnAngle(uv.x());
      const Eigen::Matrix3d R=Eigen::AngleAxisd(th, Eigen::Vector3d::UnitZ()).toRotationMatrix();
      const Eigen::Vector3d pp=R.transpose()*p;  // in the column frame
      sums[uv.y()]+=pp/r;
    }
    double score=0;
    for (const auto& v: sums)
      score+=v.norm();
    if (score>best_score) {
      best_score=score;
      geometry.directions.resize(geometry.beams);
      for (int b=0; b<geometry.beams; ++b)
        geometry.directions[b]=sums[b].normalized();
    }
    else
      geometry.sign=-s;
  }
}

// one Gauss-Newton step of e = (p' - origin) x d_row, p' = R_z(theta)^T p.
// Unknowns: g = (theta0, origin.x, origin.z), and per beam the rotation of
// d about y and z. The system is an arrowhead: the beams are marginalized
// with the Schur complement, solved for g, then back substituted.
// Returns the rms point to beam distance [m]
double OusterCalib::_fitStep(const std::vector<Point>& cloud) {
  using Matrix23d = Eigen::Matrix<double, 2, 3>;
  using Matrix32d = Eigen::Matrix<double, 3, 2>;
  static constexpr double huber=0.01;  // [m]
  Eigen::Matrix3d A=Eigen::Matrix3d::Zero();
  Eigen::Vector3d bg=Eigen::Vector3d::Zero();
  vector<Eigen::Matrix2d> D(geometry.beams, Eigen::Matrix2d::Zero());
  vector<Matrix23d> B(geometry.beams, Matrix23d::Zero());
  vector<Eigen::Vector2d> bd(geometry.beams, Eigen::Vector2d::Zero());
  const Eigen::Vector3d ex=Eigen::Vector3d::UnitX(), ey=Eigen::Vector3d::UnitY(), ez=Eigen::Vector3d::UnitZ();
  double chi2=0;
  int n=0;
  for (size_t i=0; i<cloud.size(); ++i) {
    const Eigen::Vector2i& uv=_uv[i];
    if (uv.x()<0 || uv.y()<0)
      continue;
    const Eigen::Vector3d p(cloud[i].x, cloud[i].y, cloud[i].z);
    if (p.norm()<_min_range)
      continue;
    const Eigen::Matrix3d R=Eigen::AngleAxisd(geometry.columnAngle(uv.x()), ez).toRotationMatrix();
    const Eigen::Vector3d pp=R.transpose()*p;
    const Eigen::Vector3d& d=geometry.directions[uv.y()];
    const Eigen::Vector3d a=pp-geometry.origin;
    const Eigen::Vector3d e=a.cross(d);
    const double en=e.norm();
    chi2+=en*en;
    ++n;
    const double w=en<huber ? 1. : huber/en;

    Eigen::Matrix3d Jg;
    Jg.col(0)=(-ez.cross(pp)).cross(d);  // theta0
    Jg.col(1)=d.cross(ex);               // origin.x
    Jg.col(2)=d.cross(ez);               // origin.z
    Matrix32d Jd;
    Jd.col(0)=a.cross(ey.cross(d));      // d rotated about y
    Jd.col(1)=a.cross(ez.cross(d));      // d rotated about z

    A+=w*Jg.transpose()*Jg;
    bg+=w*Jg.transpose()*e;
    const int b=uv.y();
    D[b]+=w*Jd.transpose()*Jd;
    B[b]+=w*Jd.transpose()*Jg;
    bd[b]+=w*Jd.transpose()*e;
  }
  if (!n)
    return 0;

  // marginalize the beams:  S dg = -bg + sum B^T D^-1 bd
  Eigen::Matrix3d S=A;
  Eigen::Vector3d s=-bg;
  vector<Eigen::Matrix2d> Dinv(geometry.beams, Eigen::Matrix2d::Zero());
  for (int b=0; b<geometry.beams; ++b) {
    if (D[b].determinant()<=0)
      continue;
    Dinv[b]=D[b].inverse();
    S-=B[b].transpose()*Dinv[b]*B[b];
    s+=B[b].transpose()*Dinv[b]*bd[b];
  }
  const Eigen::Vector3d dg=S.ldlt().solve(s);
  geometry.theta0+=dg(0);
  geometry.origin.x()+=dg(1);
  geometry.origin.z()+=dg(2);

  // back substitute the beams:  dd = D^-1 (-bd - B dg)
  for (int b=0; b<geometry.beams; ++b) {
    const Eigen::Vector2d dd=Dinv[b]*(-bd[b]-B[b]*dg);
    const Eigen::Matrix3d Ry=Eigen::AngleAxisd(dd(0), ey).toRotationMatrix();
    const Eigen::Matrix3d Rz=Eigen::AngleAxisd(dd(1), ez).toRotationMatrix();
    geometry.directions[b]=(Ry*Rz*geometry.directions[b]).normalized();
  }
  return sqrt(chi2/n);
}

bool OusterCalib::calibrate(const std::vector<Point>& cloud, int columns, double min_range) {
  static constexpr int max_iterations=50;
  static constexpr double tolerance=1e-9;  // [m] change of the rms between iterations
  _min_range=min_range;
  if (!_assignUV(cloud, columns))
    return false;
  _initialGuess(cloud);

  double prev_rms=-1;
  for (iterations=0; iterations<max_iterations; ++iterations) {
    const double step_rms=_fitStep(cloud);
    if (prev_rms>=0 && fabs(prev_rms-step_rms)<tolerance)
      break;
    prev_rms=step_rms;
  }

  // the residual does not see the sign of a direction: make them point outward,
  // and measure the final fit
  vector<double> along(geometry.beams, 0);
  rms=0;
  max_residual=0;
  int n=0;
  for (size_t i=0; i<cloud.size(); ++i) {
    const Eigen::Vector2i& uv=_uv[i];
    if (uv.x()<0 || uv.y()<0)
      continue;
    const Eigen::Vector3d p(cloud[i].x, cloud[i].y, cloud[i].z);
    if (p.norm()<_min_range)
      continue;
    const Eigen::Matrix3d R=Eigen::AngleAxisd(geometry.columnAngle(uv.x()), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Vector3d a=R.transpose()*p-geometry.origin;
    const Eigen::Vector3d& d=geometry.directions[uv.y()];
    along[uv.y()]+=a.dot(d);
    const double en=a.cross(d).norm();
    rms+=en*en;
    max_residual=std::max(max_residual, en);
    ++n;
  }
  for (int b=0; b<geometry.beams; ++b)
    if (along[b]<0)
      geometry.directions[b]=-geometry.directions[b];
  rms=n ? sqrt(rms/n) : 0;
  return true;
}

double OusterCalib::estimateRangeOffset(const std::vector<Point>& cloud, double min_concentration) {
  complex<double> sum=0;
  int n=0;
  for (size_t i=0; i<cloud.size(); ++i) {
    const Eigen::Vector2i& uv=_uv[i];
    if (uv.x()<0 || uv.y()<0)
      continue;
    const Eigen::Vector3d p(cloud[i].x, cloud[i].y, cloud[i].z);
    if (p.isZero(0))  // empty
      continue;
    const Eigen::Matrix3d R=Eigen::AngleAxisd(geometry.columnAngle(uv.x()), Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const double rho=(R.transpose()*p-geometry.origin).dot(geometry.directions[uv.y()])/geometry.range_quantum;
    sum+=polar(1., 2*M_PI*(rho-floor(rho)));
    ++n;
  }
  if (!n)
    return 0;
  const double concentration=abs(sum)/n;
  if (concentration>=min_concentration) {
    double offset=arg(sum)/(2*M_PI);
    if (offset<0)
      offset+=1;
    geometry.range_offset=offset;
  }
  return concentration;
}
