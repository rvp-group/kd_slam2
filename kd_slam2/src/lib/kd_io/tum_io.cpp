#include "tum_io.h"

#include <cmath>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <stdexcept>

namespace kd_slam {
  using namespace Eigen;

  void TumTraj::read(const std::string& filename, double time_offset) {
    std::ifstream file(filename);
    if (!file)
      throw std::runtime_error("Cannot open poses file: " + filename);

    poses.clear();
    std::string line;
    while (std::getline(file, line)) {
      if (line.empty() || line[0] == '#')
        continue;
      std::istringstream ss(line);
      double ts, tx, ty, tz, qx, qy, qz, qw;
      if (!(ss >> ts >> tx >> ty >> tz >> qx >> qy >> qz >> qw))
        throw std::runtime_error("Malformed pose line: " + line);
      Quaternionf q(qw, qx, qy, qz);
      q.normalize();
      Isometry3f pose = Isometry3f::Identity();
      pose.linear()      = q.toRotationMatrix();
      pose.translation() = Vector3f(tx, ty, tz);
      poses[ts+time_offset] = pose;
    }
  }

  static Isometry3f interpolatePose(const Isometry3f& a, Isometry3f delta, float alpha) {
    const float int_epsilon=1e-4;
    AngleAxisf aa(delta.linear());
    if (fabs(aa.angle())>int_epsilon) {
      delta.linear()=AngleAxisf(aa.angle()*alpha, aa.axis()).toRotationMatrix();
    } else {
      delta.linear().setIdentity();
    }
    delta.translation()*=alpha;
    return a*delta;
  }

  TumTraj::Sample TumTraj::interpolate(double ts, double gap_max, double dt_min) const {
    Sample s;
    // er deltino: si ts sta spiccicato su 'na posa volemo l'intervallo doppo, no quello prima
    auto ub=poses.lower_bound(ts+1e-3);
    if (ub==poses.end() || ub==poses.begin())
      return s;
    auto lb=std::prev(ub);
    const double dt=ub->first-lb->first;
    if (dt>gap_max)
      return s;
    s.ok=true;
    s.pose=lb->second;
    if (dt<=dt_min)
      return s;
    s.dt=dt;
    s.delta=lb->second.inverse()*ub->second;
    s.pose=interpolatePose(lb->second, s.delta, (ts-lb->first)/dt);
    return s;
  }

  void TumTraj::writePose(std::ostream& os, double ts, const Isometry3f& T) {
    const Quaternionf q(T.linear());
    const auto& t = T.translation();
    os << std::fixed << std::setprecision(9) << ts << " "
       << std::setprecision(4)
       << t.x() << " " << t.y() << " " << t.z() << " "
       << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << "\n";
  }

}
