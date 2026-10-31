#include "pose_integrator_.h"
#include "kd_slam/utils/geometry_3d_impl_.h"
#include "kd_slam/utils/geometry_2d_impl_.h"

namespace kd_slam {
  namespace slam {

    template <int Dim_>
    void PoseIntegrator_<Dim_>::onOdometry(const OdometryData& odom) {
      IsometryType pose = IsometryType::Identity();
      static_assert(Dim==2 || Dim==3, "Dim==2 or 3 in pose integrator");

      Eigen::Isometry3d p;
      p.linear()      = odom.orientation.toRotationMatrix();
      p.translation() = odom.position;
      Eigen::Matrix<double, 6,6> tc=odom.twist_covariance;
      CovType twist_cov;
      
      if constexpr (Dim==2) {
        pose.translation()=p.translation().template head<2>();
        const double yaw=std::atan2(p.linear()(1,0), p.linear()(0,0));
        pose.linear()=Eigen::Rotation2Dd(yaw).toRotationMatrix();
        twist_cov.template block<2,2>(0,0)=tc.block<2,2>(0,0);
        twist_cov.template block<2,1>(0,2)=tc.block<2,1>(0,5);
        twist_cov.template block<1,2>(2,0)=tc.block<1,2>(5,0);
        twist_cov(2,2)=tc(5,5);
      } else {
        pose=p;
        twist_cov=tc;
      }

      const double t_curr = odom.header.stamp_ns * 1e-9;

      if (!_initialized) {
        _pose_at_reset = pose;
        _pose_prev     = pose;
        _pose_current  = pose;
        _t_prev        = t_curr;
        _sigma         = CovType::Identity() * sigma_nominal;
        _initialized   = true;
        return;
      }

      const double     dt   = t_curr - _t_prev;
      const IsometryType step = _pose_prev.inverse() * pose;
      const CovType   Ad   = G::adjoint(step.inverse());
      CovType noise = twist_cov * dt;
      if (twist_cov.isZero(0)) {
        // no covariance from the odometry: noise proportional to the motion
        const double d = step.translation().norm();
        double a;
        if constexpr (Dim==2)
          a = std::fabs(Eigen::Rotation2Dd(step.linear()).angle());
        else
          a = Eigen::AngleAxisd(step.linear()).angle();
        noise.setZero();
        for (int i=0; i<Dim; ++i)
          noise(i,i) = sigma_t * d;
        for (int i=Dim; i<noise.rows(); ++i)
          noise(i,i) = sigma_r * a;
      }
      _sigma = Ad * _sigma * Ad.transpose() + noise;

      _pose_prev    = pose;
      _pose_current = pose;
      _t_prev       = t_curr;
    }

    template <int Dim_>
    void PoseIntegrator_<Dim_>::onUpdate() {
      _pose_at_last_update = _pose_current;
    }

    template <int Dim_>
    typename PoseIntegrator_<Dim_>::IsometryType
    PoseIntegrator_<Dim_>::prediction() const {
      return _pose_at_last_update.inverse() * _pose_current;
    }

    template <int Dim_>
    typename PoseIntegrator_<Dim_>::IsometryType
    PoseIntegrator_<Dim_>::priorDelta() const {
      return _pose_at_reset.inverse() * _pose_current;
    }

    template <int Dim_>
    const typename PoseIntegrator_<Dim_>::CovType&
    PoseIntegrator_<Dim_>::predictionCovariance() const {
      return _sigma;
    }

    template <int Dim_>
    void PoseIntegrator_<Dim_>::onOriginReset() {
      _pose_at_reset       = _pose_current;
      _pose_at_last_update = _pose_current;
      _sigma               = CovType::Identity() * sigma_nominal;
    }

    template <int Dim_>
    void PoseIntegrator_<Dim_>::reset() {
      _initialized         = false;
      _pose_at_last_update = IsometryType::Identity();
      _sigma               = CovType::Identity() * sigma_nominal;
    }

    template struct PoseIntegrator_<2>;
    template struct PoseIntegrator_<3>;
  } // namespace slam
} // namespace kd_slam
