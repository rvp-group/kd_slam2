#pragma once
#include "zero_vel_motion_model_.h"
#include "gyro_filter.h"
#include "imu_filter.h"

namespace kd_slam{
  namespace slam {

    template <typename TrackerType_>
    struct HybridCVGyroMotionModel_: public ZeroVelMotionModel_<TrackerType_> {
      using Base             = ZeroVelMotionModel_<TrackerType_>;
      using typename Base::TrackerType;
      using typename Base::IsometryType;
      using typename Base::PoseHessianType;
      using typename Base::Frame;
      using typename Base::Scalar;
      using typename Base::VelocityVectorType;
      using Base::_frame_duration;
      using Base::_last_ts;
      
      using Base::Dim;
      GyroFilter gyro_filter;
      IMUFilter imu_filter;
      
      PARAM(srrg2_core::PropertyFloat, motion_model_alpha, "low pass filter for the linear_velocity",  0.9f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, cov_gyro_x, "gyro cov on x",  0.00274f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, cov_gyro_y, "gyro cov on y",  0.00777f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, cov_gyro_z, "gyro cov on z",  0.000293f, &_params_changed);
      PARAM(srrg2_core::PropertyFloat, alpha_gyro_x, "gyro alpha on x",  0.5,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, alpha_gyro_y, "gyro alpha on y",  0.5,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, alpha_gyro_z, "gyro alpha on z",  0.05, &_params_changed);

      // imu filter, variances are per imu sample
      PARAM(srrg2_core::PropertyFloat, imu_sigma_gyro,            "imu gyro noise variance",                       1e-3f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_sigma_gyro_saturation, "imu gyro noise variance when saturated",        1e-2f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_gyro_max_deg,          "imu gyro saturation threshold [deg/s]",         250.f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_sigma_acc,             "imu accel noise variance",                      1e-2f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_sigma_bias_gyro,       "imu gyro bias random walk variance",            1e-10f, &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_sigma_bias_acc,        "imu accel bias random walk variance",           1e-8f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_sigma_dx_rot,          "imu update: variance of the scan rotation",     1e-3f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_sigma_dx_trans,        "imu update: variance of the scan translation",  1e-2f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_v_still_max,           "zero velocity update below this speed [m/s]",   0.5f,   &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_w_still_max,           "zero velocity update below this rate [rad/s]",  0.1f,   &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_acc_init_window,       "accel averaging window for the init [s]",       0.3f,   &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_init_window,           "min init time before tracking [s]",             5.f,    &_params_changed);
      PARAM(srrg2_core::PropertyFloat, imu_sigma_tilt_tracking,   "tilt stddev to enter tracking [deg]",           1.5f,   &_params_changed);
      PARAM(srrg2_core::PropertyFloat, gravity_info,              "information of the emitted gravity prior",      100.f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, gravity_mag_error,         "if g-a > this, the gravity is ignored",         .3f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, gravity_omega_max_deg,     "if omega>this, the gravity is ignored",         5.f,  &_params_changed);
      PARAM(srrg2_core::PropertyFloat, gravity_good_time,         "gravity should be good at least this period to be emitted",         2.f,  &_params_changed);

      
      IsometryType prediction()  override  {
        handleParams();
        auto result=gyro_filter.getPrediction();
        if (! result.first) {
          return TrackerType::GeometryTraits::expmap(_T_delta_log);
        }
        auto v=_T_delta_log;
        auto dr_prev=_T_delta_log.template tail<3>();
        Eigen::Vector3f dr=_T_base_imu.linear()*result.second*_frame_duration;
        dr=_alpha_r*dr_prev+(Eigen::Matrix3f::Identity()-_alpha_r)*dr;
        v.template tail<3>()=dr;
        return TrackerType::GeometryTraits::expmap(v);
      };

      void doPredict(const Frame& frame) override {
        handleParams();
        Base::doPredict(frame);
        _T_base_imu=frame.T_base_imu;
        for (const auto& [ts,imu_entry]: frame.imus) {
          gyro_filter.predict(ts,imu_entry.angular_velocity.template cast<Scalar>());
          imu_filter.predict(ts,
                             imu_entry.angular_velocity.template cast<Scalar>(),
                             imu_entry.linear_acceleration.template cast<Scalar>());

        }
      }

      // called by the owner each time a scan is integrated
      // the delta is the motion of floating (before - now). just 1 scan
      void doUpdate(const IsometryType& delta,
                            const PoseHessianType& sigma=PoseHessianType::Zero()) override {
        handleParams();
        Base::doUpdate(delta, sigma);
        float alpha=param_motion_model_alpha.constValue();
        VelocityVectorType dv=TrackerType::GeometryTraits::logmap(delta);
        // the filters live in the imu frame
        VelocityVectorType dv_imu=TrackerType::GeometryTraits::logmap(_T_base_imu.inverse()*delta*_T_base_imu);
        auto amean=imu_filter.aMean();
        auto wmean=imu_filter.wMean();
        imu_filter.update(_last_ts, dv_imu);
        bool ok=gyro_filter.update(_last_ts, dv_imu);
        if (! ok) { 
          _T_delta_log=alpha*_T_delta_log+(1.-alpha)*dv;
        } else {
          auto dr_prev=_T_delta_log.template tail<3>().eval();
          _T_delta_log=alpha*_T_delta_log+(1.-alpha)*dv;
          Eigen::Vector3f dr=_T_base_imu.linear()*gyro_filter.estimate*_frame_duration;
          dr=_alpha_r*dr_prev+(Eigen::Matrix3f::Identity()-_alpha_r)*dr;
          _T_delta_log.template tail<3>()=dr;
        }
        bool gravity_good_now=
          imu_filter.status==IMUFilter::Tracking
          && fabs(amean.norm()-imu_filter.g.norm())<param_gravity_mag_error.constValue()
          && wmean.norm()<(param_gravity_omega_max_deg.constValue()*M_PI/180.);
        if (gravity_good_now) {
          _gravity_good = (_last_ts-_gravity_last_bad_ts) > param_gravity_good_time.constValue();
        } else {
          _gravity_last_bad_ts=_last_ts;
          _gravity_good=false;
        }
        if (_gravity_good) {
          _gravity=_T_base_imu.linear()*imu_filter.X.R.row(2).transpose();
          _gravity_info=Eigen::Matrix3f::Identity()*param_gravity_info.constValue();
        } else {
          _gravity.setZero();
          _gravity_info.setZero();
        }
      }

      void reset() override {
        _last_ts=-1;
        _gravity_last_bad_ts=-1;
        _T_delta_log.setZero();
        _frame_duration=0;
        gyro_filter.reset();
        imu_filter.reset(true);
      }

      VelocityVectorType velocityLog() const override { return _T_delta_log; }
      bool hasGravity() const override {return _gravity_good;}
      Eigen::Vector3f gravity() const override { return _gravity;}
      Eigen::Matrix3f gravityInfo() const override { return _gravity_info;}

    protected:
      void handleParams(){
        if (!_params_changed)
          return;
        gyro_filter.sigma_meas(0,0)=param_cov_gyro_x.constValue();
        gyro_filter.sigma_meas(1,1)=param_cov_gyro_y.constValue();
        gyro_filter.sigma_meas(2,2)=param_cov_gyro_z.constValue();
        _alpha_r.setIdentity();
        _alpha_r(0,0)=param_alpha_gyro_x.constValue();
        _alpha_r(1,1)=param_alpha_gyro_y.constValue();
        _alpha_r(2,2)=param_alpha_gyro_z.constValue();

        // sigma_ga gyro block is rewritten from these at each predict
        imu_filter.sigma_gyro_nominal=Eigen::Matrix3f::Identity()*param_imu_sigma_gyro.constValue();
        imu_filter.sigma_gyro_saturation=Eigen::Matrix3f::Identity()*param_imu_sigma_gyro_saturation.constValue();
        imu_filter.sigma_ga.block<3,3>(0,0)=imu_filter.sigma_gyro_nominal;
        imu_filter.sigma_ga.block<3,3>(3,3)=Eigen::Matrix3f::Identity()*param_imu_sigma_acc.constValue();
        imu_filter.gyro_max_rad=param_imu_gyro_max_deg.constValue()/180.f*M_PI;
        imu_filter.sigma_bias.block<3,3>(0,0)=Eigen::Matrix3f::Identity()*param_imu_sigma_bias_gyro.constValue();
        imu_filter.sigma_bias.block<3,3>(3,3)=Eigen::Matrix3f::Identity()*param_imu_sigma_bias_acc.constValue();
        imu_filter.sigma_dX.block<3,3>(0,0)=Eigen::Matrix3f::Identity()*param_imu_sigma_dx_rot.constValue();
        imu_filter.sigma_dX.block<3,3>(3,3)=Eigen::Matrix3f::Identity()*param_imu_sigma_dx_trans.constValue();
        imu_filter.v_still_max=param_imu_v_still_max.constValue();
        imu_filter.w_still_max=param_imu_w_still_max.constValue();
        imu_filter.acc_init_window=param_imu_acc_init_window.constValue();
        imu_filter.init_window=param_imu_init_window.constValue();
        imu_filter.sigma_tilt_tracking=param_imu_sigma_tilt_tracking.constValue()/180.f*M_PI;
        _params_changed=false;
      }
      VelocityVectorType _T_delta_log=VelocityVectorType::Zero();
      bool _params_changed=true;
      Eigen::Matrix3f _alpha_r;
      bool _gravity_good=false;
      Eigen::Vector3f _gravity;
      Eigen::Matrix3f _gravity_info;
      double _gravity_last_bad_ts = -1;
      IsometryType _T_base_imu=IsometryType::Identity();

    };
  }
}
