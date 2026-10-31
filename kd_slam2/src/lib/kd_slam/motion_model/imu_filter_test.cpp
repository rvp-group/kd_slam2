#include <Eigen/Core>
#include <Eigen/Dense>
#include <sstream>
#include <list>
#include <memory>
#include <iostream>
#include <fstream>
#include <iomanip>
#include "imu_log.h"
#include "imu_filter.h"
using namespace std;
using namespace kd_slam::slam;

int main(int argc, char**argv) {
  if (argc<2) {
    cerr<< "usage: gyro_filter <gyro_log>" << endl;
    return -1;
  }
  ifstream is(argv[1]);
  auto l=readLog(is);
  cerr << "read :" << l.size() << " records \n";
  cerr << "running filter" << endl;
  IMUFilter f;
  // optional overrides: bias_gyro bias_acc dX_rot dX_trans (variances)
  if (argc>=6) {
    f.sigma_bias.block<3,3>(0,0)=Eigen::Matrix3f::Identity()*atof(argv[2]);
    f.sigma_bias.block<3,3>(3,3)=Eigen::Matrix3f::Identity()*atof(argv[3]);
    f.sigma_dX.block<3,3>(0,0)=Eigen::Matrix3f::Identity()*atof(argv[4]);
    f.sigma_dX.block<3,3>(3,3)=Eigen::Matrix3f::Identity()*atof(argv[5]);
  }
  for (auto& r:l) {
    auto p_imu=std::dynamic_pointer_cast<RecordImu>(r);
    if (p_imu) {
      f.predict(p_imu->ts, p_imu->gyro, p_imu->acc);
    }
    auto p_update=std::dynamic_pointer_cast<RecordUpdate>(r);
    if (p_update) {
      cout << std::fixed << std::setprecision(9) << p_update->ts //1
           << " " << p_update->delta_log.transpose() << " "      //2:7
           << " " << f.predDelta().transpose();                  //8:13
      f.update(p_update->ts, p_update->delta_log);               
      cout << " " << f.updatedDelta().transpose()                //14:19
           << " " << f.sigma_x.block<3,3>(9 ,9 ).determinant()   //20
           << " " << f.sigma_x.block<3,3>(12,12).determinant()   //21
           << " " << f.X.p.transpose()                           //22:24
           << " " << f.X.R.row(0)                                //25:27
           << " " << f.X.R.row(1)                                //28:30
           << " " << f.X.R.row(2)                                //31:33
           << " " << f.X.v.transpose()                           //34:36
           << " " << f.X.bg.transpose()                          //37:39
           << " " << f.X.ba.transpose()                          //40:42
           << " " << f.tiltSigma()                               //43
           << " " << sqrt(f.sigma_x.block<3,3>(9 ,9 ).trace()/3) //44 bg sigma
           << " " << sqrt(f.sigma_x.block<3,3>(12,12).trace()/3) //45 ba sigma
           << " " << f.status << endl;                           //46
      
    }
  }
}
