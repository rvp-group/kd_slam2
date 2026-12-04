#include "kd_slam/utils/geometry_3d_impl_.h"
#include "kd_slam/tree/tree_defs.h"
#include "kd_slam/mop/mop_voxel_impl_.h"
#include "kd_slam/mop/mop_projective_impl_.h"

// mop lives in its own unit: touching it does not rebuild slam.cpp
namespace kd_slam {
  namespace mop {
    template struct MopBase_<kd_slam::NodePoint3f>;
    template struct MopVoxel_<kd_slam::NodePoint3f>;
    template struct MopProjective_<kd_slam::NodePoint3f>;
  }
}
