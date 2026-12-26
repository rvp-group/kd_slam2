#pragma once
#include <map>
#include <memory>
#include <string>
#include "kd_slam/tree/tree_.h"
#include "kd_slam/tree/tree_convert_.h"
#include "kd_slam/tree/tree_cpu_.h"
#include "kd_io/slam_message_data.h"
#include "kd_slam/mop/voxel_.h"

namespace kd_slam {
  namespace frame {
    // [claudio/gg] la robba che arriva dar sensore: albero, punti, imu, odometrie, tf.
    // [claudio/gg] er Frame se la porta appresso, la coda la passa, er loader la sforna.
    // [claudio/gg] prima stava ammucchiata in FrameTree_, che e' morto: mo' er Frame se tiene er payload.
    template <typename Node_>
    struct FramePayload_ {
      using NodeType     = Node_;
      using TreeBaseType = Tree_<NodeType>;
      using IsometryType = typename NodeType::IsometryType;
      using PointTraits  = typename NodeType::Traits;
      using PointType    = typename NodeType::PointType;
      using VectorType   = typename NodeType::VectorType;
      using Voxel        = kd_slam::Voxel_<PointTraits>;
      using Ptr          = std::shared_ptr<FramePayload_<NodeType>>;
      using UniquePtr    = std::unique_ptr<FramePayload_<NodeType>>;

      double   ts = 0;          // [claudio/gg] header.stamp_ns*1e-9, NON e' stamp_ns (quello e' er log stamp)
      std::shared_ptr<TreeBaseType> tree;
      std::string topic;
      uint64_t bag_offset = 0;
      uint64_t stamp_ns   = 0;
      std::map<double, ImuData>      imus;
      std::map<double, OdometryData> odometries;
      IsometryType T_base_lidar = IsometryType::Identity();
      IsometryType T_base_imu   = IsometryType::Identity();
      std::shared_ptr<std::vector<PointType>>  points;
      std::shared_ptr<std::vector<VectorType>> normals;
      std::shared_ptr<std::vector<Voxel>>      voxels;

      bool isGPU() const {
        return tree? tree->isGPU() : false;
      }

      // [claudio/gg] copia er payload e sposta l'albero dove serve (cpu/gpu).
      // [claudio/gg] i shared_ptr de punti/normali/voxel restano condivisi, come prima.
      static UniquePtr toCompute(const FramePayload_<NodeType>& src, bool to_gpu) {
        UniquePtr ret(new FramePayload_<NodeType>(src));
        ret->tree = Tree_toCompute(ret->tree, to_gpu);  // [cl/gg] Tree_toCompute vole er ref non-const, je damo la copia nostra
        return ret;
      }
    };

    template <typename Node_>
    using FramePayloadPtr_ = std::shared_ptr<FramePayload_<Node_>>;
  }
}
