// [claudio/gg] l'arbero sui VPoint: solo dichiarazioni, l'istanza sta in vpoint_tree.cpp (compile time).
#pragma once
#include <vector>
#include <Eigen/Core>
#include "kd_slam/utils/geometry_3d_.h"
#include "kd_slam/tree/tree_defs.h"

namespace kd_mesh {
  using namespace kd_slam;

  // [claudio/gg] b) er punto e' er VPoint dello SLAM 3D (TreePoint3f == Tree_<d3::NodeType>): point, normal, rgba, support_size.
  //              er trait je dice solo che le coordinate so' vp.point. l'arbero permuta li VPoint stessi,
  //              quindi l'array dell'arbero e' er dato e l'indici der ventaglio so' posizioni ner vettore.
  using VPoint = TreePoint3f::VPoint;

  struct VPointTraits {
    using PointType  = VPoint;
    using VectorType = Eigen::Vector3f;
    using Scalar     = float;
    static constexpr int Dim = 3;
    using GeometryTraits = geometry::GeometryTraits_<Dim, Scalar>;
    static constexpr bool HasTimestamp = false;
    static inline const VectorType& coordinates(const PointType& p) { return p.point; }
    static inline VectorType& coordinates(PointType& p) { return p.point; }
    static inline const VectorType& normal(const PointType& p) { return p.normal; }
    static inline VectorType& normal(PointType& p) { return p.normal; }

    static inline uint32_t supportSize(const PointType& p) { return p.support_size; }
    static inline uint32_t& supportSize(PointType& p) { return p.support_size; }
};

  using VNode   = Node_<VPointTraits>;
  using VTree   = TreeCPU_<Tree_<VNode>>;
  using VPolicy = CountLeafPolicy_<VNode>;

} // namespace kd_mesh

// [claudio/gg] chi include nun se le rifa': stanno gia' in libkd_mesh
namespace kd_slam {
  extern template struct Node_<kd_mesh::VPointTraits>;
  extern template struct Tree_<kd_mesh::VNode>;
  extern template struct TreeCPU_<Tree_<kd_mesh::VNode>>;
  extern template struct LabelPolicyBase_<kd_mesh::VNode>;
  extern template struct CountLeafPolicy_<kd_mesh::VNode>;
  extern template kd_mesh::VTree::TreeCPU_<kd_mesh::VPolicy>(kd_mesh::VTree::PointsVectorType&, const kd_mesh::VPolicy&);
}
