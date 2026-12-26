// [claudio/gg] l'arbero sui VPoint, istanziato 'na vorta sola qua.
#include "kd_mesh/vpoint_tree.h"
#include "kd_slam/utils/geometry_3d_impl_.h"
#include "kd_slam/tree/tree_impl_.h"
#include "kd_slam/tree/tree_cpu_impl_.h"

namespace kd_slam {
  // [claudio/gg] la copia dell'arbero: pe' li VPoint solo CPU, la GPU qui nun ce serve
  template<>
  void Tree_copyTo<Tree_<kd_mesh::VNode>>(Tree_<kd_mesh::VNode>& dest, const Tree_<kd_mesh::VNode>& src) {
    Tree_copyTo_<Tree_<kd_mesh::VNode>>(dest, src);
  }

  template struct Node_<kd_mesh::VPointTraits>;
  template struct Tree_<kd_mesh::VNode>;
  template struct TreeCPU_<Tree_<kd_mesh::VNode>>;
  template struct LabelPolicyBase_<kd_mesh::VNode>;
  template struct CountLeafPolicy_<kd_mesh::VNode>;
  template kd_mesh::VTree::TreeCPU_<kd_mesh::VPolicy>(kd_mesh::VTree::PointsVectorType&, const kd_mesh::VPolicy&);
}
