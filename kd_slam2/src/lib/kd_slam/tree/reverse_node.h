#pragma once
#include <cstdint>
#include <vector>
#include "tree_.h"

namespace kd_slam {

  struct TreePath {
    uint64_t m_left=0;
    uint64_t m_right=0;
  };
  
  struct ReverseNode{
    uint64_t hid=0; // heap order of a node
    int parent_idx=-1;
    int level=0;
    size_t n_fringe=0;
  };

  struct PointInfo {
    int leaf_idx=-1;
    TreePath path;
  };
  
  template <typename Node_>
  struct ReverseTree_{
    using Node=Node_;
    using TreeBaseType=Tree_<Node_>;
    using Scalar=typename Node::Scalar;
    std::vector<ReverseNode> r_nodes;
    std::vector<TreePath> l_paths; // leaves_paths
    
    void init(const TreeBaseType& t, Scalar epsilon) {
      r_nodes.resize(t._num_nodes);
      if (!t.num_nodes) {
        r_nodes.clear();
        return;
      }

      auto fillReverse=[&](int idx, int parent_idx, uint64_t hid, int level) {
        const auto& n=t._nodes_ptr[idx];
        auto& rn=r_nodes[idx];
        rn.hid=hid;
        rn.parent_idx=parent_idx;
        rn.level=level;
        if (n->_idx_left!=-1)
          fillReverse(n->_idx_left, idx, hid<<1, level+1);
        if (n->_idx_right!=-1) 
          fillReverse(n->_idx_right, idx, hid<<1|1UL, level+1);
      };

      fillReverse(0, -1, 1);
      p_paths.clear();

      // no points
      if (! t._points_ptr || ! t._num_points)
        return;
      
      // no leaves
      if (! t._num_leaves || ! t._leaves_indices_ptr)
        return;

      // l_idx: in leaves_indices (double indirection)
      // query: point, must be in the leaves
      auto qualifyPoint=[&](int l_idx, size_t p_idx)  {
        const auto& query=t._points_ptr[p_idx];
        PointInfo pinfo;
        int leaf_node_idx=_leaves_indices_ptr[l_idx];
        int aux_idx=0;
        int level=0;
        auto& leaf_path=l_paths[l_idx];
        pinfo.leaf_idx=0;
        while (aux_idx!=-1){
          const auto& n=t._nodes_ptr[aux_idx];
          if (n.isLeaf()) {
            assert (aux_idx==leaf_node_idx && "bookkeeping!");
            pinfo.leaf_idx=l_idx;
            leaf_path.m_left|=pinfo.m_left;
            leaf_path.m_right|=pinfo.m_right;
            break;
          }
          Scalar d= n._direction.dot(PointTraits::coordinates(query)-n._mean);
          uint64_t mark=0;
          if (fabs(d)<epislon) {
            mark=1<<level;
            ++r_nodes[aux_idx].n_fringe;
          }
          if (d>0) {
            aux_idx=n._idx_left;
            pinfo.m_left|=mark;
          } else {
            aux_idx=n._idx_right;
            pinfo.m_right|=mark;
          }
          ++level;
        }
      };

      l_paths.resize(t._num_leaves);
      for (size_t l_idx=0; l_idx<n._num_leaves; ++l_idx) {
        auto leaf_idx = t._leaves_indices_ptr[l_idx];
        const auto& l = t._nodes_ptr[leaf_idx];
        for (size_t p_idx=l._idx_start; p_idx<l._idx_end; ++p) {
          qualifyPoint(l_idx, r._points_ptr[p_idx]);
        }
      }
    }
  };

}
