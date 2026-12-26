#pragma once
#include "srrg_boss/blob.h"
#include "tree_cpu_.h"

namespace kd_slam {

  // [cl/gg] er blob dell'albero, sceso da kd_io: lo usa er Frame pe' serializzasse da solo.
  // [cl/gg] scrive l'header der TreeCPU_ cosi' com'e' in memoria + i nodi. Niente punti, niente foglie (se ricarcolano).
  template <typename NodeType_>
  struct TreeBlob_:
    public srrg2_core::BLOB
  {
    using TreeBase = Tree_<NodeType_>;
    using TreeType = TreeCPU_< TreeBase >;
    TreeType tree;
    bool read(std::istream& is) override {
      tree._nodes_storage.clear();
      tree._leaves_indices_storage.clear();
      tree._points_ptr=0;
      tree._num_points=0;
      tree._num_leaves=0;
      char* begin = reinterpret_cast<char*>(&tree._points_ptr);
      char* end   = reinterpret_cast<char*>(&tree.root_mean) + sizeof(tree.root_mean);
      size_t header_size=end-begin;
      is.read(begin, header_size);
      size_t nodes_size=sizeof(NodeType_)*tree._num_nodes;
      tree._nodes_storage.resize(tree._num_nodes);
      is.read(reinterpret_cast<char*>(tree._nodes_storage.data()), nodes_size);
      tree._nodes_ptr=tree._nodes_storage.data();
      tree._points_ptr=0;
      tree._num_points=0;
      tree._num_leaves=0;
      tree._leaves_indices_ptr=0;
      tree._leaves_indices_storage.clear();
      if (! is)
        return false;
      return true;
    }

    void write(std::ostream& os) const override {
      const char* begin = reinterpret_cast<const char*>(&tree._points_ptr);           // first data member, after the vptr
      const char* end   = reinterpret_cast<const char*>(&tree.root_mean) + sizeof(tree.root_mean);
      size_t header_size=end-begin;
      os.write(begin, header_size);
      size_t nodes_size=sizeof(NodeType_)*tree._nodes_storage.size();
      os.write(reinterpret_cast<const char*>(tree._nodes_storage.data()), nodes_size);
    }

    int serializedSize() const override {
      return sizeof(TreeBase) + sizeof(NodeType_)*tree._nodes_storage.size();
    }
    const std::string& extension() override {
      static std::string ext("tree");
      return ext;
    }
  };

  template <typename NodeType_>
  using TreeBlobReference_ = srrg2_core::BLOBReference<TreeBlob_<NodeType_>>;

}
