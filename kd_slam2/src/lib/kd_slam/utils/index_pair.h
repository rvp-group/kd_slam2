#pragma once
#include <unordered_set>
namespace kd_slam{
  
  struct IndexPair {
    int from_ref;
    int to_ref;
    bool operator==(const IndexPair& other) const {
      return from_ref==other.from_ref && to_ref==other.to_ref;
    }
    bool operator<(const IndexPair& other) const {
      return from_ref<other.from_ref ||
        (from_ref==other.from_ref && to_ref<other.to_ref);
    }
  };
  struct IndexPairHash {
    size_t operator()(const IndexPair& ip) const {
      return (((size_t)ip.from_ref) <<32 )|((size_t)ip.to_ref);
    }
  };
  using IndexPairSet = std::unordered_set<IndexPair, IndexPairHash>;
  
}
