#pragma once
#include "srrg_boss/blob.h"
#include "srrg_property/property_eigen.h"
#include "kd_slam/tree/tree_cpu_.h"
#include "kd_slam/tree/tree_blob_.h"
#include "slam_messages.h"

namespace kd_io {
  using namespace srrg2_core;
  using namespace kd_slam;

  template <typename ItemType_>
  struct StdVectorBlob_:
    public std::vector<ItemType_>,
    public BLOB
  {
    using ItemType = ItemType_;
    using StdVectorType=std::vector<ItemType_>;
    StdVectorBlob_() {}
    StdVectorBlob_(const std::vector<ItemType_>& src):
      StdVectorType(src){}
    bool read(std::istream& is) override {
      size_t new_size;
      is.read(reinterpret_cast<char*>(&new_size), sizeof(new_size));
      auto vec_ptr=static_cast<StdVectorType*>(this);
      vec_ptr->resize(new_size);
      size_t payload_size=sizeof(ItemType)*new_size;
      is.read(reinterpret_cast<char*>(vec_ptr->data()), payload_size);
      if (! is)
        return false;
      return true;
    }
    
    void write(std::ostream& os) const override {
      const auto vec_ptr=static_cast<const StdVectorType*>(this);
      size_t _size=vec_ptr->size();
      os.write(reinterpret_cast<const char*>(&_size),sizeof(_size));
      size_t payload_size=sizeof(ItemType)*_size;
      os.write(reinterpret_cast<const char*>(vec_ptr->data()),payload_size);
    }
    
    int serializedSize() const override {
      return sizeof(size_t) + sizeof(ItemType)*this->size();
    }

    const std::string& extension() override {
      static std::string ext("cld");
      return ext;
    }

  };

  // [cl/gg] er TreeBlob_ e' sceso in kd_slam/tree/tree_blob_.h (lo usa er Frame)
  using kd_slam::TreeBlob_;

  template <typename NodeType_>
  using TreeDataBlobReference_ =  BLOBReference<TreeBlob_<NodeType_>>;
  



  template <typename ItemType_>
  using StdVectorBlobReference_ =  BLOBReference<StdVectorBlob_<ItemType_>>;

}

