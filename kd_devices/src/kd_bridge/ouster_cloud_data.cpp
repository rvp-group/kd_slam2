#include "kd_bridge/ouster_cloud_data.h"
#include "kd_io/slam_messages.h"
#include "kd_io/tree_blob_.h"

using namespace srrg2_core;

namespace kd_io {
  template struct StdVectorBlob_<kd_devices::PointXYZTR>;
}

namespace srrg2_core{
  template struct BLOBReference<kd_io::StdVectorBlob_<kd_devices::PointXYZTR>>;
}

namespace kd_devices {
  using PointXYZTRVectorBlob=kd_io::StdVectorBlob_<PointXYZTR>;
  using PointXYZTRVectorBlobReference=kd_io::StdVectorBlobReference_<PointXYZTR>;

  void PointCloudXYZTOrganizedData::serialize(ObjectData& odata, IdContext& context) {
    auto hdr=new ObjectData;
    header.serialize(*hdr, context);
    odata.setField("header", hdr);
    odata.setInt("rows", rows);
    odata.setInt("columns", columns);
    PointXYZTRVectorBlobReference blob_ref;
    auto blob=new PointXYZTRVectorBlob(points);
    blob_ref.set(blob);
    auto blob_data=new ObjectData;
    blob_ref.serialize(*blob_data, context);
    odata.setField("points", blob_data);
  }

  void PointCloudXYZTOrganizedData::deserialize(ObjectData& odata, IdContext& context) {
    auto& hdr=odata.getField("header")->getObject();
    header.deserialize(hdr, context);
    rows=odata.getInt("rows");
    columns=odata.getInt("columns");
    ObjectData& blob_data=odata.getField("points")->getObject();
    PointXYZTRVectorBlobReference blob_ref;
    blob_ref.deserialize(blob_data, context);
    PointXYZTRVectorBlob* points_blob=blob_ref.get();
    if (points_blob)
      points=*points_blob;
  }

  void __attribute__((constructor)) registerOusterCloud() {
    using MessagePointCloudXYZTOrganized=Message_<PointCloudXYZTOrganizedData>;
    BOSS_REGISTER_BLOB(PointXYZTRVectorBlob);
    BOSS_REGISTER_CLASS(MessagePointCloudXYZTOrganized);
  }
}
