#include "kd_bridge/ouster_scan_data.h"
#include "kd_io/slam_messages.h"
#include <algorithm>

using namespace srrg2_core;

namespace srrg2_core{
  template class BLOBReference<kd_devices::OusterScanBlob>;
}

namespace kd_devices {

  static constexpr int num_scalars=7;  // theta0, sign, origin, range_quantum, range_offset

  bool OusterScanBlob::read(std::istream& is) {
    int32_t dims[2];
    is.read(reinterpret_cast<char*>(dims), sizeof(dims));
    if (!is || dims[0]<0 || dims[1]<0)
      return false;
    geometry.columns=scan.columns=dims[0];
    geometry.beams=scan.beams=dims[1];
    double scalars[num_scalars];
    is.read(reinterpret_cast<char*>(scalars), sizeof(scalars));
    geometry.theta0=scalars[0];
    geometry.sign=scalars[1];
    geometry.origin=Eigen::Vector3d(scalars[2], scalars[3], scalars[4]);
    geometry.range_quantum=scalars[5];
    geometry.range_offset=scalars[6];
    geometry.directions.resize(geometry.beams);
    for (auto& d: geometry.directions)
      is.read(reinterpret_cast<char*>(d.data()), 3*sizeof(double));
    scan.stamps.resize(scan.columns);
    scan.pixels.resize(scan.columns*scan.beams);
    is.read(reinterpret_cast<char*>(scan.stamps.data()), sizeof(int64_t)*scan.stamps.size());
    is.read(reinterpret_cast<char*>(scan.pixels.data()), sizeof(uint32_t)*scan.pixels.size());
    return bool(is);
  }

  void OusterScanBlob::write(std::ostream& os) const {
    const int32_t dims[2]={scan.columns, scan.beams};
    os.write(reinterpret_cast<const char*>(dims), sizeof(dims));
    const double scalars[num_scalars]={geometry.theta0, geometry.sign,
                                       geometry.origin.x(), geometry.origin.y(), geometry.origin.z(),
                                       geometry.range_quantum, geometry.range_offset};
    os.write(reinterpret_cast<const char*>(scalars), sizeof(scalars));
    for (const auto& d: geometry.directions)
      os.write(reinterpret_cast<const char*>(d.data()), 3*sizeof(double));
    os.write(reinterpret_cast<const char*>(scan.stamps.data()), sizeof(int64_t)*scan.stamps.size());
    os.write(reinterpret_cast<const char*>(scan.pixels.data()), sizeof(uint32_t)*scan.pixels.size());
  }

  int OusterScanBlob::serializedSize() const {
    return 2*sizeof(int32_t)
      +sizeof(double)*(num_scalars+3*scan.beams)
      +sizeof(int64_t)*scan.columns
      +sizeof(uint32_t)*scan.columns*scan.beams;
  }

  const std::string& OusterScanBlob::extension() {
    static std::string ext("osc");
    return ext;
  }

  void OusterScanData::serialize(ObjectData& odata, IdContext& context) {
    auto hdr=new ObjectData;
    header.serialize(*hdr, context);
    odata.setField("header", hdr);
    odata.setInt("columns", columns);
    odata.setInt("beams", beams);
    odata.setString("stream", stream);
    if (!scan)
      return;
    // the stream names the file: no slashes in a file name
    std::string name=stream;
    std::replace(name.begin(), name.end(), '/', '.');
    scan->setNameAttribute(name);
    scan->setIndex(index);
    auto blob_data=new ObjectData;
    scan->serialize(*blob_data, context);
    odata.setField("scan", blob_data);
  }

  void OusterScanData::deserialize(ObjectData& odata, IdContext& context) {
    auto& hdr=odata.getField("header")->getObject();
    header.deserialize(hdr, context);
    columns=odata.getInt("columns");
    beams=odata.getInt("beams");
    stream=odata.getString("stream");
    scan.reset();
    index=-1;
    ValueData* blob_field=odata.getField("scan");
    if (!blob_field)
      return;
    scan.reset(new OusterScanBlobReference);
    scan->deserialize(blob_field->getObject(), context);
    index=scan->index();
  }

  void __attribute__((constructor)) registerOusterScan() {
    using MessageOusterScan=Message_<OusterScanData>;
    BOSS_REGISTER_BLOB(OusterScanBlob);
    BOSS_REGISTER_CLASS(MessageOusterScan);
  }
}
