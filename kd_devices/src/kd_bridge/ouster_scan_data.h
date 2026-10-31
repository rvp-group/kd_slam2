#pragma once
#include <cstdint>
#include <memory>
#include <string>
#include "srrg_boss/blob.h"
#include "kd_io/slam_message_data.h"
#include "ouster/ouster_squeezer.h"

namespace kd_devices {
  // a squeezed scan as one self contained record of an indexed file:
  //   columns, beams                                       int32 x 2
  //   theta0, sign, origin, range_quantum, range_offset    double x 7
  //   directions                                           double x 3*beams
  //   stamps                                               int64 x columns
  //   pixels                                               uint32 x columns*beams
  // The record sizes itself on read
  struct OusterScanBlob: public srrg2_core::BLOB {
    OusterGeometry geometry;
    OusterScan scan;
    bool read(std::istream& is) override;
    void write(std::ostream& os) const override;
    int serializedSize() const override;
    const std::string& extension() override;
  };

  using OusterScanBlobReference=srrg2_core::BLOBReference<OusterScanBlob>;

  // the metadata is plain, the scan is loaded on scan->get()
  struct OusterScanData {
    RosHeader   header;
    int32_t     columns = 0;
    int32_t     beams   = 0;
    int32_t     index   = -1;   // record in the indexed file
    std::string stream;         // names the indexed file, e.g. the topic
    std::shared_ptr<OusterScanBlobReference> scan;
    void serialize(srrg2_core::ObjectData&, srrg2_core::IdContext& );
    void deserialize(srrg2_core::ObjectData&, srrg2_core::IdContext&);
  };
}
