#pragma once
#include <map>
#include <memory>
#include <random>
#include <string>
#include <vector>
#include "srrg_config/property_configurable.h"
#include "kd_io/message_reader.h"
#include "kd_io/slam_message_data.h"
#include "ouster/ouster_squeezer.h"
#include "kd_bridge/ouster_scan_data.h"

namespace kd_devices {
  // wraps a reader and squeezes or unsqueezes its ouster clouds, the other
  // messages pass through.
  // squeeze: raw organized clouds (PointCloud2Data) -> OusterScanData. The
  //   geometry is calibrated on the first good cloud (min_columns) of each
  //   topic, and baked in every scan. All the data before the first good
  //   cloud is skipped, and so are the clouds of a topic before its own.
  //   Sets raw_clouds on the inner reader if it has it.
  // unsqueeze: OusterScanData -> PointCloudXYZTOrganizedData, or
  //   PointCloudXYZTData if to_kd. Optionally adds gaussian range noise
  //   (noise_sigma) along the ray of each non empty point, for testing
  struct SqueezerMessageReader: public MessageReader {
    PARAM(srrg2_core::PropertyConfigurable_<MessageReader>, reader, "the inner reader", nullptr, nullptr);
    PARAM(srrg2_core::PropertyBool, squeeze, "true: squeeze, false: unsqueeze", true, nullptr);
    PARAM(srrg2_core::PropertyBool, to_kd, "unsqueeze to PointCloudXYZTData, for kd", false, nullptr);
    PARAM(srrg2_core::PropertyBool, verbose, "squeeze: also report the no return points of each scan", false, nullptr);
    PARAM(srrg2_core::PropertyFloat, min_columns, "squeeze: fraction of non empty columns of the cloud to calibrate on", 0.95, nullptr);
    PARAM(srrg2_core::PropertyFloat, noise_sigma, "unsqueeze: gaussian range noise along the ray [m], 0 = off", 0, nullptr);
    PARAM(srrg2_core::PropertyInt, noise_seed, "unsqueeze: seed of the range noise", 42, nullptr);

    void open() override;
    bool isGood() const override;
    bool isOpen() const override;
    std::shared_ptr<MessageBase> readOne() override;
    std::shared_ptr<MessageBase> readOne(const std::string& topic,
                                         uint64_t offset,
                                         uint64_t stamp_ns,
                                         uint64_t stamp_tol_ns=1000) override;
    void close() override;

  protected:
    std::shared_ptr<MessageBase> _squeeze(const Message_<PointCloud2Data>& msg);
    std::shared_ptr<MessageBase> _unsqueeze(const Message_<OusterScanData>& msg);

    // per topic, while squeezing
    struct Stream {
      OusterGeometry geometry;
      std::unique_ptr<OusterSqueezer> squeezer;
      int index=0;
    };
    std::map<std::string, Stream> _streams;
    bool _started=false;  // a first good cloud was seen
    std::mt19937 _rng;    // range noise, seeded on open
  };
}
