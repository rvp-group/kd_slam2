#include "kd_bridge/squeezer_message_reader.h"
#include "kd_io/slam_message_data.h"
#include "ouster/ouster_calib.h"
#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <stdexcept>

using namespace std;
using namespace srrg2_core;

namespace kd_devices {

  static const PointField2Data* findField(const PointCloud2Data& pc, const char* name) {
    for (const auto& f: pc.fields)
      if (f.name==name)
        return &f;
    return nullptr;
  }

  // the value of a field, as double (exact for integers up to 2^53)
  static double readField(const uint8_t* p, const PointField2Data& f) {
    p+=f.offset;
    switch (f.datatype) {
    case PointField2Data::Int8:    { int8_t v;   memcpy(&v, p, 1); return v; }
    case PointField2Data::UInt8:   { uint8_t v;  memcpy(&v, p, 1); return v; }
    case PointField2Data::Int16:   { int16_t v;  memcpy(&v, p, 2); return v; }
    case PointField2Data::UInt16:  { uint16_t v; memcpy(&v, p, 2); return v; }
    case PointField2Data::Int32:   { int32_t v;  memcpy(&v, p, 4); return v; }
    case PointField2Data::UInt32:  { uint32_t v; memcpy(&v, p, 4); return v; }
    case PointField2Data::Float32: { float v;    memcpy(&v, p, 4); return v; }
    case PointField2Data::Float64: { double v;   memcpy(&v, p, 8); return v; }
    }
    throw std::runtime_error("SqueezerMessageReader: unknown field type");
  }

  // organized cloud -> raw points: row and column are the position.
  // t: absolute [ns], the field is ns if integer, s if float.
  // Non finite points become empty (zero)
  static bool toRaw(const PointCloud2Data& pc, vector<OusterRawPoint>& cloud) {
    const PointField2Data* fx=findField(pc, "x");
    const PointField2Data* fy=findField(pc, "y");
    const PointField2Data* fz=findField(pc, "z");
    const PointField2Data* ft=findField(pc, "t");
    if (!ft) ft=findField(pc, "time");
    if (!ft) ft=findField(pc, "timestamp");
    const PointField2Data* fr=findField(pc, "reflectivity");
    if (!fx || !fy || !fz || pc.height<2 || pc.data.size()<(size_t)pc.height*pc.row_step)
      return false;
    const bool t_float=ft && (ft->datatype==PointField2Data::Float32 || ft->datatype==PointField2Data::Float64);
    const int64_t stamp=pc.header.stamp_ns;
    cloud.assign((size_t)pc.height*pc.width, OusterRawPoint());
    for (uint32_t r=0; r<pc.height; ++r) {
      for (uint32_t c=0; c<pc.width; ++c) {
        const uint8_t* p=pc.data.data()+(size_t)r*pc.row_step+(size_t)c*pc.point_step;
        OusterRawPoint& rp=cloud[(size_t)r*pc.width+c];
        rp.ring=r;
        rp.column=c;
        rp.t=stamp;
        if (ft) {
          const double t=readField(p, *ft);
          rp.t+=t_float ? llround(t*1e9) : (int64_t)t;
        }
        const float x=readField(p, *fx), y=readField(p, *fy), z=readField(p, *fz);
        if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
          continue;
        rp.x=x;
        rp.y=y;
        rp.z=z;
        if (fr)
          rp.other=(OusterRawPoint::Other)std::min(readField(p, *fr), 255.);
      }
    }
    return true;
  }

  void SqueezerMessageReader::open() {
    auto inner=param_reader.constValue();
    if (!inner)
      throw std::runtime_error("SqueezerMessageReader ["+name()+"]: no reader");
    // what is set on us goes to the inner reader
    if (!param_bag_path.constValue().empty())
      inner->param_bag_path.setValue(param_bag_path.constValue());
    if (!param_topics.constValue().empty())
      inner->param_topics.setValue(param_topics.constValue());
    if (param_squeeze.constValue()) {
      auto raw=inner->property<PropertyBool>("raw_clouds");
      if (raw)
        raw->setValue(true);
    }
    _streams.clear();
    _started=false;
    _rng.seed(param_noise_seed.constValue());
    inner->open();
  }

  bool SqueezerMessageReader::isGood() const {
    auto inner=param_reader.constValue();
    return inner && inner->isGood();
  }

  bool SqueezerMessageReader::isOpen() const {
    auto inner=param_reader.constValue();
    return inner && inner->isOpen();
  }

  void SqueezerMessageReader::close() {
    auto inner=param_reader.constValue();
    if (inner)
      inner->close();
  }

  std::shared_ptr<MessageBase> SqueezerMessageReader::readOne() {
    auto inner=param_reader.constValue();
    if (!inner)
      return nullptr;
    std::shared_ptr<MessageBase> m;
    while ((m=inner->readOne())) {
      std::shared_ptr<MessageBase> out;
      if (param_squeeze.constValue()) {
        auto pc=std::dynamic_pointer_cast<Message_<PointCloud2Data> >(m);
        if (!pc) {
          if (!_started)
            continue;
          return m;
        }
        out=_squeeze(*pc);
      } else {
        auto sc=std::dynamic_pointer_cast<Message_<OusterScanData> >(m);
        if (!sc)
          return m;
        out=_unsqueeze(*sc);
        sc->scan->set(0); // free the scan
      }
      if (out)
        return out;
    }
    return nullptr;
  }

  std::shared_ptr<MessageBase> SqueezerMessageReader::readOne(const std::string& topic,
                                                              uint64_t offset,
                                                              uint64_t stamp_ns,
                                                              uint64_t stamp_tol_ns) {
    throw std::runtime_error("SqueezerMessageReader: no readOne by topic");
    return nullptr;
  }

  std::shared_ptr<MessageBase> SqueezerMessageReader::_squeeze(const Message_<PointCloud2Data>& msg) {
    vector<OusterRawPoint> cloud;
    if (!toRaw(msg, cloud)) {
      cerr << "[SqueezerMessageReader] " << msg.topic << ": not an organized cloud, skipped" << endl;
      return nullptr;
    }
    Stream& s=_streams[msg.topic];
    if (!s.squeezer) {
      // calibrate on a good cloud: enough non empty columns
      vector<bool> full(msg.width, false);
      for (const auto& p: cloud)
        if (p.x!=0 || p.y!=0 || p.z!=0)
          full[p.column]=true;
      const double fraction=double(std::count(full.begin(), full.end(), true))/msg.width;
      if (fraction<param_min_columns.constValue()) {
        cerr << "[SqueezerMessageReader] " << msg.topic << ": " << fraction
             << " of the columns, waiting for a good cloud, skipped" << endl;
        return nullptr;
      }
      OusterCalib calib;
      if (!calib.calibrate(cloud, msg.width)) {
        cerr << "[SqueezerMessageReader] " << msg.topic << ": calibration failed, cloud skipped" << endl;
        return nullptr;
      }
      _started=true;
      const double concentration=calib.estimateRangeOffset(cloud);
      cerr << "[SqueezerMessageReader] " << msg.topic << ": calibrated"
           << " columns: " << calib.geometry.columns
           << " beams: " << calib.geometry.beams
           << " rms: " << calib.rms
           << " max: " << calib.max_residual
           << " iterations: " << calib.iterations
           << " range offset: " << calib.geometry.range_offset
           << " concentration: " << concentration << endl;
      s.geometry=calib.geometry;
      s.squeezer.reset(new OusterSqueezer(s.geometry));
    }

    auto blob=new OusterScanBlob;
    blob->geometry=s.geometry;
    const bool ok=s.squeezer->squeeze(cloud, blob->scan);
    if (!ok || s.squeezer->out_of_model || s.squeezer->out_of_range)
      cerr << "[SqueezerMessageReader] " << msg.topic << " scan " << s.index
           << (ok ? "" : ": squeeze failed")
           << " out of model: " << s.squeezer->out_of_model
           << " out of range: " << s.squeezer->out_of_range
           << " max residual: " << s.squeezer->max_residual << endl;
    if (param_verbose.constValue() && s.squeezer->no_return)
      cerr << "[SqueezerMessageReader] " << msg.topic << " scan " << s.index
           << " no return: " << s.squeezer->no_return << endl;

    auto out=std::make_shared<Message_<OusterScanData> >();
    out->topic=msg.topic;
    out->log_stamp_ns=msg.log_stamp_ns;
    out->header=msg.header;
    out->columns=blob->scan.columns;
    out->beams=blob->scan.beams;
    out->stream=msg.topic;
    out->index=s.index++;
    out->scan.reset(new OusterScanBlobReference);
    out->scan->set(blob);
    return out;
  }

  std::shared_ptr<MessageBase> SqueezerMessageReader::_unsqueeze(const Message_<OusterScanData>& msg) {
    const OusterScanBlob* blob=msg.scan ? msg.scan->get() : nullptr;
    if (!blob) {
      cerr << "[SqueezerMessageReader] " << msg.topic << " scan " << msg.index << ": cannot load, skipped" << endl;
      return nullptr;
    }
    OusterSqueezer squeezer(blob->geometry);
    vector<OusterRawPoint> cloud;
    squeezer.unsqueeze(blob->scan, cloud);
    if (param_noise_sigma.constValue()>0) {
      normal_distribution<float> noise(0.f, param_noise_sigma.constValue());
      for (auto& p: cloud) {
        const Eigen::Vector3f v(p.x, p.y, p.z);
        if (v.isZero(0))  // empty
          continue;
        const Eigen::Vector3f n=v+noise(_rng)*v.normalized();
        p.x=n.x(); p.y=n.y(); p.z=n.z();
      }
    }

    if (param_to_kd.constValue()) {
      auto out=std::make_shared<Message_<PointCloudXYZTData> >();
      out->topic=msg.topic;
      out->log_stamp_ns=msg.log_stamp_ns;
      out->header=msg.header;
      out->points.resize(cloud.size());
      for (size_t i=0; i<cloud.size(); ++i) {
        out->points[i].coords=Eigen::Vector3f(cloud[i].x, cloud[i].y, cloud[i].z);
        out->points[i].t=cloud[i].t*1e-9;
      }
      return out;
    }

    auto out=std::make_shared<Message_<PointCloudXYZTOrganizedData> >();
    out->topic=msg.topic;
    out->log_stamp_ns=msg.log_stamp_ns;
    out->header=msg.header;
    out->rows=blob->scan.beams;
    out->columns=blob->scan.columns;
    out->points.resize(cloud.size());
    for (size_t i=0; i<cloud.size(); ++i) {
      out->points[i].t=cloud[i].t;
      out->points[i].coords=Eigen::Vector3f(cloud[i].x, cloud[i].y, cloud[i].z);
      out->points[i].reflectivity=cloud[i].other;
    }
    return out;
  }

  void __attribute__((constructor)) registerSqueezerReader() {
    BOSS_REGISTER_CLASS(SqueezerMessageReader);
  }
}
