#include "kd_tumtool_.h"
#include "kd_slam/d3/typedefs.h"
#include "kd_slam/d2/typedefs.h"
#include "kd_io/write_vpoints_ply_.h"
#include "kd_mesh/voxelize.h"
#include <algorithm>

namespace kd_slam {

  template <typename NodeType_>
  void KDTumTool_<NodeType_>::applyPointVelocities(std::vector<typename KDTumTool_<NodeType_>::PointType>& b_points,
                                                     std::vector<typename KDTumTool_<NodeType_>::VectorType>& b_normals,
                                                     const typename KDTumTool_<NodeType_>::PayloadPtr payload,
                                                     const typename KDTumTool_<NodeType_>::VelocityVectorType& v) {
    b_points=*payload->points;
    b_normals=*payload->normals;
    if constexpr (PointTraits::HasTimestamp) {
      double min_ts=payload->tree->_ts_start;
      for (size_t i=0; i<b_points.size(); ++i) {
        GeometryTraits::applyVelocities(v, PointTraits::coordinates(b_points[i]), b_normals[i], PointTraits::stamp(b_points[i])-min_ts);
      }
    }
  }

  template <typename NodeType_>
  void KDTumTool_<NodeType_>::FrameIn::applyVelocitiesInPlace() {
    if constexpr (PointTraits::HasTimestamp) {
      payload->tree->applyVelocitiesInPlace(vel_in);
      applyPointVelocities(*payload->points, *payload->normals, payload, vel_in);
    }
    vel_in.setZero();
  }

  template <typename NodeType_>
  void KDTumTool_<NodeType_>::_push(PayloadPtr p) {
    syncParams();
    if (! param_generator.constValue())
      throw std::runtime_error("no generator");
    auto gen=param_generator.constValue();
    const auto s=tum_traj.interpolate(p->ts, param_time_gap_max.constValue(), param_time_interp_min.constValue());
    if (! s.ok)
      return;
    const IsometryType pose=geometry::fromIsometry3f<IsometryType>(s.pose);
    VelocityVectorType vel=VelocityVectorType::Zero();
    if (s.dt>0)
      vel=GeometryTraits::logmap(geometry::fromIsometry3f<IsometryType>(s.delta))*(1./s.dt);

    if (_dist>=param_odom_range.constValue()) {
      p->tree = gen->makeTree(*p->points);
      if (!p->tree)
        return;
      p->tree->getNormals(*p->normals);
      FrameIn frame{p, pose, vel};
      if (param_deskew.constValue())
        frame.applyVelocitiesInPlace();
      std::cerr << "kf" <<  frames.size() << std::endl;
      if (param_mode.constValue()==0
          && param_odom_aligner.constValue()->isGPU())
        p->tree=Tree_toCompute(p->tree, true);
      frames.push_back(frame);
      _dist=0;
    }
    _dist+=(_prev_pose.translation()-pose.translation()).norm();
    _prev_pose=pose;
  }

  template <typename NodeType_>
  void KDTumTool_<NodeType_>::finalize() {
    switch(param_mode.constValue()) {
    case 0:
      seekCandidateRelations();
      validateRelations();
      printSummary(std::cerr);
      break;
    case 1:
    case 2:
      seekCandidateRelations();
      validateSelfConsistency();
      break;
    case 3:
      break;
    default:
       throw std::runtime_error("unknown mode");    
    }
    if (param_dump_map_ply.constValue() && param_mode.constValue()>0) {
      dumpMap();
    }
  }
  
  template <typename NodeType_>
  void KDTumTool_<NodeType_>::seekCandidateRelations(){
    for (int curr=1; curr<(int)frames.size(); ++curr) {
      IsometryType curr_ipose=frames[curr].pose_in.inverse();
      // [claudio/gg] annamo a ritroso: finche' nun semo usciti dar raggio e' ancora er pezzo de odometria,
      //              no un loop. pe' chiude bisogna prima esse' usciti de casa
      bool left_range=false;
      for (int prev=curr-1; prev>=0; --prev){
        IsometryType delta=curr_ipose*frames[prev].pose_in;
        const bool in_range=delta.translation().norm()<param_loop_range.constValue();
        if (curr-prev==1) { // odometry
          relations[IndexPair{prev, curr}]=FrameRel{FrameRel::ICPFail,
                                                    delta.inverse()};
        } else if (left_range && in_range){
          relations[IndexPair{curr, prev}]=FrameRel{FrameRel::ICPFail,
                                                    delta};
        }
        left_range|=!in_range;
      }
    }
    std::cerr << "found " << relations.size() << " relations " << std::endl;
  }

  template <typename NodeType_>
  void KDTumTool_<NodeType_>::dumpMap() const {
    if (param_rel_filename.constValue().empty()) { 
      std::cerr << "dumpMap| no output filename (-or), no map" << std::endl;
      return;
    }
    static const char* modestr[]={
      "rel",
      "heat",
      "static",
      "raw"
    };
    const std::string filename
      =param_rel_filename.constValue()
      +"_"+modestr[param_mode.constValue()] + ".ply";
    
    kd_io::VPointsPlyFile_<VPoint> ply(filename);
    if (! ply.good()) {
      std::cerr << "dumpMap| cannot open " << filename << std::endl;
      return;
    }
    const float max_t=param_max_map_t.constValue();

    // [claudio/gg] cor voxel se tiene tutto in RAM e se rivoxelizza quanno raddoppia, senza se scrive mentre se va
    const float voxel_res = Dim==3 ? param_voxel_res.constValue() : 0.f;
    const float cos_normal = std::cos(param_normal_angle.constValue()*M_PI/180.);
    std::vector<VPoint> cloud;
    size_t next_voxelize=1<<24;
    auto squeeze=[&]() {
      if constexpr (Dim==3)
        kd_mesh::voxelize(cloud, voxel_res, cos_normal);
    };

    for (const auto& f: frames) {
      const auto& tree=*f.payload->tree;
      for (size_t l=0; l<tree._num_leaves; ++l) {
        const auto& n=tree._nodes_ptr[tree._leaves_indices_ptr[l]];
        Heat h;
        if (! f.heat.empty()) {
          for (size_t i=n._idx_start; i<n._idx_end; ++i) {
            h.seen+=f.heat[i].seen;
            h.viol+=f.heat[i].viol;
            h.sum_dr+=f.heat[i].sum_dr;
          }
        }
        VPoint vp{n._mean, n._direction, {128, 128, 128, 255}, uint32_t(n._idx_end-n._idx_start)};
        float e=0;
        if (h.seen) {
          e=std::min(1.f, float(h.sum_dr)/h.seen/max_t);
          vp.rgba[0]=uint8_t(255*std::min(1.f, 2*e));
          vp.rgba[1]=uint8_t(255*std::min(1.f, 2*(1-e)));
          vp.rgba[2]=0;
        }
        if (param_mode.constValue()==1 
            || (param_mode.constValue()==2 && e < 1)
            || (param_mode.constValue()==3)) {
          if (voxel_res<=0) {
            ply.append(vp, f.pose_in);
            continue;
          }
          vp.point=f.pose_in*vp.point;
          vp.normal=f.pose_in.linear()*vp.normal;
          cloud.push_back(vp);
        }
      }
      if (cloud.size()>next_voxelize) {
        squeeze();
        next_voxelize=std::max(next_voxelize, 2*cloud.size());
      }
    }
    squeeze();
    for (const auto& vp: cloud)
      ply.append(vp);
    if (ply.close())
      std::cerr << modestr[param_mode.constValue()] << " written: " << filename << std::endl;
    else
      std::cerr << "dumpMap| error writing " << filename << std::endl;
  }

  template <typename NodeType_>
  void KDTumTool_<NodeType_>::validateSelfConsistency(){
    std::cerr << "validating relations" << std::endl;
    writeRelHeader();
    int count=0;
    for (auto& [idx, r]: relations) {
      if (_os_rel!=&std::cerr) {
        std::cerr << "\rRel " << count << "/" << relations.size()
                  << " from: "  << idx.from_ref << " to: "<< idx.to_ref << "\033[K";
      }
      r.status=FrameRel::Underdetermined;  // [claudio/gg] l'ICP nun c'e' passato, nun potemo di' OK
      auto& fixed_frame=frames[idx.from_ref];
      auto& moving_frame=frames[idx.to_ref];
      std::vector<VPoint> cloud_in;
      r.proj_in = projCheck(cloud_in, fixed_frame, moving_frame, r.delta_in, VelocityVectorType::Zero());
      // [claudio/gg] e ar contrario: chi sta dietro nun strilla, ma visto da quell'antro sta davanti
      r.proj_in_rev = projCheck(cloud_in, moving_frame, fixed_frame, r.delta_in.inverse(), VelocityVectorType::Zero());
      r.has_rev=true;
      writeRel(count, idx, r);
      ++count;
    }
  }

  template <typename NodeType_>
  void KDTumTool_<NodeType_>::validateRelations(){
    std::cerr << "validating relations" << std::endl;
    writeRelHeader();
    int count=0;
    for (auto& [idx, r]: relations) {
      if (_os_rel!=&std::cerr) {
        std::cerr << "\rRel " << count << "/" << relations.size()
                  << " from: "  << idx.from_ref << " to: "<< idx.to_ref << "\033[K";
      }
      r.status=FrameRel::OK;
      auto fixed_frame=frames[idx.from_ref];
      auto moving_frame=frames[idx.to_ref];
      bool is_odom=(idx.from_ref<idx.to_ref);
      auto& aligner=(is_odom)?param_odom_aligner.constValue():param_match_aligner.constValue();
      
      aligner->setFixed(*fixed_frame.payload->tree);
      aligner->setMoving(*moving_frame.payload->tree);
      aligner->setFixedX(IsometryType::Identity());
      IsometryType dirty_delta=r.delta_in;
      aligner->setX(dirty_delta);
      r.icp_iters=aligner->compute();
      r.stats=aligner->stats;
      r.delta_est=aligner->getX();
      r.vel_est=aligner->velocities();
      auto H=aligner->getPoseHessian();;

      Scalar eratio=0; 
      moving_frame.vel_in=r.vel_est;  // moving_frame e' na copia, quella de frames nun se tocca
      std::ostringstream ply_filename_s;
      ply_filename_s << param_rel_filename.constValue() << "-" << idx.from_ref << "-" << idx.to_ref;
      std::string filename_base=ply_filename_s.str();
      std::vector<VPoint> cloud_est, cloud_in;
      bool dumped=false;
      if (r.icp_iters<0) {
        r.status=FrameRel::ICPFail;
        goto tail;
      }

      if (r.stats.pert_pose_norm>param_max_pp.constValue()) {
        r.status=FrameRel::NoConvergence;
        goto tail;
      }
      if (r.stats.overlap()<param_min_overlap.constValue()) {
        r.status=FrameRel::NoOverlap;
        goto tail;
      }
      {
        using MT=Eigen::Matrix<Scalar, Dim, Dim>;
        Eigen::SelfAdjointEigenSolver<MT> et(MT(H.template topLeftCorner<Dim,Dim>()));
        auto l=et.eigenvalues();
        if (! l.allFinite() || l(0)<0) {
          r.status=FrameRel::NoConvergence;
          goto tail;
        }
        eratio=l(0)/l(Dim-1);
      }
      if (eratio<param_min_eratio.constValue()) {
        r.status=FrameRel::Underdetermined;
      }
      {
        r.proj_est = projCheck(cloud_est, fixed_frame, moving_frame, r.delta_est, r.vel_est);
        Scalar viol_ratio=Scalar(r.proj_est.viol)/Scalar(r.proj_est.cons+r.proj_est.viol);
        if (viol_ratio>param_proj_max_viol_ratio.constValue()) {
          r.status=FrameRel::ProjFail;
        }
      }
      r.has_est=true;

    tail:
      aligner->setVelocities(VelocityVectorType::Zero());
      if (is_odom && r.status==FrameRel::OK) {
        moving_frame.applyVelocitiesInPlace();
      } 
      r.proj_in = projCheck(cloud_in, fixed_frame, moving_frame, r.delta_in, moving_frame.vel_in);

      if (!param_rel_filename.constValue().empty() &&
          param_dump_ply.constValue()!=0) {
        if (param_dump_ply.constValue()==2 || r.status!=FrameRel::OK) {
          kd_io::writeVPointsPLY(filename_base+"_est.ply", cloud_est);
          kd_io::writeVPointsPLY(filename_base+"_in.ply", cloud_in);
          dumped=true;
        }
      }
      writeRel(count, idx, r, dumped ? filename_base : "");
      ++count;
    }
  }

  template <typename NodeType_>
  void KDTumTool_<NodeType_>::writeRelHeader() const {
    const char* pose = Dim==3 ? "x y z rx ry rz" : "x y theta";
    *_os_rel
      << "# kd_tumtool relations, one pair of keyframes per line, fields as 'name: values'\n"
      << "# poses: pose of 'to' in the frame of 'from', as " << pose << " [m, rad" << (Dim==3 ? ", rotation vector" : "") << "]\n"
      << "#\n"
      << "# always:\n"
      << "#   Rel i/n           index of the pair / number of pairs\n"
      << "#   from: to:         keyframes; to=from+1 is odometry, to<from is a loop\n"
      << "#   ts_from: ts_to:   their timestamps [s]\n"
      << "#   din:              relative pose from the input trajectory\n"
      << "#   status:           OK | NoOverlap | NoConvergence | Underdetermined | ICPFail | ProjFail\n"
      << "#                     only OK pairs are verified; without registration it is Underdetermined\n"
      << "#   cons_i: viol_i:   'to' reprojected on 'from' with din: pixels that agree,\n"
      << "#                     pixels where 'to' is in front of what 'from' sees\n"
      << "#   ins_i_a: ins_i_b: pixels filled by 'from' and by 'to'\n"
      << "#\n"
      << "# only without registration (heat, polish):\n"
      << "#   cons_r: viol_r: ins_r_a: ins_r_b:   the other way round, 'from' reprojected on 'to':\n"
      << "#                     ins_r_a is 'to', ins_r_b is 'from'. A surface that is behind one way\n"
      << "#                     is in front the other way: sum the two\n"
      << "#\n"
      << "# only if the registration gave a result:\n"
      << "#   stats[ ]          of the registration\n"
      << "#   rpose:            relative pose from the registration\n"
      << "#   dpose:            rpose^-1 * din, the error of the input\n"
      << "#   vel:              velocity of 'to' from the registration, " << pose << " per second\n"
      << "#   cons_e: viol_e: ins_a_e: ins_b_e:   as above, with rpose\n"
      << "#\n"
      << "# only if written:\n"
      << "#   ply: [base]       base_in.ply and base_est.ply, before and after the registration\n"
      << "#" << std::endl;
  }

  // [claudio/gg] 'na riga a relazione, la stessa pe' tutti li modi: chi nun c'ha l'ICP sarta li pezzi sua
  template <typename NodeType_>
  void KDTumTool_<NodeType_>::writeRel(int count, const IndexPair& idx, const FrameRel& r, const std::string& ply_base) const {
    std::ostream& os=*_os_rel;
    os << "Rel " << count << "/" << relations.size()
       << " from: "  << idx.from_ref << " to: "<< idx.to_ref
       << " ts_from: " << frames[idx.from_ref].payload->ts
       << " ts_to: " << frames[idx.to_ref].payload->ts
       << " din: " << GeometryTraits::logmap(r.delta_in).transpose();
    if (r.has_est)
      os << " stats[ " << r.stats << " ]"
         << " rpose: " << GeometryTraits::logmap(r.delta_est).transpose()
         << " dpose: " << GeometryTraits::logmap(r.delta_est.inverse()*r.delta_in).transpose()
         << " vel: " << r.vel_est.transpose();
    os << " status: " << FrameRelStatusStr[r.status];
    if (r.has_est)
      os << " cons_e: " << r.proj_est.cons
         << " viol_e: " << r.proj_est.viol
         << " ins_a_e: " << r.proj_est.a_inside
         << " ins_b_e: " << r.proj_est.b_inside;
    os << " cons_i: " << r.proj_in.cons
       << " viol_i: " << r.proj_in.viol
       << " ins_i_a: " << r.proj_in.a_inside
       << " ins_i_b: " << r.proj_in.b_inside;
    if (r.has_rev)
      os << " cons_r: " << r.proj_in_rev.cons
         << " viol_r: " << r.proj_in_rev.viol
         << " ins_r_a: " << r.proj_in_rev.a_inside
         << " ins_r_b: " << r.proj_in_rev.b_inside;
    if (! ply_base.empty())
      os << " ply: [" << ply_base << "]";
    os << std::endl;
  }

  // [claudio/gg] er riassuntino: 9 mila righe nun le legge nessuno, manco chi l'ha scritte
  template <typename NodeType_>
  void KDTumTool_<NodeType_>::printSummary(std::ostream& os) const {
    struct Row { int from, to; double ts_from, ts_to; float t, deg; };
    std::vector<Row> odom, loop;
    std::map<int, int> counts;
    for (const auto& [idx, r]: relations) {
      ++counts[r.status];
      if (r.status!=FrameRel::OK)
        continue;
      const IsometryType e=r.delta_est.inverse()*r.delta_in;
      auto& dest = idx.to_ref-idx.from_ref==1 ? odom : loop;
      dest.push_back(Row{idx.from_ref, idx.to_ref,
                         frames[idx.from_ref].payload->ts, frames[idx.to_ref].payload->ts,
                         (float) e.translation().norm(),
                         (float) (std::fabs(GeometryTraits::angleFromRotation(e.linear()))*180./M_PI)});
    }
    os << "\n\nrelations " << relations.size();
    for (const auto& [s, n]: counts)
      os << "  " << FrameRelStatusStr[s] << " " << n;
    os << std::fixed << std::setprecision(3) << "\ninput vs scans, OK only: median / p90 / max\n";

    auto stats = [&](std::vector<Row>& v, float Row::*f) {
      std::sort(v.begin(), v.end(), [f](const Row& a, const Row& b) { return a.*f < b.*f; });
      os << v[v.size()/2].*f << " / " << v[v.size()*9/10].*f << " / " << v.back().*f;
    };
    auto print = [&](const char* name, std::vector<Row>& v) {
      os << name << " " << v.size();
      if (! v.empty()) {
        os << "  t[m] ";
        stats(v, &Row::t);
        os << "  r[deg] ";
        stats(v, &Row::deg);
      }
      os << "\n";
    };
    print("odom", odom);
    print("loop", loop);

    // [claudio] li mostri: li peggio cinque pe' metri e li peggio cinque pe' gradi
    odom.insert(odom.end(), loop.begin(), loop.end());
    for (float Row::*f: {&Row::t, &Row::deg}) {
      std::sort(odom.begin(), odom.end(), [f](const Row& a, const Row& b) { return a.*f > b.*f; });
      os << (f==&Row::t ? "worst t\n" : "worst r\n");
      for (size_t i=0; i<std::min<size_t>(5, odom.size()); ++i) {
        const Row& w=odom[i];
        os << "  " << w.t << " m  " << w.deg << " deg  " << w.from << "->" << w.to
           << "  ts " << w.ts_from << " " << w.ts_to << "\n";
      }
    }
    os << std::flush;
  }

  template <typename NodeType_>
  typename KDTumTool_<NodeType_>::ProjResult
  KDTumTool_<NodeType_>::projCheck(std::vector<VPoint>& merged_cloud,
                                     FrameIn& a,
                                     FrameIn& b,
                                     const IsometryType& iso,
                                     const VelocityVectorType& v){
    ProjResult result;
    DepthImage img_a, img_b;
    img_a.resize(sizes, amin, amax);
    img_b.resize(sizes, amin, amax);
    img_a.clear();
    img_b.clear();
    auto b_points=*b.payload->points;
    auto b_normals=*b.payload->normals;
    applyPointVelocities(b_points, b_normals, b.payload,v);
    img_a.project(*a.payload->points, *a.payload->normals, IsometryType::Identity());
    img_b.project(b_points, b_normals, iso.inverse());
    merged_cloud.clear();
    a.heat.resize(a.payload->points->size());
    b.heat.resize(b.payload->points->size());
    for (size_t i=0; i<img_a.data.size(); ++i) {
      const auto& a_px=img_a.data[i];
      const auto& b_px=img_b.data[i];
      Scalar tol_px=param_range_cons_threshold .constValue();

      VectorType a_pt;
      VectorType a_nm;
      bool has_a=false;
      Scalar c;
      if (a_px.vox_idx!=-1) {
        a_pt=PointTraits::coordinates((*a.payload->points)[a_px.vox_idx]);
        a_nm=(*a.payload->normals)[a_px.vox_idx];
        has_a=true;
        c   = std::fabs(a_nm.dot(a_pt.normalized()));
        if (c < Scalar(0.05))
          has_a=false;                       // proprio parallelo: non vota
        Scalar tg  = std::sqrt(1 - c*c) / c;
        tol_px += a_px.range * _d_theta * tg;
        ++result.a_inside;
      }
      VectorType b_pt;
      VectorType b_nm;
      bool has_b=false;
      if (b_px.vox_idx!=-1) {
        b_pt=iso*PointTraits::coordinates(b_points[b_px.vox_idx]);
        b_nm=iso.linear()*b_normals[b_px.vox_idx];
        has_b=true;
        ++result.b_inside;
      } 
      enum Status {Violation, Occlusion, Consensus, None};
      Status s=None;
      if (has_a && has_b) {
        auto& a_heat=a.heat[a_px.vox_idx];
        auto& b_heat=b.heat[b_px.vox_idx];
        Scalar dr=a_px.range-b_px.range;
        // a before b, we count it as an occlusion
        if (dr<-tol_px) {
          s=Occlusion;
          ++result.occl;
        } else if (dr>tol_px){
          s=Violation;
          ++b_heat.viol;
          ++b_heat.seen;
          b_heat.sum_dr+=std::min(dr*c,1.f);
          ++result.viol;
        } else {
          s=Consensus;
          ++b_heat.seen;
          ++a_heat.seen;
          ++result.cons;
        }
      }
      // [claudio] verde = consenso, rosso = b davanti ad a, blu = b dietro ad a,
      // [claudio] giallo = a quanno litiga, grigi = chi sta da solo
      switch (s) {
      case Consensus:
        merged_cloud.push_back(VPoint{Scalar(0.5)*(a_pt+b_pt),
                                      (a_nm+b_nm).normalized(),
                                      {0, 200, 0, 255}});
        break;
      case Violation:
      case Occlusion:
        merged_cloud.push_back(VPoint{a_pt, a_nm, {255, 200, 0, 255}});
        if (s==Violation)
          merged_cloud.push_back(VPoint{b_pt, b_nm, {255, 0, 0, 255}});
        else
          merged_cloud.push_back(VPoint{b_pt, b_nm, {0, 80, 255, 255}});
        break;
      case None:
        if (has_a)
          merged_cloud.push_back(VPoint{a_pt, a_nm, {160, 160, 160, 255}});
        if (has_b)
          merged_cloud.push_back(VPoint{b_pt, b_nm, {80, 80, 80, 255}});
        break;
      }
    
    }
    return result;
  }

  template <typename NodeType_>
  void KDTumTool_<NodeType_>::syncParams(){
    if (!_param_changed)
      return;
    const Scalar deg = Scalar(M_PI/180.);

    sizes(0) = param_cols.constValue();
    amin(0)  = param_azimuth_min.constValue()*deg;
    amax(0)  = param_azimuth_max.constValue()*deg;

    if constexpr (Dim==3) {
      sizes(1) = param_rows.constValue();
      amin(1)  = param_elevation_min.constValue()*deg;
      amax(1)  = param_elevation_max.constValue()*deg;
    }
    // er modo 3 nun c'ha relazioni, quindi manco er file
    if (!param_rel_filename.constValue().empty() && param_mode.constValue()!=3) {
      _os_file.close();
      _os_file.clear();
      _os_file.open(param_rel_filename.constValue());
      _os_rel=&_os_file;
    } else {
      _os_file.close();
      _os_file.clear();
      _os_rel=&std::cerr;
    }
    *_os_rel << std::fixed << std::setprecision(4);
    _d_theta = std::max((amax(0)-amin(0))/sizes(0),
                        Dim==3 ? (amax(1)-amin(1))/sizes(1) : Scalar(0));

    _param_changed=false;
  }

  template <typename NodeType_>
  const char* KDTumTool_<NodeType_>::FrameRelStatusStr[]={
    "OK",
    "NoOverlap",
    "NoConvergence",
    "Underdetermined",
    "ICPFail",
    "ProjFail"
  };

  template struct KDTumTool_<kd_slam::d2::NodeType>;
  template struct KDTumTool_<kd_slam::d3::NodeType>;

  using KDTumTool2D=KDTumTool_<kd_slam::d2::NodeType>;
  using KDTumTool3D=KDTumTool_<kd_slam::d3::NodeType>;

  void  __attribute__((constructor)) registerTumTool() {
    BOSS_REGISTER_CLASS(KDTumTool2D);
    BOSS_REGISTER_CLASS(KDTumTool3D);
  }
}
