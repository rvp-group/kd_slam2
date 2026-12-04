#include "eval.h"
#include "file_utils.h"

static const std::vector<float> PERCENTAGES = {0.01, 0.02, 0.03, 0.05, 0.08, 0.13, 0.21, 0.34, 0.55};
static const std::vector<float> LOCAL_CHUNKS = {5.};


enum RelExtractType  {RelOdometry, RelLoop, RelAll};
RelationMap extractRelations(const Trajectory& src, float r_max, RelExtractType tp) {
  RelationMap relations;
  Trajectory::const_iterator prev=src.begin();
  if (prev==src.end())
    return relations;
  Trajectory::const_iterator s=prev;
  ++s;
  if (s==src.end())
    return relations;
  
  while (s!=src.end()){
    if (tp==RelOdometry|| tp==RelAll)
      relations[std::make_pair(prev->first, s->first)]=prev->second.inverse()*s->second;
    // sucks linear scan
    if (tp==RelLoop||tp==RelAll) {
      auto q=src.begin();
      while (q!=prev) {
        auto delta=q->second.inverse()*s->second;
        if (delta.translation().squaredNorm()<r_max*r_max) {
          relations[std::make_pair(q->first, s->first)]=delta;
        }
        ++q;
      }
    }
    prev=s;
    ++s;
  }
  return relations;
}

void dumpRelations(ofstream& os, const RelationMap& rels, const Trajectory& t) {
  os << std::fixed << std::setprecision(5);
  os << "# timestamp1 timestamp2 x y z qx ay qz qw" << endl;
  for (const auto& r: rels) {

    auto it_from=t.find(r.first.first);
    if (it_from==t.end())
      throw std::runtime_error ("no from");

    auto it_to=t.find(r.first.second);
    if (it_to==t.end())
      throw std::runtime_error ("no to");

    {
      double ts=it_from->first;
      os << ts << " ";
      const auto& pose=it_from->second;
      os << pose.translation().transpose() << " ";
      Quaternionf q(pose.linear());
      os << q.x() << " "
         << q.y() << " "
         << q.z() << " "
         << q.w() << endl;
    }
    {
      double ts=it_to->first;
      os << ts << " ";
      const auto& pose=it_to->second;
      os << pose.translation().transpose() << " ";
      Quaternionf q(pose.linear());
      os << q.x() << " "
         << q.y() << " "
         << q.z() << " "
         << q.w() << endl;
    }
    os << endl;
    
  }
}


RelationMap evalRelations(const RelationMap& rels_gt, const Trajectory& ev) {
  RelationMap results;
  for (auto& r: rels_gt) {
    auto ts_from=r.first.first;
    auto ts_to=r.first.second;
    auto gt_delta=r.second;
    
    auto ev_from=ev.getPoseByStamp(ts_from);
    if  (! ev_from.first)
      continue;
    auto ev_to=ev.getPoseByStamp(ts_to);
    if  (! ev_to.first)
      continue;
    results[std::make_pair(ts_from, ts_to)]=gt_delta*ev_to.second.inverse()*ev_from.second;
  }
  return results;
}

void computeATE(ResultMap& dest, const Trajectory& gt, const Trajectory& ev) {
  if (ev.empty())
    return;
  for (auto evp: ev){ 
    const auto& ts=evp.first;
    const auto& ev_pose=evp.second;
    auto result=gt.getPoseByStamp(ts);
    if  (! result.first)
      continue;
    const auto& gt_pose=result.second;
    dest[ts]=poseError(gt_pose, ev_pose);
  }
}


void computeLocalError(ResultMap& dest, const Trajectory& gt, const Trajectory& ev){
  if (ev.empty())
    return;
  
  for (auto evp:ev){ 
    const auto& ev_ts_start=evp.first;
    // seek for a match in gt
    auto result_gt=gt.getPoseByStamp(ev_ts_start);
    if  (! result_gt.first)
      continue;
    
    const auto& ev_pose_start=evp.second;
    const auto& gt_pose_start=result_gt.second;

    Isometry3f ev_pose_start_inv=ev_pose_start.inverse();
    Isometry3f gt_pose_start_inv=gt_pose_start.inverse();

    // seek for a fair pose on gt to
    // start computing the stretches along the trajectory
    double gt_distance_start=gt.ts2distance(ev_ts_start);
    if (gt_distance_start<0)
      continue;

    //cerr << "ts0: " << ev_ts_start << " d0: " << gt_distance_start;

    //cerr << "start distance: " << gt_distance_start << endl;
    int num_samples=0;
    Vector2f error=Vector2f::Zero();
    for (const auto& delta_chunk: LOCAL_CHUNKS) {

      // each stretch is length*perc
      double gt_target_distance=gt_distance_start+delta_chunk;

      // retrieve ts in gt around the ev point
      double gt_ts_end=gt.distance2ts(gt_target_distance);
      // out of bounds
      if (gt_ts_end<0)
        continue;

      // ignore corner cases
      gt_target_distance=gt.ts2distance(gt_ts_end);
      if (gt_target_distance<0)
        continue;

      // compute real chunk length
      double chunk_length=gt_target_distance-gt_distance_start;
      // ignore 0 stretches
      if (chunk_length<=0)
        continue;
      
      // we seek in ev for a valid start point immediately
      // before or at the same time of  gt_ts_end
      auto ev_end_it=ev.getValidSample(gt_ts_end);
      
      // ignore corner cases
      if (ev_end_it==ev.end())
        continue;

      double ev_ts_end=ev_end_it->first;
      // ok we have two nice evaluation samples in ev
      // be sure they are not the same
      if (ev_ts_start>=ev_ts_end)
        continue;

      auto ev_end_pose=ev_end_it->second;
      auto gt_end_result=gt.getPoseByStamp(ev_ts_end);
      if (! gt_end_result.first)
        continue;
      
      //cerr << "\t %: " << perc << " ts: " << ev_ts_end << " d: " << chunk_length << endl;

      auto gt_end_pose=gt_end_result.second;
      error += poseError2(gt_pose_start_inv * gt_end_pose,
                         ev_pose_start_inv * ev_end_pose).error * (1./chunk_length);
      ++ num_samples;
    }
    if (num_samples) {
      ResultItem item {error*(1./num_samples), Eigen::Isometry3f::Identity(), Eigen::Isometry3f::Identity()};
      dest.insert(std::make_pair(ev_ts_start, item));
    }
  }
}

void computeRPE(ResultMap& dest, const Trajectory& gt, const Trajectory& ev){
  // for each sample in ev
  if (ev.empty())
    return;

  const double length =
    gt.ts2distance(gt.rbegin()->first)-
    gt.ts2distance(gt.begin()->first);

  cerr << "length = " << length<< endl;
  
  for (auto evp: ev){ 
    const auto& ev_ts_start=evp.first;
      
    // seek for a match in gt
    auto result_gt=gt.getPoseByStamp(ev_ts_start);
    if  (! result_gt.first)
      continue;
    
    const auto& ev_pose_start=evp.second;
    const auto& gt_pose_start=result_gt.second;

    Isometry3f ev_pose_start_inv=ev_pose_start.inverse();
    Isometry3f gt_pose_start_inv=gt_pose_start.inverse();

    // seek for a fair pose on gt to
    // start computing the stretches along the trajectory
    double gt_distance_start=gt.ts2distance(ev_ts_start);
    if (gt_distance_start<0)
      continue;

    //cerr << "ts0: " << ev_ts_start << " d0: " << gt_distance_start;

    //cerr << "start distance: " << gt_distance_start << endl;
    int num_samples=0;
    Vector2f error=Vector2f::Zero();
    for (const auto& perc: PERCENTAGES) {

      // each stretch is length*perc
      double gt_target_distance=gt_distance_start+length*perc;

      // retrieve ts in gt around the ev point
      double gt_ts_end=gt.distance2ts(gt_target_distance);
      // out of bounds
      if (gt_ts_end<0)
        continue;

      // ignore corner cases
      gt_target_distance=gt.ts2distance(gt_ts_end);
      if (gt_target_distance<0)
        continue;

      // compute real chunk length
      double chunk_length=gt_target_distance-gt_distance_start;
      // ignore 0 stretches
      if (chunk_length<=0)
        continue;
      
      // we seek in ev for a valid start point immediately
      // before or at the same time of  gt_ts_end
      auto ev_end_it=ev.getValidSample(gt_ts_end);

      // ignore corner cases
      if (ev_end_it==ev.end())
        continue;

      double ev_ts_end=ev_end_it->first;
      // ok we have two nice evaluation samples in ev
      // be sure they are not the same
      if (ev_ts_start>=ev_ts_end)
        continue;

      auto ev_end_pose=ev_end_it->second;
      auto gt_end_result=gt.getPoseByStamp(ev_ts_end);
      if (! gt_end_result.first)
        continue;

      auto gt_end_pose=gt_end_result.second;
      error += poseError(gt_pose_start_inv * gt_end_pose,
                         ev_pose_start_inv * ev_end_pose).error * (1./chunk_length);
      ++ num_samples;
    }
    if (num_samples) {
      ResultItem item {error*(1./num_samples), Eigen::Isometry3f::Identity(), Eigen::Isometry3f::Identity()};
      dest.insert(std::make_pair(ev_ts_start, item));
    }
  }
}

void dumpResults(std::ostream& os, const ResultMap& ate, const ResultMap& rpe, const ResultMap& le) {
  os << std::fixed << std::setprecision(5);
  os << "#1timestamp 2ate_r 3ate_t 4rpe_r 5rpe_t 6le_r 7le_t 8gt_x 9gt_y 10gt_z 11gt_qx 12gt_qy 13gt_qz 14gt_qw 15es_x 16es_y 17es_z 18es_qx 19es_qy 20es_qz 21es_qw" << endl;
  for (const auto& ate_it: ate) {
    double ts=ate_it.first;
    os << ts << " " << ate_it.second.error.transpose() << " ";
    const auto& rpe_it=rpe.find(ts);
    if (rpe_it==rpe.end()) {
      os << "nan nan ";
    } else {
      os << rpe_it->second.error.transpose() << " ";
    } 
    const auto& le_it=le.find(ts); 
    if (le_it==le.end()) {
      os << "nan nan ";
    } else {
      os << le_it->second.error.transpose();
    } 
  
    os << " ";
    os << ate_it.second.gt_pose << " ";
    os << ate_it.second.es_pose << " ";
    os << endl;
  }
}

Eigen::Vector2f rmse(const ResultMap& src) {
  Eigen::Vector2d sum=Eigen::Vector2d::Zero();
  for (const auto& s: src) {
    sum.x()+= s.second.error.x()*s.second.error.x();
    sum.y()+= s.second.error.y()*s.second.error.y();
  }
  if (src.size())
    sum *= (1./src.size());
  sum(0)=sqrt(sum(0));
  sum(1)=sqrt(sum(1));
  return sum.cast<float>();
}

void dumpRelationError(const std::string& filename, const RelationMap& rele) {
  ofstream os(filename);
  os << std::fixed << std::setprecision(5);
  os << "# ts_from ts_to x y z qx qy wz qw" << endl;
  for (auto r: rele) {
    os << r.first.first << " ";
    os << r.first.second << " ";
    os << r.second.translation().transpose() << " ";
    Eigen::Quaternionf q(r.second.linear());
    os << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << endl;
  }
}

enum RelErrorType {RelRMSE,RelVBR,RelMAX};

Eigen::Vector2f relationErrorStats(const RelationMap& rele, RelErrorType etype=RelRMSE) {
  Eigen::Vector2d acc=Eigen::Vector2d::Zero();
  if (! rele.size())
    return Eigen::Vector2f::Zero();
  for (auto r: rele) {
    Eigen::AngleAxisf aa(r.second.linear());
    double er=aa.angle();
    double et2=r.second.translation().squaredNorm();
    switch(etype) {
    case RelRMSE:
      acc.x()+=er*er;
      acc.y()+=et2;
      break;
    case RelVBR:
      acc.x()+=fabs(er);
      acc.y()+=sqrt(et2);
      break;
    case RelMAX:
      acc.x() = std::max(acc.x(), fabs(er));
      acc.y() = std::max(acc.y(), sqrt(et2));
      break;
    }
  }
  double isize=1./rele.size();

  if (etype==RelMAX)
    return acc.cast<float>();

  return Eigen::Vector2f(sqrt(isize*acc.x()), sqrt(isize*acc.y()));
}


Eigen::Vector2f rootMean(const ResultMap& src) {
  Eigen::Vector2d sum=Eigen::Vector2d::Zero();
  for (const auto& s: src) {
    sum.x()+= s.second.error.x();
    sum.y()+= s.second.error.y();
  }
  if (src.size())
    sum *= (1./src.size());
  sum(0)=sqrt(sum(0));
  sum(1)=sqrt(sum(1));
  return sum.cast<float>();
}

Eigen::Vector2f rpeStat(const ResultMap& src) {
  Eigen::Vector2d sum=Eigen::Vector2d::Zero();
  for (const auto& s: src) {
    sum+=s.second.error.cast<double>();
  }
  if (src.size())
    sum *= (1./src.size());
  sum(0)*=100;
  sum(1)*=100;
  return sum.cast<float>();
}

Eigen::Vector2f leStat(const ResultMap& src) {
  Eigen::Vector2d sum=Eigen::Vector2d::Zero();
  Eigen::Vector2d sum2=Eigen::Vector2d::Zero();
  for (const auto& s: src) {
    Eigen::Vector2d val = s.second.error.cast<double>();
    //val(0,0)=fabs(val(0,0));
    sum+=val;
    sum2+=Eigen::Vector2d(fabs(val(0)), fabs(val(1)));
  }
  if (src.size()) {
    sum *= (1./src.size());
    sum2 *= (1./src.size());
  }
  cerr << "le_stat:"  << sum.transpose() << " abs: " << sum2.transpose() << endl;
  return sum.cast<float>();
}


bool TrajectoryEvaluator::init(const std::string& gt_filename_,
                               const std::string& ev_filename,
                               std::ostream& log) {
  gt_filename = gt_filename_;
  ev_raw_filename=rawFilename(ev_filename);
  if (ev_raw_filename.empty()) {
    log << "error, unable to extract raw filename from [" << ev_filename << "]" << endl;
    return false;
  }
  log << "EV Raw filename  [" << ev_raw_filename << "] START" << endl;
  
  std::ifstream gt_is(gt_filename);
  log << std::fixed << std::setprecision(5);
  log << "Loading GT from file [" << gt_filename << "]" << endl;
  if(! gt_is) {
    log << "ERROR, aborting" << endl;
    return false;
  }
  gt_loaded.read(gt_is, log);
  log << "Read " << gt_loaded.size() << " poses" << endl;
  
  std::ifstream ev_is(ev_filename);
  log << "Loading EV from file [" << ev_filename << "]" << endl;
  if(! ev_is) {
    log << "ERROR, aborting" << endl;
    return false;
  }
  ev_loaded.read(ev_is, log);
  ev=ev_loaded;
  gt=gt_loaded;
  log << "Read " << ev.size() << " poses" << endl;
  return true;
}


bool TrajectoryEvaluator::eval(std::ostream& log, double ts_min, double ts_max) {
  // [claudio] shift the ev stamps, ev_loaded stays as read
  Trajectory ev_shifted;
  for (const auto& p: ev_loaded)
    ev_shifted[p.first+ev_ts_shift]=p.second;
  ev_shifted.sync();
  log << "EV stamps shifted by " << ev_ts_shift << " s" << endl;
  ev=ev_shifted.clipRange(ts_min, ts_max);
  gt=gt_loaded.clipRange(ts_min, ts_max);

  if (ev.empty() || gt.empty())
    return false;

  double ts_start=std::min(ev.begin()->first, gt.begin()->first);
  double ts_end=std::min(ev.rbegin()->first, gt.rbegin()->first);
  
  auto ss_gt=gt.subsample(rel_range);
  log << "subsampled " << ss_gt.size() << " poses from gt" << endl;
  
  gt_rels_odom=extractRelations(ss_gt, rel_range, RelOdometry);
  log << "found " << gt_rels_odom.size() << " odom_relations" << endl;

  gt_rels_loop=extractRelations(ss_gt, rel_range, RelLoop);
  log << "found " << gt_rels_loop.size() << " loop_relations" << endl;

  ev.enable_interpolation=true;
  relodom_e=evalRelations(gt_rels_odom, ev);
  relloop_e=evalRelations(gt_rels_loop, ev); 
  ev.enable_interpolation=false;
 
  log << "Evaluating Relations (Odometry)" << endl;
  log << "REL_ODOM_RMSE [R, T]: " << relationErrorStats(relodom_e, RelRMSE).transpose() << " " <<relodom_e.size() << "/" << gt_rels_odom.size() << endl;
  log << "REL_ODOM_MAX [R, T]: " << relationErrorStats(relodom_e, RelMAX).transpose() << " " <<relodom_e.size() << "/" << gt_rels_odom.size() << endl;
  log << "REL_ODOM_VBR [R, T]: " << relationErrorStats(relodom_e, RelVBR).transpose() << " " <<relodom_e.size() << "/" << gt_rels_odom.size() << endl;
  
  log << "Evaluating Relations (Loop)" << endl;
  log << "REL_LOOP_RMSE [R, T]: " << relationErrorStats(relloop_e, RelRMSE).transpose() << " " <<relloop_e.size() << "/" << gt_rels_loop.size() << endl;
  log << "REL_LOOP_MAX [R, T]: " << relationErrorStats(relloop_e, RelMAX).transpose() << " " <<relloop_e.size() << "/" << gt_rels_loop.size() << endl;
  log << "REL_LOOP_VBR [R, T]: " << relationErrorStats(relloop_e, RelVBR).transpose() << " " <<relloop_e.size() << "/" << gt_rels_loop.size() << endl;


  Eigen::Vector2f dest_mean, dest_rmse, dest_le, dest_rpe;
  gt.enable_interpolation=interpolate_on;
  log << "Computing transform on a " << ((align_stretch==std::numeric_limits<double>::max())?-1.f:align_stretch) << " m stretch" << endl;
  auto T=gt.computeAlignment(ev, log, false, align_stretch);
  log << T.matrix() << endl;

  log << "Applying transform to ev " << endl;
  ev.applyTransform(T.inverse());
  ate.clear();
  rpe.clear();
  le.clear();
  log << "Computing ATE (VBR)" << endl;
  computeATE(ate, gt, ev);
  dest_mean=rootMean(ate);
  log << "ATE_VBR [R, T]: " << dest_mean.transpose() 
      << " POSES: " << ate.size() << "/" << gt.size() <<endl;
  
  log << "Computing RMSE" << endl;
  dest_rmse=rmse(ate);
  log << "ATE_RMSE [R, T]: " << dest_rmse.transpose() 
      << " POSES: " << ate.size() << "/" << gt.size() <<endl;
  
  log << "Computing RPE"  << endl;
  if (! disable_bench && (ate.size()!=gt.size())) {
    log << "BENCH MODE ON and the trajectories do not match. The result will not be considered" << endl;
    log << "SKIPPING" << endl;
    return 0;
  }
  computeRPE(rpe, gt, ev);
  dest_rpe = rpeStat(rpe);
  log << "RPE [R, T]: " << dest_rpe.transpose() 
      << " POSES: " << rpe.size() << "/" << gt.size() <<endl;

  computeLocalError(le, gt, ev);
  dest_le = leStat(le);
  log << "LE [R, T]: " << dest_le.transpose() 
      << " POSES: " << le.size() << "/" << gt.size() <<endl;
  return true;
}

bool TrajectoryEvaluator::dump(std::ostream& log, const std::string& output_path){
  std::string traj_filename=ev_raw_filename+"_traj.txt";
  std::string err_filename=ev_raw_filename+"_err.txt";
  std::string loop_rel_filename=ev_raw_filename+"_lprl.txt";
  std::string odom_rel_filename=ev_raw_filename+"_odrl.txt";

  
  if (!output_path.empty()) {
    traj_filename = output_path + '/' + traj_filename;
    err_filename = output_path + '/' + err_filename;
    loop_rel_filename=output_path + '/' + loop_rel_filename;
    odom_rel_filename=output_path + '/' + odom_rel_filename;
  }

  log << "Dumping_odom relations on file [" << odom_rel_filename << "]" << endl;
  dumpRelationError(odom_rel_filename, relodom_e);

  log << "Dumping_loop relations on file [" << loop_rel_filename << "]" << endl;
  dumpRelationError(loop_rel_filename, relloop_e);

  log << "Dumping errors trajectory on file [" <<  err_filename << "]" << endl;
  ofstream os_err(err_filename);
  if (! os_err) {
    log << "ERROR, cant create an output for errors on file [" << err_filename << "]" << endl;
    return false;
  }
  dumpResults(os_err, ate, rpe, le);

    
  log << "Dumping aligned trajectory on file [" << traj_filename << "]" << endl;
  ofstream os_traj(traj_filename);
  if (! os_traj) {
    log << "ERROR, cant create an output for trajectory on file [" << traj_filename << "]" << endl;
    return false;
  }
  ev.write(os_traj);

  log << "geneating plots" << endl;

  std::string title=ev_raw_filename;
  std::replace(title.begin(), title.end(), '_', ' ');
  std::string ate_r_plot=output_path +"/" + ev_raw_filename+"_ate_r.pdf";
  std::string ate_t_plot=output_path +"/" + ev_raw_filename+"_ate_t.pdf"; 
  std::string rpe_r_plot=output_path +"/" + ev_raw_filename+"_rpe_r.pdf";
  std::string rpe_t_plot=output_path +"/" + ev_raw_filename+"_rpe_t.pdf";
  std::string le_r_plot=output_path +"/" + ev_raw_filename+"_le_r.pdf";
  std::string le_t_plot=output_path +"/" + ev_raw_filename+"_le_t.pdf";
  std::string traj_xy_plot=output_path +"/" + ev_raw_filename+"_traj_xy.pdf";
  std::string traj_yz_plot=output_path +"/" + ev_raw_filename+"_traj_yz.pdf";
  std::string traj_xz_plot=output_path +"/" + ev_raw_filename+"_traj_xz.pdf";

  const char* make_plots = getenv("KD_EVAL_MAKE_PLOTS");
  if (!make_plots) make_plots = "make_plots.gnuplot";  // fallback
  ostringstream gnuplot_command;
  gnuplot_command
    << "gnuplot "
    << "-e \"filetitle='" << title << "'\" "
    << "-e \"err_filename='" << err_filename << "'\" "
    << "-e \"ate_r_plot='"   << ate_r_plot << "'\" " 
    << "-e \"ate_t_plot='"   << ate_t_plot << "'\" " 
    << "-e \"rpe_r_plot='"   << rpe_r_plot << "'\" " 
    << "-e \"rpe_t_plot='"   << rpe_t_plot << "'\" " 
    << "-e \"le_r_plot='"    << le_r_plot << "'\" " 
    << "-e \"le_t_plot='"    << le_t_plot << "'\" " 
    << "-e \"gt_traj_file='" << gt_filename << "'\" "
    << "-e \"ev_traj_file='" << traj_filename << "'\" "
    << "-e \"traj_xy_plot='" << traj_xy_plot << "'\" "
    << "-e \"traj_yz_plot='" << traj_yz_plot << "'\" "
    << "-e \"traj_xz_plot='" << traj_xz_plot << "'\" "
    << make_plots;
  log << "GNUPLOT_COMMAND: " <<   gnuplot_command.str() << endl;
  int result=system(gnuplot_command.str().c_str());
  if (result!=0) {
    log << "Error in plotting" << endl;
  }
  log << "EV Raw filename  [" << ev_raw_filename << "] END" <<  endl << endl;
  return true;
}
