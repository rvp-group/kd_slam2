#pragma once
#include "map_common.h"
#include "kd_slam/tree/tree_.h"
#include "kd_slam/event/event.h"
#include "kd_slam/icp/icp_stats_.h" 
#include <map>
#include <vector>
#include <iomanip>
namespace kd_slam {
  namespace map {
    using namespace event;
    

    // spawned when a new frame enters the game
    // it carries the geometry of the floating tree
    // The key of a frame its the cloud count, that always increases
    // subsequent FrameAdded to the same key cause the overwrite of the data
    // and the reparenting to  the kf_ref  if > -1
    enum FrameAddedReason {FrameAddedPlaceholder, FrameAddedCloud, FrameAddedDeskew, FrameAddedReplay,FrameAddedMop};
    template <typename NodeType_>
    struct EventFrameAdded_: public EventBase {
      using NodeType     = NodeType_;
      using VectorType   = typename NodeType_::VectorType;
      using IsometryType = typename NodeType_::IsometryType;
      using TreeBaseType = Tree_<NodeType>;
      using TreeBasePtr  = std::shared_ptr<TreeBaseType>;
      using VPoint       = typename TreeBaseType::VPoint;
      EventFrameAdded_(double ts_,
                       int count_,
                       int kf_ref_,
                       const typename NodeType::IsometryType& pose_in_kf_,
                       const std::vector<VPoint>& vpoints_,
                       FrameAddedReason reason_,
                       VectorType eigenvalues_,
                       const std::string& topic_ = {},
                       uint64_t bag_offset_ = 0,
                       uint64_t stamp_ns_ = 0):
        EventBase(ts_),
        kf_ref(kf_ref_),
        count(count_),
        pose_in_kf(pose_in_kf_),
        vpoints(vpoints_),
        reason(reason_),
        eigenvalues(eigenvalues_),
        topic(topic_),
        bag_offset(bag_offset_),
        stamp_ns(stamp_ns_){}
      int kf_ref;
      int count;
      IsometryType pose_in_kf;
      std::vector<VPoint> vpoints;
      FrameAddedReason reason;
      VectorType eigenvalues;
      std::string topic;
      uint64_t bag_offset = 0;
      uint64_t stamp_ns = 0;
      void print(std::ostream& os) const override {
        using namespace std;
        os << "[FRAME] | ts: " << fixed << setprecision(3) << this->ts
           << " cnt:" << count
           << " kf_ref: " << kf_ref
           << " ev [" << eigenvalues.transpose() << "]";
      }
      
      virtual TreeBasePtr getTree() { return _tree; }
      virtual void setTree(TreeBasePtr t) {_tree=t;}
      TreeBasePtr _tree;
    };

    // spawned when a new frame enters the game
    // it carries the geometry of the floating tree
    // The key of a frame its the cloud count, that always increases
    // subsequent FrameAdded to the same key cause the overwrite of the data
    // and the reparenting to  the kf_ref  if > -1
    template <typename NodeType_>
    struct EventKeyframeAdded_: public EventBase {
      using NodeType     = NodeType_;
      using Scalar       = typename NodeType::Scalar;
      using IsometryType = typename NodeType::IsometryType;
      using ICPStats     = typename kd_slam::icp::ICPStats_<Scalar>;
      EventKeyframeAdded_(double ts_,
                          int kf_ref_,
                          int count_,
                          const IsometryType& pose_global_,
                          const ICPStats& stats_):
        EventBase(ts_),
        kf_ref(kf_ref_),
        count(count_),
        pose_global(pose_global_),
        stats(stats_){}
      int kf_ref;
      int count;
      IsometryType pose_global;
      ICPStats stats;
      void print(std::ostream& os) const override {
        using namespace std;
        int num_leaves=stats.num_inliers+stats.num_outliers+stats.num_bad;
        Scalar inlier_frac=(Scalar)stats.num_inliers/(Scalar)num_leaves;
        os << "[KEYFRAME] |:" << fixed << setprecision(3) << this->ts
           << " count: " << count
           << " new_ref: " << kf_ref
           << " PiW: " << pose_global.translation().transpose()
           << " inl: " << stats.num_inliers << "/" << num_leaves
           << " (" << fixed << setprecision(1) << inlier_frac * 100.f << "%)"
           << " chik: " << stats.chi2_kernelized
           << endl;
      }
    };

    template <typename NodeType_>
    struct EventOdometry_: public EventBase {
      using NodeType     = NodeType_;
      using Scalar       = typename NodeType::Scalar;
      using IsometryType = typename NodeType::IsometryType;
      using ICPStats     = typename kd_slam::icp::ICPStats_<Scalar>;
      using VelocityVectorType = typename NodeType::Traits::GeometryTraits::VelocityVectorType;
      EventOdometry_(double ts_,
                     int kf_ref_,
                     KDFactorType type_,
                     const IsometryType& pose_in_kf_,
                     const IsometryType& pose_global_,
                     const ICPStats& stats_,
                     const Scalar coverage_,
                     const Scalar overlap_,
                     const std::vector<ICPStats>& moving_stats_=std::vector<ICPStats>()):
        EventBase(ts_),
        kf_ref(kf_ref_),
        type(type_),
        pose_in_kf(pose_in_kf_),
        pose_global(pose_global_),
        stats(stats_),
        coverage(coverage_),
        overlap(overlap_),
        moving_stats(moving_stats_){}

      int kf_ref=-1;
      KDFactorType type;
      IsometryType pose_in_kf;
      IsometryType pose_global;
      ICPStats stats;
      Scalar   coverage;
      Scalar   overlap;
 
      std::vector<ICPStats> moving_stats;
      void print(std::ostream& os) const override {
        using namespace std;
        os << "[ODOMETRY] |:" << fixed << setprecision(3)
           << " PiK: " << pose_in_kf.translation().transpose()
           << " PiW: " << pose_global.translation().transpose()
           << " inl: " << stats.inlierRatio()
           << " cvr: " << coverage
           << " ovp: " << overlap
           << " chik: " << stats.chi2_kernelized;

      }
    };

    template <typename NodeType_>
    struct EventVelocity_: public EventBase {
      using NodeType     = NodeType_;
      using Scalar       = typename NodeType::Scalar;
      using IsometryType = typename NodeType::IsometryType;
      using ICPStats     = typename kd_slam::icp::ICPStats_<Scalar>;
      using VelocityVectorType = typename NodeType::Traits::GeometryTraits::VelocityVectorType;
      // Predicted: from the motion model, applied to the cloud before alignment
      // Correction: estimated by CT-ICP on the cloud already deskewed with the prediction
      enum Kind {Predicted, Correction};
      EventVelocity_(double ts_,
                     int count_,
                     VelocityVectorType vel,
                     Kind kind_=Predicted):
        EventBase(ts_),
        count(count_),
        velocity(vel),
        kind(kind_){}
      int count=-1;
      VelocityVectorType velocity = VelocityVectorType::Zero();
      Kind kind=Predicted;
      void print(std::ostream& os) const override {
        using namespace std;
        os << (kind==Predicted ? "[VEL pred] |" : "[VEL corr] |")
           << fixed << setprecision(3) << velocity.transpose();
      }
    };

    struct EventFrameProcessed: public EventBase {
      KDStatus   status;
      double       t_align = 0;
      double       t_prop  = 0;
      double       t_loop  = 0;
      double       t_rel   = 0;
      double       t_opt   = 0;
      double       pending_chi = 0;
      size_t       n_voxels = 0;
      EventFrameProcessed(KDStatus st, double ta, double tp, double tl, double tr, double to=0, double pchi=0, double ts_=0, size_t nvox=0):
        EventBase(ts_),
        status(st),
        t_align(ta),
        t_prop(tp),
        t_loop(tl),
        t_rel(tr),
        t_opt(to),
        pending_chi(pchi),
        n_voxels(nvox){}

      void print(std::ostream& os) const override {
        using namespace std;
        os << "[PROC] | ts:" << fixed << setprecision(3) << this->ts
           << " status: " << KDStatusStr[status]
           << " ta: " << setprecision(1) << t_align
           << " tp: " << t_prop
           << " tl: " << t_loop
           << " tr: " << t_rel
           << " to: " << t_opt
           << " pchi: " << pending_chi
           << " nvox: " << n_voxels;
      }
    };

    struct EventFactorChanged: public event::EventBase {
      size_t key;
      bool enabled;
      EventFactorChanged(size_t k, bool e): key(k), enabled(e){}
      void print(std::ostream& os) const override {
        using namespace std;
        os << "[FAC_CH] | key: " << key << " status: " << enabled;
      }
    };
    
    template <typename NodeType_>
    struct EventFactorAdded_: public EventBase {
      using NodeType        = NodeType_;
      using Scalar          = typename NodeType::Scalar;
      using ICPStats        = typename kd_slam::icp::ICPStats_<Scalar>;
      using IsometryType    = typename NodeType::IsometryType;
      using PoseHessianType = typename NodeType::PoseHessianType;

      ICPStats stats;
      int from_ref=1;
      int to_ref=-1;
      IsometryType Z_from_to=IsometryType::Identity();
      PoseHessianType omega_from_to=PoseHessianType::Zero();
      KDFactorType type=Odometry;
      size_t key;
      bool is_enabled=true;
      EventFactorAdded_(double ts_,
                        int f_ref,
                        int t_ref,
                        const IsometryType& Z_f_t,
                        const PoseHessianType& om_f_t,
                        const ICPStats& sta,
                        KDFactorType ty,
                        size_t k): 
        EventBase(ts_)
      {
        from_ref=f_ref;
        to_ref=t_ref;
        Z_from_to=Z_f_t;
        omega_from_to=om_f_t;
        stats=sta;
        type =ty;
        key = k;
      }

      void print(std::ostream& os) const override {
        os << "[FACTOR] | type:" << KDFactorTypeStr[type] << " from: "<< from_ref << " to: " << to_ref << "[ ";
        for (int i=0; i<PoseHessianType::RowsAtCompileTime; ++i)
          os << omega_from_to(i,i) << " ";
        os << "]";
      }
    };

    
    template <typename NodeType_>
    struct EventPGOOptimized_: public EventBase {
      using NodeType     = NodeType_;
      using IsometryType = typename NodeType::IsometryType;
      std::map<int, IsometryType> poses_after;
      std::string message;
      EventPGOOptimized_(double ts_, std::map<int, IsometryType> poses, const std::string& msg=""):
        EventBase(ts_),
        poses_after(std::move(poses)),
        message(msg)
      {}
      void print(std::ostream& os) const override {
        os << "[PGO_OPT] num_poses: " << poses_after.size();
      }
    };

    struct EventLoopSearch: public EventBase {
      using Scalar   = typename LoopMatch::Scalar;
      EventLoopSearch(double ts_) :
        EventBase(ts_)
      {}
      
      void print(std::ostream& os) const override {
        os << "[LOOP_SRC] | lp_sp: " << matches.size();
      }
      std::vector<LoopMatch> matches;
    };

    struct EventRelocalize: public EventBase {
      std::vector<int> local_map_refs;
      std::vector<LoopMatch> matches; // one per candidate that passed the spatial gate
      EventRelocalize(double ts_):
        EventBase(ts_)
      {}
      void print(std::ostream& os) const override {
        os << "[RELOC] num_cand:" << local_map_refs.size();
      }
    };

    struct EventReset: public EventBase {
      EventReset(double ts_):
        EventBase(ts_)
      {}
      void print(std::ostream& os) const override {
        os << "[RESET] ts:" << ts;
      }
    };

    struct EventLoadTree: public EventBase{
      double       t_read = 0;
      double       t_vox  = 0;
      double       t_tree = 0;
      EventLoadTree(double t_read_, double t_vox_, double t_tree_, double ts_=0):
        EventBase(ts_),
        t_read(t_read_),
        t_vox(t_vox_),
        t_tree(t_tree_){
      }

      void print(std::ostream& os) const override {
        using namespace std;
        os << "[LOAD] | ts:" << fixed << setprecision(3) << this->ts
           << " tl:" << setprecision(1) << t_read
           << " tv:" << t_vox
           << " tt:" << t_tree;
      }
    };

    struct EventMop: public EventBase{
      double       t_proj_cloud = 0;
      double       t_proj_map  = 0;
      double       t_mop = 0;
      double       t_polish = 0;
      size_t       n_added=0;
      size_t       n_merged=0;
      size_t       n_replaced=0;
      size_t       n_map=0;
      size_t       n_true_replaced=0;
      EventMop(double t_proj_cloud_=0,
               double t_proj_map_=0,
               double t_mop_=0,
               double t_polish_=0,
               size_t n_added_=0,
               size_t n_merged_=0,
               size_t n_replaced_=0,
               size_t n_map_=0,
               size_t n_true_repl_=0,
               double ts_=0):
        EventBase(ts_),
        t_proj_cloud(t_proj_cloud_),
        t_proj_map(t_proj_map_),
        t_mop(t_mop_),
        t_polish(t_polish_),
        n_added(n_added_),
        n_merged(n_merged_),
        n_replaced(n_replaced_),
        n_map(n_map_),
        n_true_replaced(n_true_repl_){
      }

      void print(std::ostream& os) const override {
        using namespace std;
        os << "[MOP] | ts:" << fixed << setprecision(3) << this->ts
           << " tpc:" << setprecision(1) << t_proj_cloud
           << " tpm:" << t_proj_map
           << " tmop:" << t_mop
           << " tpol:" << t_polish
           << " nadd:" << n_added
           << " nmer:" << n_merged
           << " nrpl:" << n_replaced
           << " nmap:" << n_map
           << " nrep2:" << n_true_replaced;
      }
    };

  }
}
