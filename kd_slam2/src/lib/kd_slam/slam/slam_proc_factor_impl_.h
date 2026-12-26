#pragma once
#include "kd_slam/map/multiview_icp_factor_.h"
#include "kd_slam/map/multiview_cticp_factor_.h"
#include "kd_slam/map/map_impl_.h"
#include <Eigen/Eigenvalues>
namespace kd_slam {
  namespace slam {
    using namespace kd_slam::frame;

    template <typename T_>
    typename SLAMProc_<T_>::PGOFactorPtr
    SLAMProc_<T_>::makeFactor(const Match& match,
                              KDFactorType ft) {
      using namespace std;
      // sanity check
      auto f_from=_map->frame(match.fixed_frame->ref());
      auto f_to=_map->frame(match.moving_frame->ref());
      if (! f_from) {
        cerr<< __PRETTY_FUNCTION__ << "frame " << match.fixed_frame->ref() << " not in graph" << endl;
        throw std::runtime_error("male");
      }
      if (! f_to) {
        cerr<< __PRETTY_FUNCTION__ << "frame " << match.moving_frame->ref() << " not in graph" << endl;
        throw std::runtime_error("male");
      }
      // [cl/gg] er fattore e' quello der solver: se fa subito shared e se riempie, niente copie
      auto f = std::make_shared<PGOFactor>();
      f->setVariableId(0, match.fixed_frame->ref());
      f->setVariableId(1, match.moving_frame->ref());
      f->setMeasurement(match.pose);
      f->Z_to_from     = f->measurement().inverse();
      f->setInformationMatrix(match.omega);
      f->omega_to_from = GeometryTraits::transformOmega(f->informationMatrix(), f->measurement());
      f->det_from_to   = f->informationMatrix().determinant();
      f->det_to_from   = f->omega_to_from.determinant();
      f->trans_lambda_min = match.trans_lambda_min;
      f->stats         = match.stats;
      f->coverage      = match.coverage;
      f->type          = ft;
      return f;
    }

    template <typename T_>
    typename SLAMProc_<T_>::PGOFactorPtr
    SLAMProc_<T_>::makeFactor(FramePtr& from,
                              FramePtr& to,
                              KDFactorType ft,
                              bool force,
                              const IsometryType& prior_ref,
                              const IsometryType& prior_z,
                              const PoseHessianType& prior_omega)
    {
      Match m(from, to, from->estimate().inverse()*to->estimate());
      _local_aligner->setPosePrior(prior_ref,
                                   prior_z,
                                   prior_omega);

      m.rematch(*_local_aligner, factorThresholds(), ft, true);
      _local_aligner->setPosePrior(IsometryType::Identity(),
                                   IsometryType::Identity(),
                                   PoseHessianType::Zero());

      if (m.result != MatchOk) {
        if (ft==Odometry) {
          cerr << "track broken" << endl;
          cerr << m << endl;
          cerr << "hessian: " << _local_aligner->getPoseHessian() << endl;
        }
        if (!force)
          return nullptr;
        m.omega = _local_aligner->getPoseHessian();
        if (! m.omega.allFinite()) {
          m.omega.setIdentity();
          m.trans_lambda_min=0;
          cerr << "illegal factor, NAN" << endl;
        }
        
        Eigen::SelfAdjointEigenSolver<PoseHessianType> eig;
        eig.compute(m.omega);
        if (eig.eigenvalues()(0)<=0) {
          cerr << "negative omega!" << endl;
          m.omega.setIdentity();
          m.trans_lambda_min=0;
        }

      }
      return makeFactor(m, ft);
    }


    
    template <typename T_>
    bool SLAMProc_<T_>::addFactor(PGOFactorPtr f) {
      bool result = _map->addFactor(f);
      if (! result)
        return result;
      if (_solver) {
        f->compute(true, true);
        _pending_chi2+=f->srrg2_solver::FactorBase::stats().chi;  // [cl/gg] er campo KD stats (ICP) nasconne stats() der solver
        _need_optimize |= (f->type != Odometry);
      }
      pushEvent(std::make_shared<EventFactorAdded>(_floating_frame->ts(),
                                                   f->fromRef(),
                                                   f->toRef(),
                                                   f->measurement(),
                                                   f->informationMatrix(),
                                                   f->stats,
                                                   f->type,
                                                   (size_t)f.get()));
      // std::cerr << "Add Factor, type: " << KDFactorTypeStr[f->type] << " | Omega det: " << f->informationMatrix().inverse().template block<3,3>(0,0).determinant() << endl;
      return result;
    }
    

  }
}// kd_slam::slam
