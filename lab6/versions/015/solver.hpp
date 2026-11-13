#pragma once
#include <opengv/types.hpp>
#include <opengv/sac/Ransac.hpp>
#include <opengv/relative_pose/CentralRelativeAdapter.hpp>
#include <opengv/point_cloud/PointCloudAdapter.hpp>
#include <opengv/sac_problems/relative_pose/CentralRelativePoseSacProblem.hpp>
#include <opengv/sac_problems/relative_pose/TranslationOnlySacProblem.hpp>
#include <opengv/sac_problems/point_cloud/PointCloudSacProblem.hpp>
#include <memory>
#include <stdexcept>
#include <cmath>
#include "eightpoint_refit.hpp"

namespace lab6 {
struct Result {
  opengv::transformation_t T,raw_T;
  std::vector<int> inliers;
  int iterations=0,sample_size=0;
};
template<class Problem> Result consensus(std::shared_ptr<Problem> problem,double threshold,bool refine=true) {
  opengv::sac::Ransac<Problem> r;
  r.sac_model_=problem;r.threshold_=threshold;r.max_iterations_=2000;r.probability_=0.999;
  if(!r.computeModel() || r.inliers_.size()<size_t(problem->getSampleSize()))
    throw std::runtime_error("RANSAC did not obtain enough inliers");
  Result out;out.T=r.model_coefficients_;out.raw_T=out.T;out.inliers=r.inliers_;out.iterations=r.iterations_;
  if(refine) {
    problem->optimizeModelCoefficients(r.inliers_,out.raw_T,out.T);
    std::vector<double> distances;
    problem->selectWithinDistance(out.T,threshold,out.inliers,distances);
    if(out.inliers.size()<size_t(problem->getSampleSize()))throw std::runtime_error("Refinement lost consensus");
  }
  out.sample_size=problem->getSampleSize();
  if(!out.T.allFinite())throw std::runtime_error("Non-finite model");
  return out;
}
// Convention: point1 = R12 * point2 + t12. Inputs must be calibrated unit rays.
inline Result relative(const opengv::bearingVectors_t& b1,const opengv::bearingVectors_t& b2,
    int method,const opengv::rotation_t& known_R,double threshold=1e-5) {
  if(b1.size()!=b2.size())throw std::runtime_error("Correspondence size mismatch");
  opengv::relative_pose::CentralRelativeAdapter a(b1,b2);
  if(method==2) {
    if(b1.size()<2)throw std::runtime_error("2pt needs >=2 matches");
    a.setR12(known_R);
    using P=opengv::sac_problems::relative_pose::TranslationOnlySacProblem;
    // Do not use OpenGV's unconstrained nonlinear optimizer here: it would free known R.
    return consensus(std::make_shared<P>(a,false),threshold,false);
  }
  using P=opengv::sac_problems::relative_pose::CentralRelativePoseSacProblem;
  if(method!=0 && method!=1)throw std::runtime_error("Unknown relative method");
  auto problem=std::make_shared<P>(a,method==0?P::NISTER:P::EIGHTPT,false);
  if(b1.size()<size_t(problem->getSampleSize()))throw std::runtime_error("Insufficient RANSAC sample size");
  auto out=consensus(problem,threshold);
  if(method==1) {
    auto candidate=eightPointRefit(b1,b2,out.inliers,threshold);
    std::vector<int> all(b1.size());for(size_t i=0;i<all.size();++i)all[i]=i;
    auto cost=[&](const opengv::transformation_t& T) {
      std::vector<double> distances;problem->getSelectedDistancesToModel(T,all,distances);
      double score=0;for(double d:distances)score+=std::min(std::max(d,0.),threshold);
      return T.allFinite()?score:std::numeric_limits<double>::infinity();
    };
    // Compare on every input bearing, never select using the supplied ground truth.
    if(cost(candidate)<cost(out.T)) {
      std::vector<int> ids;std::vector<double> distances;
      problem->selectWithinDistance(candidate,threshold,ids,distances);
      if(ids.size()>=size_t(problem->getSampleSize())){out.T=candidate;out.inliers=ids;}
    }
  }
  return out;
}
inline Result cloud(const opengv::points_t& p1,const opengv::points_t& p2,double distance_m=0.03) {
  if(p1.size()!=p2.size() || p1.size()<3)throw std::runtime_error("Arun needs >=3 paired points");
  opengv::point_cloud::PointCloudAdapter a(p1,p2);
  using P=opengv::sac_problems::point_cloud::PointCloudSacProblem;
  return consensus(std::make_shared<P>(a,false),distance_m);
}
struct Error {double rotation_chordal,rotation_rad,translation;};
inline Error error(const opengv::transformation_t& truth,const opengv::transformation_t& estimate,bool normalize_t) {
  Eigen::Matrix3d R=truth.block<3,3>(0,0),Re=estimate.block<3,3>(0,0);
  Eigen::Vector3d t=truth.col(3),te=estimate.col(3);
  if(normalize_t) {
    if(t.norm()<1e-9 || te.norm()<1e-9)throw std::runtime_error("Translation direction undefined for zero baseline");
    t.normalize();te.normalize();
  }
  double c=((R.transpose()*Re).trace()-1.)/2.;c=std::max(-1.,std::min(1.,c));
  return {(R-Re).norm(),std::acos(c),(t-te).norm()};
}
}
