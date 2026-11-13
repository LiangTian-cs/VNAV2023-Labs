#pragma once
#include <opengv/triangulation/methods.hpp>
#include <algorithm>
#include <limits>
#include <vector>
namespace lab6 {
struct ModelQuality {
  double capped_cost=std::numeric_limits<double>::infinity();
  double median_parallax_rad=0,median_residual=0,p95_residual=0;
  int positive=0,support=0,invalid=0;
};
inline double percentile(std::vector<double> v,double p) {
  if(v.empty())return 0;
  std::sort(v.begin(),v.end());return v[size_t(p*(v.size()-1))];
}
inline ModelQuality quality(const opengv::transformation_t& T,
    const opengv::bearingVectors_t& a,const opengv::bearingVectors_t& b,
    const std::vector<int>& support,double threshold) {
  ModelQuality out;out.support=support.size();
  if(!T.allFinite()||T.col(3).norm()<1e-12)return out;
  auto R=T.block<3,3>(0,0);auto t=T.col(3);
  opengv::relative_pose::CentralRelativeAdapter adapter(a,b);adapter.setR12(R);adapter.sett12(t);
  std::vector<double> residuals(a.size()),parallax,supported;double cost=0;
  for(size_t i=0;i<a.size();++i) {
    Eigen::Vector3d p=opengv::triangulation::triangulate2(adapter,i),q=R.transpose()*(p-t);
    double d=std::numeric_limits<double>::infinity();
    if(p.allFinite()&&q.allFinite()&&p.norm()>1e-12&&q.norm()>1e-12)
      d=std::max(0.,2.-a[i].dot(p.normalized())-b[i].dot(q.normalized()));
    else ++out.invalid;
    residuals[i]=d;cost+=std::min(d,threshold);
  }
  for(int i:support) {
    Eigen::Vector3d p=opengv::triangulation::triangulate2(adapter,i),q=R.transpose()*(p-t);
    if(p.allFinite()&&q.allFinite()&&p.dot(a[i])>0&&q.dot(b[i])>0)++out.positive;
    supported.push_back(residuals[i]);
    parallax.push_back(std::acos(std::max(-1.,std::min(1.,a[i].dot(R*b[i])))));
  }
  out.capped_cost=cost/std::max<size_t>(a.size(),1);
  out.median_parallax_rad=percentile(parallax,.5);
  out.median_residual=percentile(supported,.5);out.p95_residual=percentile(supported,.95);
  return out;
}
}
