#pragma once
#include <opengv/triangulation/methods.hpp>
#include <limits>
namespace lab6 {
// Non-minimal normalized eight-point candidate, based only on RANSAC inliers.
inline opengv::transformation_t eightPointRefit(const opengv::bearingVectors_t& b1,
    const opengv::bearingVectors_t& b2,const std::vector<int>& ids,double threshold) {
  if(ids.size()<8)throw std::runtime_error("Eight-point refit needs >=8 inliers");
  Eigen::MatrixXd v[2];Eigen::Matrix3d H[2];
  for(int side=0;side<2;++side) {
    v[side].resize(ids.size(),3);const auto& b=side?b2:b1;
    for(size_t i=0;i<ids.size();++i) {
      if(std::abs(b[ids[i]].z())<1e-12)throw std::runtime_error("Non-pinhole bearing");
      v[side].row(i)=b[ids[i]]/b[ids[i]].z();
    }
    Eigen::Vector2d mean=v[side].leftCols(2).colwise().mean();double distance=0;
    for(size_t i=0;i<ids.size();++i)distance+=(v[side].row(i).head<2>().transpose()-mean).norm();
    distance/=ids.size();if(distance<1e-12)throw std::runtime_error("Degenerate image spread");
    double scale=std::sqrt(2.)/distance;
    H[side]<<scale,0,-scale*mean.x(),0,scale,-scale*mean.y(),0,0,1;
    v[side]=v[side]*H[side].transpose();
  }
  Eigen::MatrixXd A(ids.size(),9);
  for(size_t i=0;i<ids.size();++i)for(int r=0;r<3;++r)for(int c=0;c<3;++c)
    A(i,3*r+c)=v[0](i,r)*v[1](i,c);
  Eigen::JacobiSVD<Eigen::MatrixXd> linear(A,Eigen::ComputeFullV);
  Eigen::VectorXd x=linear.matrixV().col(8);
  Eigen::Matrix3d En;for(int r=0;r<3;++r)for(int c=0;c<3;++c)En(r,c)=x(3*r+c);
  Eigen::Matrix3d E=H[0].transpose()*En*H[1];
  Eigen::JacobiSVD<Eigen::Matrix3d> svd(E,Eigen::ComputeFullU|Eigen::ComputeFullV);
  Eigen::Matrix3d U=svd.matrixU(),V=svd.matrixV(),W;
  if(U.determinant()<0)U.col(2)*=-1;
  if(V.determinant()<0)V.col(2)*=-1;
  W<<0,-1,0,1,0,0,0,0,1;
  opengv::relative_pose::CentralRelativeAdapter adapter(b1,b2);
  opengv::transformation_t best;int bestPositive=-1;double bestCost=std::numeric_limits<double>::infinity();
  for(int rotation=0;rotation<2;++rotation)for(int sign:{-1,1}) {
    Eigen::Matrix3d middle=W;
    if(rotation)middle.transposeInPlace();
    Eigen::Matrix3d R=U*middle*V.transpose();Eigen::Vector3d t=sign*U.col(2);
    adapter.setR12(R);adapter.sett12(t);int positive=0;double cost=0;
    for(int i:ids) {
      Eigen::Vector3d p=opengv::triangulation::triangulate2(adapter,i),q=R.transpose()*(p-t);
      if(p.dot(b1[i])>0&&q.dot(b2[i])>0)++positive;
      double residual=2-b1[i].dot(p.normalized())-b2[i].dot(q.normalized());
      cost+=std::min(std::max(0.,residual),threshold);
    }
    if(positive>bestPositive||(positive==bestPositive&&cost<bestCost)) {
      bestPositive=positive;bestCost=cost;best.block<3,3>(0,0)=R;best.col(3)=t;
    }
  }
  return best;
}
}
