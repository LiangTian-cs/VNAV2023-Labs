#pragma once
#include <opencv2/video/tracking.hpp>
// SIFT establishes identity; LK refines coordinates, never uses depth or ground truth.
inline void refineMatches(const cv::Mat& a,const cv::Mat& b,
    std::vector<cv::Point2f>& p,std::vector<cv::Point2f>& q) {
  if(p.empty())return;
  auto forward=q,back=p;
  std::vector<unsigned char> ok,ok_back;std::vector<float> error,error_back;
  cv::TermCriteria criteria(cv::TermCriteria::COUNT|cv::TermCriteria::EPS,40,.001);
  cv::calcOpticalFlowPyrLK(a,b,p,forward,ok,error,cv::Size(21,21),3,criteria,cv::OPTFLOW_USE_INITIAL_FLOW);
  cv::calcOpticalFlowPyrLK(b,a,forward,back,ok_back,error_back,cv::Size(21,21),3,criteria,cv::OPTFLOW_USE_INITIAL_FLOW);
  std::vector<cv::Point2f> source,target;
  for(size_t i=0;i<p.size();++i) {
    if(ok[i]&&ok_back[i]&&cv::norm(back[i]-p[i])<.5&&cv::norm(forward[i]-q[i])<2.
       &&forward[i].x>=0&&forward[i].y>=0&&forward[i].x<b.cols&&forward[i].y<b.rows) {
      source.push_back(p[i]);target.push_back(forward[i]);
    }
  }
  p.swap(source);q.swap(target);
}
