#include "solver.hpp"
#include "refine_matches.hpp"
#include "sift_feature_tracker.h"
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <nav_msgs/Odometry.h>
#include <std_msgs/String.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <boost/bind/bind.hpp>
#include <fstream>
#include <sstream>
#include <iomanip>
#include <chrono>
double tick(){return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();}
class SiftAccess:public SiftFeatureTracker {
 public:using SiftFeatureTracker::detectKeypoints;using SiftFeatureTracker::describeKeypoints;using SiftFeatureTracker::matchDescriptors;
};
template<class Derived> void jsonMatrix(std::ostream& o,const Eigen::MatrixBase<Derived>& T) {
 o<<"[";for(int i=0;i<T.rows();++i)for(int j=0;j<T.cols();++j){if(i||j)o<<",";o<<T(i,j);}o<<"]";
}
using Policy=message_filters::sync_policies::ApproximateTime<sensor_msgs::Image,sensor_msgs::Image,nav_msgs::Odometry>;
class Frontend {
 ros::NodeHandle nh_{"~"};message_filters::Subscriber<sensor_msgs::Image> rgb_,depth_;
 message_filters::Subscriber<nav_msgs::Odometry> gt_;ros::Subscriber info_;ros::Publisher packet_;
 std::unique_ptr<message_filters::Synchronizer<Policy>> sync_;
 ros::Publisher demo_image_;
 SiftAccess sift_;cv::Mat K_,D_,prev_im_,prev_depth_;int width_=0,height_=0,frames_=0;
 cv::Ptr<cv::SIFT> fused_sift_=cv::SIFT::create();
 std::vector<cv::KeyPoint> previous_keypoints_;cv::Mat previous_descriptors_;
 Eigen::Matrix4d Tbc_,prev_WC_;ros::Time last_;std::ofstream metrics_[4];
 void emit(const std::string& s){std_msgs::String m;m.data=s;packet_.publish(m);}
 void info(const sensor_msgs::CameraInfoConstPtr& m) {
  if(m->K[0]<=0||m->K[4]<=0)return;
  K_=cv::Mat(3,3,CV_64F,const_cast<double*>(m->K.data())).clone();D_=m->D.empty()?cv::Mat::zeros(1,5,CV_64F):cv::Mat(m->D).clone();
  width_=m->width;height_=m->height;
 }
 void store(const cv::Mat& im,const cv::Mat& depth,const Eigen::Matrix4d& WC,ros::Time stamp) {
  im.copyTo(prev_im_);depth.copyTo(prev_depth_);prev_WC_=WC;last_=stamp;++frames_;
 }
 static Eigen::Matrix4d worldBody(const nav_msgs::Odometry& o) {
  const auto&q=o.pose.pose.orientation;Eigen::Quaterniond quat(q.w,q.x,q.y,q.z);
  if(!quat.coeffs().allFinite()||quat.norm()<1e-9)throw std::runtime_error("Invalid GT orientation");
  Eigen::Matrix4d T=Eigen::Matrix4d::Identity();T.block<3,3>(0,0)=quat.normalized().toRotationMatrix();
  const auto&p=o.pose.pose.position;T.block<3,1>(0,3)=Eigen::Vector3d(p.x,p.y,p.z);
  if(!T.allFinite())throw std::runtime_error("Invalid GT position");return T;
 }
 void frames(const sensor_msgs::ImageConstPtr& rgb,const sensor_msgs::ImageConstPtr& dep,const nav_msgs::OdometryConstPtr& gt) {
  const auto stamp=rgb->header.stamp;
  const double callback_start=tick();
  try {
   if(K_.empty())throw std::runtime_error("No calibration");
   if(!last_.isZero()&&stamp<=last_)throw std::runtime_error("Nonmonotonic RGB stamp");
   auto im=cv_bridge::toCvShare(rgb,"mono8")->image;cv::Mat depth;
   if(dep->encoding=="32FC1")depth=cv_bridge::toCvShare(dep,"32FC1")->image;
   else if(dep->encoding=="16UC1")cv_bridge::toCvShare(dep,"16UC1")->image.convertTo(depth,CV_32F,.001);
   else throw std::runtime_error("Unsupported depth encoding");
   if(im.cols!=width_||im.rows!=height_||depth.size()!=im.size())throw std::runtime_error("Input dimensions differ");
   Eigen::Matrix4d WC=worldBody(*gt)*Tbc_;
   if(prev_im_.empty()) {
    store(im,depth,WC,stamp);emit("{\"stamp_ns\":"+std::to_string(stamp.toNSec())+",\"initialize\":true}");return;
   }
   const double feature_start=tick();
   std::vector<cv::KeyPoint> k1,k2;cv::Mat d1,d2;
   if(previous_descriptors_.empty())fused_sift_->detectAndCompute(prev_im_,cv::noArray(),k1,d1);
   else {k1=previous_keypoints_;d1=previous_descriptors_;}
   fused_sift_->detectAndCompute(im,cv::noArray(),k2,d2);
   const double feature_end=tick();
   std::vector<std::vector<cv::DMatch>> knn;std::vector<cv::DMatch> good;sift_.matchDescriptors(d1,d2,&knn,&good);
   if(good.empty())throw std::runtime_error("No SIFT matches");
   std::vector<cv::Point2f> p,q,u,v;for(const auto&m:good){p.push_back(k1[m.queryIdx].pt);q.push_back(k2[m.trainIdx].pt);}
   refineMatches(prev_im_,im,p,q);cv::undistortPoints(p,u,K_,D_);cv::undistortPoints(q,v,K_,D_);
   opengv::bearingVectors_t b1,b2;opengv::points_t c1,c2;
   for(size_t i=0;i<p.size();++i) {
    Eigen::Vector3d a(u[i].x,u[i].y,1),b(v[i].x,v[i].y,1);b1.push_back(a.normalized());b2.push_back(b.normalized());
    float z1=prev_depth_.at<float>(int(p[i].y),int(p[i].x)),z2=depth.at<float>(int(q[i].y),int(q[i].x));
    if(std::isfinite(z1)&&std::isfinite(z2)&&z1>0&&z2>0&&z1<100&&z2<100){c1.push_back(a*z1);c2.push_back(b*z2);}
   }
   Eigen::Matrix4d truth=prev_WC_.inverse()*WC;double baseline=truth.block<3,1>(0,3).norm();
   const double matching_end=tick();
   lab6::Result results[4];bool valid[4]={};
   for(int method=0;method<2;++method) {
    try {
     results[method]=lab6::relative(b1,b2,method,Eigen::Matrix3d::Identity());valid[method]=true;
     auto e=lab6::error(truth.block<3,4>(0,0),results[method].T,method<3);
     metrics_[method]<<stamp.toNSec()<<","<<e.rotation_chordal<<","<<e.rotation_rad<<","<<e.translation<<","<<baseline<<","<<results[method].inliers.size()<<std::endl;
    }catch(const std::exception&e){ROS_WARN_STREAM("Legacy "<<method<<": "<<e.what());}
   }
   const double legacy_end=tick();
   if(demo_image_.getNumSubscribers()>0) {
    cv::Mat overlay;cv::cvtColor(im,overlay,cv::COLOR_GRAY2BGR);
    for(size_t i=0;i<p.size();++i) {
     cv::line(overlay,p[i],q[i],cv::Scalar(255,210,0),1,cv::LINE_AA);
     cv::circle(overlay,q[i],2,cv::Scalar(0,230,0),-1,cv::LINE_AA);
    }
    cv::putText(overlay,"SIFT correspondences: "+std::to_string(b1.size()),cv::Point(12,25),
        cv::FONT_HERSHEY_SIMPLEX,.6,cv::Scalar(255,255,255),1,cv::LINE_AA);
    demo_image_.publish(cv_bridge::CvImage(rgb->header,"bgr8",overlay).toImageMsg());
   }
   std::ostringstream out;out<<std::setprecision(17)<<"{\"stamp_ns\":"<<stamp.toNSec()<<",\"previous_stamp_ns\":"<<last_.toNSec()<<",\"initialize\":false,\"seed\":"<<20261027+frames_-1;
   out<<",\"profile\":{\"frontend_start\":"<<callback_start<<",\"frontend_compute_done\":"<<legacy_end<<",\"sift_s\":"<<feature_end-feature_start<<",\"match_s\":"<<matching_end-feature_end<<",\"legacy_s\":"<<legacy_end-matching_end<<",\"frontend_s\":"<<legacy_end-callback_start<<"}";
   out<<",\"K\":[";for(int i=0;i<9;++i){if(i)out<<",";out<<K_.at<double>(i/3,i%3);}out<<"],\"rays\":[";
   for(size_t i=0;i<b1.size();++i){if(i)out<<",";out<<"["<<b1[i].x()<<","<<b1[i].y()<<","<<b1[i].z()<<","<<b2[i].x()<<","<<b2[i].y()<<","<<b2[i].z()<<"]";}out<<"]";
   out<<",\"legacy\":[";for(int m=0;m<4;++m){if(m)out<<",";if(valid[m])jsonMatrix(out,results[m].T);else out<<"null";}out<<"]";
   out<<",\"previous_world_camera\":";jsonMatrix(out,prev_WC_);
   out<<",\"truth_relative\":";jsonMatrix(out,truth.block<3,4>(0,0));
   out<<",\"world_frame_id\":"<<std::quoted(gt->header.frame_id)<<",\"raw_matches\":"<<good.size()<<",\"refined_matches\":"<<b1.size()<<",\"valid_depth_pairs\":"<<c1.size()<<"}";
   previous_keypoints_=std::move(k2);previous_descriptors_=d2;
   store(im,depth,WC,stamp);emit(out.str());
  }catch(const std::exception&e) {
   std::ostringstream out;out<<"{\"stamp_ns\":"<<stamp.toNSec()<<",\"error\":"<<std::quoted(e.what())<<"}";emit(out.str());
  }
 }
 public:
 Frontend() {
  std::vector<double> values;if(!nh_.getParam("T_body_camera",values)||values.size()!=16)throw std::runtime_error("Explicit T_body_camera required");
  for(int i=0;i<16;++i)Tbc_(i/4,i%4)=values[i];
  auto R=Tbc_.block<3,3>(0,0);if((R.transpose()*R-Eigen::Matrix3d::Identity()).norm()>1e-6||std::abs(R.determinant()-1)>1e-6)throw std::runtime_error("Invalid extrinsic");
  std::string out;if(!nh_.getParam("output_dir",out))throw std::runtime_error("Output dir required");
  for(int m=0;m<4;++m){metrics_[m].open(out+"/legacy_"+std::to_string(m)+".csv");if(!metrics_[m])throw std::runtime_error("Output not writable");metrics_[m]<<"stamp_ns,rotation_chordal,rotation_rad,translation_error,baseline_m,inliers\n"<<std::setprecision(17);}
  packet_=nh_.advertise<std_msgs::String>("packet",32);
  demo_image_=nh_.advertise<sensor_msgs::Image>("demo_image",1);
  info_=nh_.subscribe("camera_info",1,&Frontend::info,this);
  rgb_.subscribe(nh_,"rgb",32,ros::TransportHints().tcpNoDelay());depth_.subscribe(nh_,"depth",32,ros::TransportHints().tcpNoDelay());gt_.subscribe(nh_,"ground_truth",32,ros::TransportHints().tcpNoDelay());
  sync_.reset(new message_filters::Synchronizer<Policy>(Policy(64),rgb_,depth_,gt_));sync_->setMaxIntervalDuration(ros::Duration(.02));
  sync_->registerCallback(boost::bind(&Frontend::frames,this,boost::placeholders::_1,boost::placeholders::_2,boost::placeholders::_3));
 }
};
int main(int argc,char**argv) {
 ros::init(argc,argv,"shared_frontend");cv::setNumThreads(8);cv::setRNGSeed(20261022);
 try{Frontend node;ros::spin();}catch(const std::exception&e){ROS_FATAL_STREAM(e.what());return 1;}
}
