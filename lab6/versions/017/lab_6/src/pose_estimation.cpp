#include "solver.hpp"
#include "refine_matches.hpp"
#include "sift_feature_tracker.h"
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <nav_msgs/Odometry.h>
#include <geometry_msgs/PoseStamped.h>
#include <std_msgs/String.h>
#include <cv_bridge/cv_bridge.h>
#include <opencv2/calib3d.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <boost/bind/bind.hpp>
#include <fstream>
#include <iomanip>

class SiftAccess:public SiftFeatureTracker {
 public:
  using SiftFeatureTracker::detectKeypoints;
  using SiftFeatureTracker::describeKeypoints;
  using SiftFeatureTracker::matchDescriptors;
};
using Policy=message_filters::sync_policies::ApproximateTime<sensor_msgs::Image,sensor_msgs::Image,nav_msgs::Odometry>;
class PoseNode {
  ros::NodeHandle nh_{"~"};
  message_filters::Subscriber<sensor_msgs::Image> rgb_,depth_;
  message_filters::Subscriber<nav_msgs::Odometry> gt_;
  std::unique_ptr<message_filters::Synchronizer<Policy>> sync_;
  ros::Subscriber info_;
  ros::Publisher pose_,relative_,status_;
  SiftAccess sift_;
  cv::Mat K_,D_,prev_im_,prev_depth_;
  Eigen::Matrix4d Tbc_=Eigen::Matrix4d::Identity(),prev_WC_;
  ros::Time last_;
  int method_=0,width_=0,height_=0,frames_=0;
  bool gt_scale_=true;
  std::ofstream metrics_,events_;
  void event(ros::Time stamp,const std::string& s) {
    events_<<stamp.toNSec()<<","<<s<<","<<frames_<<std::endl;
    std_msgs::String out;out.data="{\"stamp_ns\":"+std::to_string(stamp.toNSec())+",\"event\":\""+s+"\",\"frames\":"+std::to_string(frames_)+"}";status_.publish(out);
  }
  void info(const sensor_msgs::CameraInfoConstPtr& m) {
    if(m->K[0]<=0 || m->K[4]<=0)return;
    K_=cv::Mat(3,3,CV_64F,const_cast<double*>(m->K.data())).clone();
    D_=m->D.empty()?cv::Mat::zeros(1,5,CV_64F):cv::Mat(m->D).clone();
    width_=m->width;height_=m->height;
  }
  static Eigen::Matrix4d worldBody(const nav_msgs::Odometry& o) {
    const auto& q=o.pose.pose.orientation;Eigen::Quaterniond quat(q.w,q.x,q.y,q.z);
    if(!quat.coeffs().allFinite() || quat.norm()<1e-9)throw std::runtime_error("Invalid GT quaternion");
    Eigen::Matrix4d T=Eigen::Matrix4d::Identity();T.block<3,3>(0,0)=quat.normalized().toRotationMatrix();
    const auto& p=o.pose.pose.position;T.block<3,1>(0,3)=Eigen::Vector3d(p.x,p.y,p.z);
    if(!T.allFinite())throw std::runtime_error("Invalid GT position");return T;
  }
  static geometry_msgs::PoseStamped message(const Eigen::Matrix4d& T,ros::Time stamp,const std::string& frame) {
    geometry_msgs::PoseStamped m;m.header.stamp=stamp;m.header.frame_id=frame;
    m.pose.position.x=T(0,3);m.pose.position.y=T(1,3);m.pose.position.z=T(2,3);
    Eigen::Quaterniond q(T.block<3,3>(0,0));q.normalize();m.pose.orientation.w=q.w();m.pose.orientation.x=q.x();m.pose.orientation.y=q.y();m.pose.orientation.z=q.z();return m;
  }
  void store(const cv::Mat& im,const cv::Mat& depth,const Eigen::Matrix4d& WC,ros::Time stamp) {
    im.copyTo(prev_im_);depth.copyTo(prev_depth_);prev_WC_=WC;last_=stamp;++frames_;
  }
  void calibrateKeypoints(const std::vector<cv::Point2f>& p,const std::vector<cv::Point2f>& q,
      std::vector<cv::Point2f>& u,std::vector<cv::Point2f>& v) const {
    cv::undistortPoints(p,u,K_,D_);cv::undistortPoints(q,v,K_,D_);
  }
  static lab6::Error evaluateRPE(const opengv::transformation_t& truth,
      const opengv::transformation_t& estimate,bool normalize_translation) {
    return lab6::error(truth,estimate,normalize_translation);
  }
  void cameraCallback(const sensor_msgs::ImageConstPtr&,const sensor_msgs::ImageConstPtr&,const nav_msgs::OdometryConstPtr&);
 public:
  PoseNode() {
    method_=nh_.param("method",0);gt_scale_=nh_.param("visualization_gt_scale",true);
    if(method_<0 || method_>3)throw std::runtime_error("method must be 0..3");
    std::vector<double> values;
    if(!nh_.getParam("T_body_camera",values)||values.size()!=16)throw std::runtime_error("Explicit 16-element ~T_body_camera required");
    for(int i=0;i<4;++i)for(int j=0;j<4;++j)Tbc_(i,j)=values[4*i+j];
    auto R=Tbc_.block<3,3>(0,0);
    if(!Tbc_.allFinite()||(R.transpose()*R-Eigen::Matrix3d::Identity()).norm()>1e-6 ||
       std::abs(R.determinant()-1)>1e-6 ||(Tbc_.row(3)-Eigen::RowVector4d(0,0,0,1)).norm()>1e-9)
      throw std::runtime_error("Invalid camera extrinsic");
    std::string out;nh_.getParam("output_dir",out);
    metrics_.open(out+"/rpe.csv");events_.open(out+"/events.csv");
    if(out.empty()||!metrics_||!events_)throw std::runtime_error("Writable output_dir required");
    metrics_<<"stamp_ns,method,matches,inliers,rotation_chordal,rotation_rad,translation_error,translation_is_direction,baseline_m,gt_visualization_scale\n";
    metrics_<<std::setprecision(17);events_<<"stamp_ns,event,frames\n";
    status_=nh_.advertise<std_msgs::String>("status",20);
    pose_=nh_.advertise<geometry_msgs::PoseStamped>("estimated_pose",10);
    relative_=nh_.advertise<geometry_msgs::PoseStamped>("relative_pose",10);
    info_=nh_.subscribe("camera_info",1,&PoseNode::info,this);
    rgb_.subscribe(nh_,"rgb",5);depth_.subscribe(nh_,"depth",5);gt_.subscribe(nh_,"ground_truth",5);
    sync_.reset(new message_filters::Synchronizer<Policy>(Policy(10),rgb_,depth_,gt_));
    sync_->setMaxIntervalDuration(ros::Duration(.02));
    sync_->registerCallback(boost::bind(&PoseNode::cameraCallback,this,boost::placeholders::_1,boost::placeholders::_2,boost::placeholders::_3));
  }
};
#include "camera_callback.inc"
