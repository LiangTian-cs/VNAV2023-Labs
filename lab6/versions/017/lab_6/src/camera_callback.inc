void PoseNode::cameraCallback(const sensor_msgs::ImageConstPtr& rgb,const sensor_msgs::ImageConstPtr& dep,
    const nav_msgs::OdometryConstPtr& odom) {
  const auto stamp=rgb->header.stamp;
  if(!last_.isZero()&&stamp<=last_){event(stamp,"REJECT_NONMONOTONIC");return;}
  if(K_.empty()){event(stamp,"REJECT_NO_CALIBRATION");return;}
  cv::Mat im,depth;Eigen::Matrix4d WC;
  try {
    im=cv_bridge::toCvShare(rgb,"mono8")->image;
    if(dep->encoding=="32FC1")depth=cv_bridge::toCvShare(dep,"32FC1")->image;
    else if(dep->encoding=="16UC1")cv_bridge::toCvShare(dep,"16UC1")->image.convertTo(depth,CV_32F,.001);
    else throw std::runtime_error("Depth must be 32FC1 meters or 16UC1 millimeters");
    if(im.empty()||im.cols!=width_||im.rows!=height_||depth.size()!=im.size())throw std::runtime_error("Input/calibration dimensions differ");
    if(method_==3 && cv::countNonZero((depth>0)&(depth<100))<3)throw std::runtime_error("No valid depth samples");
    WC=worldBody(*odom)*Tbc_;
  }catch(const std::exception& e){ROS_WARN_STREAM(e.what());event(stamp,"REJECT_INPUT");return;}
  if(prev_im_.empty()){store(im,depth,WC,stamp);event(stamp,"INITIALIZED");return;}
  try {
    std::vector<cv::KeyPoint> k1,k2;cv::Mat d1,d2;
    sift_.detectKeypoints(prev_im_,&k1);sift_.detectKeypoints(im,&k2);
    sift_.describeKeypoints(prev_im_,&k1,&d1);sift_.describeKeypoints(im,&k2,&d2);
    std::vector<std::vector<cv::DMatch>> knn;std::vector<cv::DMatch> good;
    sift_.matchDescriptors(d1,d2,&knn,&good);
    if(good.empty())throw std::runtime_error("No SIFT matches");
    std::vector<cv::Point2f> p,q,u,v;
    for(const auto& m:good){p.push_back(k1[m.queryIdx].pt);q.push_back(k2[m.trainIdx].pt);}
    refineMatches(prev_im_,im,p,q);
    calibrateKeypoints(p,q,u,v);
    opengv::bearingVectors_t b1,b2;opengv::points_t c1,c2;
    for(size_t i=0;i<p.size();++i){
      Eigen::Vector3d a(u[i].x,u[i].y,1),b(v[i].x,v[i].y,1);
      b1.push_back(a.normalized());b2.push_back(b.normalized());
      if(method_==3){
        float z1=prev_depth_.at<float>(int(p[i].y),int(p[i].x));
        float z2=depth.at<float>(int(q[i].y),int(q[i].x));
        if(std::isfinite(z1)&&std::isfinite(z2)&&z1>0&&z2>0&&z1<100&&z2<100){c1.push_back(a*z1);c2.push_back(b*z2);}
      }
    }
    Eigen::Matrix4d truth=prev_WC_.inverse()*WC;
    lab6::Result result=method_==3?lab6::cloud(c1,c2):lab6::relative(b1,b2,method_,truth.block<3,3>(0,0));
    Eigen::Matrix4d T=Eigen::Matrix4d::Identity();T.block<3,4>(0,0)=result.T;
    auto err=evaluateRPE(truth.block<3,4>(0,0),result.T,false);
    double baseline=truth.block<3,1>(0,3).norm();
    double translation=err.translation;
    if(method_<3)translation=baseline>1e-6?evaluateRPE(truth.block<3,4>(0,0),result.T,true).translation:std::numeric_limits<double>::quiet_NaN();
    relative_.publish(message(T,stamp,"previous_camera"));
    if(method_<3 && gt_scale_){
      if(T.block<3,1>(0,3).norm()<1e-9)throw std::runtime_error("Zero estimated translation");
      T.block<3,1>(0,3)*=baseline/T.block<3,1>(0,3).norm();
    }
    pose_.publish(message(prev_WC_*T,stamp,odom->header.frame_id));
    metrics_<<stamp.toNSec()<<","<<method_<<","<<good.size()<<","<<result.inliers.size()<<","<<err.rotation_chordal<<","<<err.rotation_rad<<","<<translation<<","<<(method_<3)<<","<<baseline<<","<<(method_<3&&gt_scale_)<<std::endl;
    store(im,depth,WC,stamp);event(stamp,"ESTIMATED");
  }catch(const std::exception& e){ROS_WARN_STREAM("Estimate rejected: "<<e.what());store(im,depth,WC,stamp);event(stamp,"REJECT_ESTIMATE");}
}

int main(int argc,char** argv){
  ros::init(argc,argv,"lab6_student_pose");cv::setNumThreads(1);cv::setRNGSeed(20261022);
  try{PoseNode node;ros::spin();}catch(const std::exception& e){ROS_FATAL_STREAM(e.what());return 1;}
}
