
// Local C ABI for the cached OpenCV SURF implementation, without changing OpenCV.
extern "C" int extract_surf(unsigned char* buf,int h,int w,float* out,int capacity) {
  try {
    cv::setNumThreads(1);
    cv::Mat gray(h,w,CV_8U,buf),desc;
    std::vector<cv::KeyPoint> points;
    cv::xfeatures2d::SURF_Impl surf(400,4,3,false,false);
    surf.detectAndCompute(gray,cv::noArray(),points,desc,false);
    if (desc.rows>capacity || (desc.rows && desc.cols!=64)) return -1;
    for(int i=0;i<desc.rows;i++){
      out[66*i]=points[i].pt.x;out[66*i+1]=points[i].pt.y;
      std::copy_n(desc.ptr<float>(i),64,out+i*66+2);
    }
    return desc.rows;
  } catch (const cv::Exception& e) { fprintf(stderr,"%s\n",e.what()); return -2; }
}
