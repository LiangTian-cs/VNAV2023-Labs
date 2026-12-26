#include <opengv/relative_pose/CentralRelativeAdapter.hpp>
#include <opengv/sac_problems/relative_pose/CentralRelativePoseSacProblem.hpp>
extern "C" int estimate(const double *q,double *out){
 using namespace opengv;
 using P=sac_problems::relative_pose::CentralRelativePoseSacProblem;
 bearingVectors_t a,b;
 for(int i=0;i<8;i++){a.emplace_back(q[0],q[1],q[2]); b.emplace_back(q[3],q[4],q[5]);q+=6;}
 relative_pose::CentralRelativeAdapter adapter(a,b);
 P problem(adapter,P::NISTER,false);
 transformation_t T;
 try {
 if(problem.getSampleSize()!=8 || !problem.computeModelCoefficients({0,1,2,3,4,5,6,7},T) || !T.allFinite())return 0;
 for(int i=0;i<12;i++)out[i]=T(i/4,i%4);
 return 1;
 }catch(...){return 0;}
}
