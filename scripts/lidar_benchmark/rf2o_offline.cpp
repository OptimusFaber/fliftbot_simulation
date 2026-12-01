#include "rf2o_laser_odometry/CLaserOdometry2D.h"
#include <iomanip>
#include <sstream>
// Numeric input: timestamp, sensor x y yaw, angle_min angle_max, N ranges.
int main(int argc,char** argv){
 rclcpp::init(argc,argv);
 rf2o::CLaserOdometry2D engine;
 std::ifstream input(argv[1]); std::ofstream output(argv[2]);
 output<<"t,x,y,yaw\n"<<std::setprecision(12);
 std::string line;
 while(std::getline(input,line)){
  std::istringstream in(line); double t,x,y,yaw; size_t n;
  sensor_msgs::msg::LaserScan scan;
  in>>t>>x>>y>>yaw>>scan.angle_min>>scan.angle_max>>n;
  scan.angle_increment=(scan.angle_max-scan.angle_min)/(n-1);
  scan.range_min=.12;scan.range_max=10.;
  scan.header.stamp.sec=static_cast<int>(t);
  scan.header.stamp.nanosec=static_cast<unsigned>((t-std::floor(t))*1e9);
  scan.ranges.resize(n);for(auto &r:scan.ranges)in>>r;
  if(!engine.is_initialized()){
   rf2o::Pose3d extrinsic=rf2o::Pose3d::Identity();
   extrinsic.linear()=rf2o::matrixYaw(yaw);extrinsic.translation()<<x,y,0.;
   engine.setLaserPose(extrinsic);
   geometry_msgs::msg::Pose origin;origin.orientation.w=1.;
   engine.init(scan,origin);
  }else { engine.current_scan_time = scan.header.stamp; engine.odometryCalculation(scan); }
  const auto p=engine.getPose();
  output<<t<<","<<p.translation().x()<<","<<p.translation().y()<<","<<rf2o::getYaw(p.rotation())<<"\n";
 }
 rclcpp::shutdown();
}
