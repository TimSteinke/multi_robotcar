// Publishes /clock at a fraction of real time, so that a busy machine can play
// every frame. The player couples its playback to ros::Time. In the sample the
// GPS/INS data start 35 s before the images: ~lead seconds run at full speed.
#include <algorithm>

#include <ros/ros.h>
#include <rosgraph_msgs/Clock.h>

int main(int argc, char **argv) {
  ros::init(argc, argv, "slow_clock");
  ros::NodeHandle nh, pnh("~");
  double rate = 0.2, lead = 34.0;
  pnh.param("lead", lead, lead);
  pnh.param("rate", rate, rate);
  ros::Publisher pub = nh.advertise<rosgraph_msgs::Clock>("/clock", 1);
  const ros::WallTime start = ros::WallTime::now();
  ros::WallRate loop(250);
  while (ros::ok()) {
    rosgraph_msgs::Clock msg;
    const double t = (ros::WallTime::now() - start).toSec();
    msg.clock.fromSec(1000.0 + std::min(t, lead) + std::max(t - lead, 0.0) * rate);
    pub.publish(msg);
    loop.sleep();
  }
  return 0;
}
