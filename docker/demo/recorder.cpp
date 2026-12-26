// Writes one CSV line per received message of the two players: topic, stamp,
// arrival time, frame, size, CRC-32 of the content and, for ins/pose, position.
// Ends by itself when no message has come for a while.
#include <cstring>
#include <fstream>
#include <iomanip>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

#include <boost/bind/bind.hpp>
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/NavSatFix.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <tf2_msgs/TFMessage.h>
#include <zlib.h>

namespace {
std::mutex guard;
std::ofstream table, tf_table;
ros::WallTime last_message;
size_t received = 0;

void line(const std::string &topic, const std_msgs::Header &header, size_t size, uint32_t crc,
          const std::string &extra = ",,") {
  const ros::Time now = ros::Time::now();
  std::lock_guard<std::mutex> lock(guard);
  table << topic << ',' << header.stamp << ',' << now << ',' << header.frame_id << ',' << size << ','
        << crc << ',' << extra << '\n';
  last_message = ros::WallTime::now();
  ++received;
}

template <class M>
void onSmall(const boost::shared_ptr<M const> &msg, const std::string &topic) {
  line(topic, msg->header, 0, 0);
}

void onImage(const sensor_msgs::ImageConstPtr &msg, const std::string &topic) {
  line(topic, msg->header, msg->data.size(), crc32(0L, msg->data.data(), msg->data.size()));
}

void onCloud(const sensor_msgs::PointCloud2ConstPtr &msg, const std::string &topic) {
  const size_t n = static_cast<size_t>(msg->width) * msg->height;
  std::vector<float> values;
  values.reserve(4 * n);
  for (const char *name : {"x", "y", "z", "intensity"}) {
    sensor_msgs::PointCloud2ConstIterator<float> it(*msg, name);
    for (size_t i = 0; i < n; ++i, ++it) values.push_back(*it);
  }
  line(topic, msg->header, n,
       crc32(0L, reinterpret_cast<const Bytef *>(values.data()), values.size() * sizeof(float)));
}

void onPose(const geometry_msgs::PoseStampedConstPtr &msg, const std::string &topic) {
  std::ostringstream extra;
  extra << std::setprecision(10) << msg->pose.position.x << ',' << msg->pose.position.y << ','
        << msg->pose.position.z;
  line(topic, msg->header, 0, 0, extra.str());
}

void onTf(const tf2_msgs::TFMessageConstPtr &msg, bool is_static) {
  std::lock_guard<std::mutex> lock(guard);
  for (const auto &t : msg->transforms)
    tf_table << is_static << ',' << t.header.stamp << ',' << t.header.frame_id << ',' << t.child_frame_id << ','
             << std::setprecision(10) << t.transform.translation.x << ',' << t.transform.translation.y << ','
             << t.transform.translation.z << '\n';
}
}  // namespace

int main(int argc, char **argv) {
  ros::init(argc, argv, "recorder");
  ros::NodeHandle nh, pnh("~");
  std::string out = ".";
  double idle = 30.0, limit = 2400.0;
  pnh.param("out", out, out);
  pnh.param("idle_secs", idle, idle);
  pnh.param("limit_secs", limit, limit);
  table.open(out + "/messages.csv");
  tf_table.open(out + "/tf.csv");
  table << "topic,stamp,arrival,frame,size,crc,x,y,z\n";
  tf_table << "static,stamp,parent,child,x,y,z\n";

  namespace ph = boost::placeholders;
  std::vector<ros::Subscriber> subs;
  for (const std::string agent : {"/robotcar_0/", "/robotcar_1/"}) {
    for (const std::string t : {"mono/left", "mono/right", "mono/rear", "stereo/left", "stereo/centre", "stereo/right"})
      subs.push_back(nh.subscribe<sensor_msgs::Image>(agent + t, 50, boost::bind(onImage, ph::_1, agent + t)));
    for (const std::string t : {"lidar/left", "lidar/right"})
      subs.push_back(nh.subscribe<sensor_msgs::PointCloud2>(agent + t, 100, boost::bind(onCloud, ph::_1, agent + t)));
    for (const std::string t : {"mono/info/left", "mono/info/right", "mono/info/rear", "stereo/info/narrow/left",
                                "stereo/info/narrow/right", "stereo/info/wide/left", "stereo/info/wide/right"})
      subs.push_back(nh.subscribe<sensor_msgs::CameraInfo>(
          agent + t, 1000, boost::bind(onSmall<sensor_msgs::CameraInfo>, ph::_1, agent + t)));
    for (const std::string t : {"gps/gps", "ins/gps"})
      subs.push_back(nh.subscribe<sensor_msgs::NavSatFix>(
          agent + t, 1000, boost::bind(onSmall<sensor_msgs::NavSatFix>, ph::_1, agent + t)));
    subs.push_back(nh.subscribe<sensor_msgs::Imu>(agent + "ins/imu", 1000,
                                                  boost::bind(onSmall<sensor_msgs::Imu>, ph::_1, agent + "ins/imu")));
    subs.push_back(nh.subscribe<geometry_msgs::PoseStamped>(agent + "ins/pose", 1000,
                                                            boost::bind(onPose, ph::_1, agent + "ins/pose")));
  }
  subs.push_back(nh.subscribe<tf2_msgs::TFMessage>("/tf", 1000, boost::bind(onTf, ph::_1, false)));
  subs.push_back(nh.subscribe<tf2_msgs::TFMessage>("/tf_static", 100, boost::bind(onTf, ph::_1, true)));

  const ros::WallTime start = ros::WallTime::now();
  last_message = start;
  ros::AsyncSpinner spinner(2);
  spinner.start();
  while (ros::ok()) {
    ros::WallDuration(0.2).sleep();
    std::lock_guard<std::mutex> lock(guard);
    const ros::WallTime now = ros::WallTime::now();
    const double quiet = (now - last_message).toSec();
    if (quiet > (received ? idle : 4 * idle) || (now - start).toSec() > limit) break;
  }
  spinner.stop();
  ROS_INFO("recorder: %zu messages in %.0f s", received, (ros::WallTime::now() - start).toSec());
  return 0;
}
