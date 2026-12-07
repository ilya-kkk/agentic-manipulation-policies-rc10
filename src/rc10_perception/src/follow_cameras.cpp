// Link-mounted RGB-D sensors on the spawned RC10 render a clear frame and do
// not follow the link. The wrist and J1 cameras are world models (see
// workcell.sdf). This node copies the camera-link TF onto those models.
// Gazebo looks along model +X, which is the URDF camera-link axis.

#include <chrono>
#include <cmath>
#include <string>
#include <vector>

#include <gz/msgs/boolean.pb.h>
#include <gz/msgs/pose.pb.h>
#include <gz/transport/Node.hh>

#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

struct CameraSample
{
  double x, y, z, qx, qy, qz, qw;
  bool valid;
};

class FollowCameras : public rclcpp::Node
{
public:
  FollowCameras()
  : Node("follow_cameras")
  {
    const auto world = declare_parameter<std::string>("world", "workcell");
    parent_ = declare_parameter<std::string>("parent", "world");
    models_ = declare_parameter<std::vector<std::string>>(
      "models", std::vector<std::string>{"wrist_camera", "j1_camera"});
    frames_ = declare_parameter<std::vector<std::string>>(
      "frames", std::vector<std::string>{"wrist_camera_link", "j1_camera_link"});
    service_ = "/world/" + world + "/set_pose";
    buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    listener_ = std::make_unique<tf2_ros::TransformListener>(*buffer_, this, false);
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { tick(); });
    sent_.resize(models_.size(), {0, 0, 0, 0, 0, 0, 1, false});
  }

private:
  void tick()
  {
    if (models_.size() != frames_.size()) {
      RCLCPP_ERROR_ONCE(get_logger(), "models and frames must have the same length");
      return;
    }
    for (size_t i = 0; i < models_.size(); ++i) {
      geometry_msgs::msg::TransformStamped tf;
      try {
        tf = buffer_->lookupTransform(parent_, frames_[i], tf2::TimePointZero);
      } catch (const tf2::TransformException &) {
        warn("waiting for " + parent_ + " -> " + frames_[i]);
        continue;
      }
      const auto & p = tf.transform.translation;
      const auto & q = tf.transform.rotation;
      CameraSample sample{p.x, p.y, p.z, q.x, q.y, q.z, q.w, true};
      if (sent_[i].valid && !moved(sent_[i], sample)) {
        continue;
      }
      gz::msgs::Pose req;
      req.set_name(models_[i]);
      req.mutable_position()->set_x(p.x);
      req.mutable_position()->set_y(p.y);
      req.mutable_position()->set_z(p.z);
      req.mutable_orientation()->set_x(q.x);
      req.mutable_orientation()->set_y(q.y);
      req.mutable_orientation()->set_z(q.z);
      req.mutable_orientation()->set_w(q.w);
      gz::msgs::Boolean rep;
      bool result = false;
      const bool ok = gz_.Request(service_, req, 200u, rep, result);
      if (!ok || !result || !rep.data()) {
        warn("set_pose failed for " + models_[i]);
        continue;
      }
      sent_[i] = sample;
    }
  }

  static bool moved(const CameraSample & a, const CameraSample & b)
  {
    const double dx = a.x - b.x, dy = a.y - b.y, dz = a.z - b.z;
    if (dx * dx + dy * dy + dz * dz > 1e-6) {
      return true;
    }
    const double dot = std::fabs(a.qx * b.qx + a.qy * b.qy + a.qz * b.qz + a.qw * b.qw);
    return dot < 0.99995;
  }

  void warn(const std::string & text)
  {
    const double stamp = now().seconds();
    if (stamp - last_warn_ < 5.0) {
      return;
    }
    last_warn_ = stamp;
    RCLCPP_WARN(get_logger(), "%s", text.c_str());
  }

  std::string parent_;
  std::string service_;
  std::vector<std::string> models_;
  std::vector<std::string> frames_;
  std::vector<CameraSample> sent_;
  gz::transport::Node gz_;
  std::unique_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::TimerBase::SharedPtr timer_;
  double last_warn_{-10.0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<FollowCameras>());
  rclcpp::shutdown();
  return 0;
}
