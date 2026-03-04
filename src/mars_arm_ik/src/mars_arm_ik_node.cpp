// mars_arm_ik_node.cpp

#include <cmath>
#include <algorithm>
#include <vector>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "sensor_msgs/msg/joint_state.hpp"

// PointCloud2 includes
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"

static inline double clamp(double v, double lo, double hi)
{
  return std::max(lo, std::min(hi, v));
}

class MarsArmIKNode : public rclcpp::Node
{
public:
  MarsArmIKNode() : Node("mars_arm_ik_node")
  {
    // URDF fixed mount: base_link -> arm_base_link at xyz="0.45 0 0.3"
    this->declare_parameter<double>("mount_x", 0.45);
    this->declare_parameter<double>("mount_y", 0.0);
    this->declare_parameter<double>("mount_z", 0.30);

    // URDF-derived lengths:
    // joint_elbow origin xyz="0.5 0 0" => shoulder->elbow = 0.5
    // joint_wrist origin xyz="0.4 0 0" => elbow->wrist = 0.4
    this->declare_parameter<double>("L1", 0.50);
    this->declare_parameter<double>("L2", 0.40);

    // Optional: if you want to target the claw tip, set ~0.075
    this->declare_parameter<double>("ee_x_offset", 0.0);

    // IK configuration
    this->declare_parameter<bool>("elbow_up", true);
    this->declare_parameter<bool>("keep_claw_level", true);
    this->declare_parameter<double>("y_tolerance", 0.02);

    // Sign fixers (URDF axis / right-hand-rule alignment)
    this->declare_parameter<int>("shoulder_dir", 1);
    this->declare_parameter<int>("elbow_dir", 1);
    this->declare_parameter<int>("wrist_dir", 1);

    // URDF joint names
    this->declare_parameter<std::vector<std::string>>(
      "joint_names", {"joint_arm_shoulder", "joint_elbow", "joint_wrist"});

    // URDF joint limits
    this->declare_parameter<double>("shoulder_min", -1.2);
    this->declare_parameter<double>("shoulder_max",  1.0);
    this->declare_parameter<double>("elbow_min",    -1.5);
    this->declare_parameter<double>("elbow_max",     1.5);
    this->declare_parameter<double>("wrist_min",    -1.57);
    this->declare_parameter<double>("wrist_max",     1.57);

    // Read params
    mount_x_ = this->get_parameter("mount_x").as_double();
    mount_y_ = this->get_parameter("mount_y").as_double();
    mount_z_ = this->get_parameter("mount_z").as_double();
    L1_ = this->get_parameter("L1").as_double();
    L2_ = this->get_parameter("L2").as_double();
    ee_x_offset_ = this->get_parameter("ee_x_offset").as_double();

    elbow_up_ = this->get_parameter("elbow_up").as_bool();
    keep_claw_level_ = this->get_parameter("keep_claw_level").as_bool();
    y_tol_ = this->get_parameter("y_tolerance").as_double();

    shoulder_dir_ = this->get_parameter("shoulder_dir").as_int();
    elbow_dir_    = this->get_parameter("elbow_dir").as_int();
    wrist_dir_    = this->get_parameter("wrist_dir").as_int();

    joint_names_ = this->get_parameter("joint_names").as_string_array();

    shoulder_min_ = this->get_parameter("shoulder_min").as_double();
    shoulder_max_ = this->get_parameter("shoulder_max").as_double();
    elbow_min_ = this->get_parameter("elbow_min").as_double();
    elbow_max_ = this->get_parameter("elbow_max").as_double();
    wrist_min_ = this->get_parameter("wrist_min").as_double();
    wrist_max_ = this->get_parameter("wrist_max").as_double();

    sub_ = this->create_subscription<geometry_msgs::msg::PointStamped>(
      "/target_point", 10,
      std::bind(&MarsArmIKNode::onTarget, this, std::placeholders::_1));

    pub_ = this->create_publisher<sensor_msgs::msg::JointState>("/joint_states", 10);

    // NEW: publish a 1-point cloud so you can see the target point in RViz
    cloud_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/ik_target_cloud", 10);

    RCLCPP_INFO(this->get_logger(),
      "MarsArmIKNode started. mount=(%.2f,%.2f,%.2f) L1=%.2f L2=%.2f elbow_up=%s keep_claw_level=%s dirs=(%d,%d,%d)",
      mount_x_, mount_y_, mount_z_, L1_, L2_,
      elbow_up_ ? "true" : "false",
      keep_claw_level_ ? "true" : "false",
      shoulder_dir_, elbow_dir_, wrist_dir_);
  }

private:
  void publishTargetCloud(const std::string &frame_id, double x, double y, double z)
{
  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header.stamp = this->now();
  cloud.header.frame_id = frame_id;  // <-- use incoming frame

  cloud.height = 1;
  cloud.width = 1;
  cloud.is_dense = true;
  cloud.is_bigendian = false;

  sensor_msgs::PointCloud2Modifier mod(cloud);
  mod.setPointCloud2FieldsByString(1, "xyz");
  mod.resize(1);

  sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x");
  sensor_msgs::PointCloud2Iterator<float> iy(cloud, "y");
  sensor_msgs::PointCloud2Iterator<float> iz(cloud, "z");

  *ix = static_cast<float>(x);
  *iy = static_cast<float>(y);
  *iz = static_cast<float>(z);

  cloud_pub_->publish(cloud);
}

  void onTarget(const geometry_msgs::msg::PointStamped::SharedPtr msg)
  {
    // Assume target point is in base_link coordinates
    const double x_b = msg->point.x;
    const double y_b = msg->point.y;
    const double z_b = msg->point.z;

    // Visualize target point in RViz
    publishTargetCloud(msg->header.frame_id, x_b, y_b, z_b);

    // Convert to arm_base_link coordinates (mount joint rpy=0)
    double x = x_b - mount_x_;
    double y = y_b - mount_y_;
    double z = z_b - mount_z_;

    // Planar arm: expects y near 0
    if (std::fabs(y) > y_tol_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Planar arm: |y|=%.3f in arm frame; using x-z only.", y);
    }

    // optional end-effector offset (claw tip)
    x -= ee_x_offset_;

    double shoulder, elbow;
    if (!solveIK_XZ(x, z, shoulder, elbow)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "Unreachable target (x=%.3f z=%.3f in arm frame).", x, z);
      return;
    }

    double wrist = keep_claw_level_ ? -(shoulder + elbow) : 0.0;

    // Apply joint direction multipliers (fix inverted motion)
    shoulder *= static_cast<double>(shoulder_dir_);
    elbow    *= static_cast<double>(elbow_dir_);
    wrist    *= static_cast<double>(wrist_dir_);

    // Clamp to URDF limits
    shoulder = clamp(shoulder, shoulder_min_, shoulder_max_);
    elbow    = clamp(elbow,    elbow_min_,    elbow_max_);
    wrist    = clamp(wrist,    wrist_min_,    wrist_max_);

    sensor_msgs::msg::JointState js;
    js.header.stamp = this->now();
    js.name = joint_names_;
    js.position = {shoulder, elbow, wrist};
    pub_->publish(js);
  }

  bool solveIK_XZ(double x, double z, double &theta1, double &theta2) const
  {
    const double d = std::hypot(x, z);

    const double d_max = L1_ + L2_;
    const double d_min = std::fabs(L1_ - L2_);
    if (d > d_max + 1e-9) return false;
    if (d < d_min - 1e-9) return false;

    // Law of cosines for elbow
    double c2 = (d*d - L1_*L1_ - L2_*L2_) / (2.0 * L1_ * L2_);
    c2 = clamp(c2, -1.0, 1.0);

    const double s2_abs = std::sqrt(std::max(0.0, 1.0 - c2*c2));
    const double s2 = elbow_up_ ? s2_abs : -s2_abs;

    theta2 = std::atan2(s2, c2);

    // Shoulder
    const double phi = std::atan2(z, x);
    const double psi = std::atan2(L2_ * s2, L1_ + L2_ * c2);
    theta1 = phi - psi;

    return true;
  }

  // Params
  double mount_x_{0.45}, mount_y_{0.0}, mount_z_{0.30};
  double L1_{0.50}, L2_{0.40};
  double ee_x_offset_{0.0};

  bool elbow_up_{true};
  bool keep_claw_level_{true};
  double y_tol_{0.02};

  int shoulder_dir_{1};
  int elbow_dir_{1};
  int wrist_dir_{1};

  double shoulder_min_{-1.2}, shoulder_max_{1.0};
  double elbow_min_{-1.5}, elbow_max_{1.5};
  double wrist_min_{-1.57}, wrist_max_{1.57};

  std::vector<std::string> joint_names_;

  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr pub_;

  // NEW
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_pub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MarsArmIKNode>());
  rclcpp::shutdown();
  return 0;
}