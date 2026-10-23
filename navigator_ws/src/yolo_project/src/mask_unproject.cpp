// mask_to_occupancy_grid.cpp
// ROS2 node: projects positively classified road pixels onto a 2-D OccupancyGrid
// using ground-plane ray intersection (z=0 in base_link). Unclassified space
// remains unknown; zero-valued image background is not projected as obstacle.
//
// Dependencies: rclcpp, sensor_msgs, nav_msgs, geometry_msgs,
//               cv_bridge, tf2_ros, tf2_geometry_msgs, OpenCV, Eigen3

#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/exceptions.h>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <vector>
#include <cmath>
#include <cstdint>

class MaskToOccupancyGrid : public rclcpp::Node
{
public:
  MaskToOccupancyGrid()
  : Node("mask_to_occupancy_grid"),
    has_intrinsics_(false),
    has_tf_(false)
  {
    // ------------------------------------------------------------------ params
    this->declare_parameter("map_resolution",  0.1);
    this->declare_parameter("map_width_m",    10.0);
    this->declare_parameter("map_height_m",   20.0);
    this->declare_parameter("base_frame",     std::string("base_link"));
    this->declare_parameter(
      "camera_frame", std::string("zedx_front_left_camera_frame_optical"));
    this->declare_parameter("subsample_step", 4);

    res_          = this->get_parameter("map_resolution").as_double();
    map_w_m_      = this->get_parameter("map_width_m").as_double();
    map_h_m_      = this->get_parameter("map_height_m").as_double();
    base_frame_   = this->get_parameter("base_frame").as_string();
    cam_frame_    = this->get_parameter("camera_frame").as_string();
    subsample_    = this->get_parameter("subsample_step").as_int();
    if (subsample_ < 1) {
      RCLCPP_WARN(this->get_logger(), "subsample_step must be >= 1; using 1");
      subsample_ = 1;
    }

    map_w_cells_  = static_cast<int>(map_w_m_ / res_);
    map_h_cells_  = static_cast<int>(map_h_m_ / res_);

    // ------------------------------------------------------------------ TF
    tf_buffer_   = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);

    // ------------------------------------------------------------------ subs
    cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      "/zedx_front/zed_node/rgb/color/rect/image/camera_info",
      rclcpp::SensorDataQoS(),
      std::bind(&MaskToOccupancyGrid::cameraInfoCb, this, std::placeholders::_1));

    mask_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      "/yolo/mask_image", rclcpp::QoS(1),
      std::bind(&MaskToOccupancyGrid::maskCb, this, std::placeholders::_1));

    // ------------------------------------------------------------------ pub
    grid_pub_ = this->create_publisher<nav_msgs::msg::OccupancyGrid>(
      "/road_mask/occupancy_grid", rclcpp::QoS(1));

    RCLCPP_INFO(this->get_logger(), "MaskToOccupancyGrid node started");
  }

private:
  // ------------------------------------------------------------------ params
  double      res_, map_w_m_, map_h_m_;
  std::string base_frame_, cam_frame_;
  int         map_w_cells_, map_h_cells_, subsample_;

  // ------------------------------------------------------------------ state
  bool            has_intrinsics_;
  bool            has_tf_;
  Eigen::Matrix3d K_;          // camera intrinsic matrix
  Eigen::Matrix4d cam_to_base_; // 4×4 rigid transform, cached

  // ------------------------------------------------------------------ ROS
  std::shared_ptr<tf2_ros::Buffer>            tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr       mask_sub_;
  rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr     grid_pub_;

  // ------------------------------------------------------------------ helpers

  // Quaternion → 3×3 rotation matrix (Eigen)
  static Eigen::Matrix3d quatToRot(double x, double y, double z, double w)
  {
    Eigen::Quaterniond q(w, x, y, z);
    return q.toRotationMatrix();
  }

  // Fetch cam→base_link transform and cache as 4×4 matrix.
  // Returns true on success.
  bool fetchTf(const rclcpp::Time & stamp)
  {
    geometry_msgs::msg::TransformStamped t;
    try {
      t = tf_buffer_->lookupTransform(
        base_frame_, cam_frame_,
        stamp,
        rclcpp::Duration::from_seconds(0.1));
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN(this->get_logger(), "TF lookup failed: %s", ex.what());
      return false;
    }

    auto & tr = t.transform.translation;
    auto & ro = t.transform.rotation;

    cam_to_base_                = Eigen::Matrix4d::Identity();
    cam_to_base_.block<3,3>(0,0) = quatToRot(ro.x, ro.y, ro.z, ro.w);
    cam_to_base_.block<3,1>(0,3) = Eigen::Vector3d(tr.x, tr.y, tr.z);

    RCLCPP_INFO(this->get_logger(), "Cached cam→base_link TF");
    return true;
  }

  // ------------------------------------------------------------------ callbacks

  void cameraInfoCb(const sensor_msgs::msg::CameraInfo::SharedPtr msg)
  {
    if (has_intrinsics_) return;   // only need it once

    // msg->k is row-major 3×3
    K_ << msg->k[0], msg->k[1], msg->k[2],
          msg->k[3], msg->k[4], msg->k[5],
          msg->k[6], msg->k[7], msg->k[8];

    has_intrinsics_ = true;
    RCLCPP_INFO(this->get_logger(),
      "Got camera intrinsics: fx=%.1f fy=%.1f", K_(0,0), K_(1,1));
  }

  void maskCb(const sensor_msgs::msg::Image::SharedPtr msg)
  {
    if (!has_intrinsics_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "No camera_info yet, skipping mask");
      return;
    }

    // Cache static TF on first success
    if (!has_tf_) {
      if (!fetchTf(msg->header.stamp)) return;
      has_tf_ = true;
    }

    // ---- Convert ROS image → OpenCV mono8 ----
    cv_bridge::CvImagePtr cv_ptr;
    try {
      cv_ptr = cv_bridge::toCvCopy(msg, "mono8");
    } catch (const cv_bridge::Exception & e) {
      RCLCPP_ERROR(this->get_logger(), "cv_bridge exception: %s", e.what());
      return;
    }
    const cv::Mat & mask = cv_ptr->image;

    // ---- Collect road pixels (subsampled) ----
    // findNonZero gives us a vector<Point> of (col, row)


    // std::vector<cv::Point> pts;
    // cv::findNonZero(mask, pts);

    // if (pts.empty()) return;

    // // Build Eigen matrices of subsampled pixel coords
    // const int n_sub = static_cast<int>(
    //   std::ceil(static_cast<double>(pts.size()) / subsample_));

    // Eigen::MatrixXd rays(3, n_sub);   // 3 × N_sub

    // const double fx = K_(0,0), fy = K_(1,1);
    // const double cx = K_(0,2), cy = K_(1,2);

    // int col = 0;
    // for (int i = 0; i < static_cast<int>(pts.size()); i += subsample_) {
    //   double u = pts[i].x;
    //   double v = pts[i].y;
    //   rays(0, col) = (u - cx) / fx;
    //   rays(1, col) = (v - cy) / fy;
    //   rays(2, col) = 1.0;
    //   ++col;
    // }
    // // Trim in case rounding left col < n_sub
    // const int n_valid = col;


    // ---- Collect only classified road pixels (row-major subsampling) ----
    // Pixels outside the road polygon may represent vehicles, buildings, sky,
    // or other non-ground image content. Projecting every zero-mask pixel onto
    // z=0 would incorrectly turn those pixels into obstacle cells. Therefore
    // only positive road-mask pixels are projected here; unassigned cells stay
    // unknown. The side-wall generator derives lateral boundaries from the
    // observed road footprint and does not treat all unknown/background as an
    // obstacle.
    const double fx = K_(0,0), fy = K_(1,1);
    const double cx = K_(0,2), cy = K_(1,2);

    const int samples_per_row = (mask.cols + subsample_ - 1) / subsample_;
    const int max_pts = mask.rows * samples_per_row + 1;
    Eigen::MatrixXd rays(3, max_pts);

    int col = 0;
    for (int v = 0; v < mask.rows; ++v) {
      const uint8_t * row_ptr = mask.ptr<uint8_t>(v);
      for (int u = 0; u < mask.cols; u += subsample_) {
        if (row_ptr[u] == 0) {
          continue;
        }
        rays(0, col) = (u - cx) / fx;
        rays(1, col) = (v - cy) / fy;
        rays(2, col) = 1.0;
        ++col;
      }
    }

    if (col == 0) {
      nav_msgs::msg::OccupancyGrid og;
      og.header.stamp    = msg->header.stamp;
      og.header.frame_id = base_frame_;
      og.info.resolution = static_cast<float>(res_);
      og.info.width      = map_w_cells_;
      og.info.height     = map_h_cells_;
      og.info.origin.position.x = 0.0;
      og.info.origin.position.y = -map_h_m_ / 2.0;
      og.info.origin.position.z = 0.0;
      og.info.origin.orientation.w = 1.0;
      og.data.assign(map_w_cells_ * map_h_cells_, -1);
      grid_pub_->publish(og);
      return;
    }
    const int n_valid = col;

    // ---- Transform rays into base_link ----
    const Eigen::Matrix3d R      = cam_to_base_.block<3,3>(0,0);
    const Eigen::Vector3d origin = cam_to_base_.block<3,1>(0,3);

    // rays_base: 3 × N_valid
    Eigen::MatrixXd rays_base = R * rays.leftCols(n_valid);

    // ---- Ground-plane intersection: z=0 in base_link ----
    // origin.z + λ * ray.z = 0  →  λ = -origin.z / ray.z
    const double oz = origin(2);

    // ---- Initialise grid (unknown = -1) ----
    std::vector<int8_t> grid(map_w_cells_ * map_h_cells_, -1);

    const double origin_x = 0.0;
    const double origin_y = -map_h_m_ / 2.0;

    for (int i = 0; i < n_valid; ++i) {
      const double dz = rays_base(2, i);
      if (std::abs(dz) < 1e-6) continue;   // near-horizontal ray

      const double lam = -oz / dz;
      if (lam <= 0.0) continue;             // behind camera

      const double gx = origin(0) + lam * rays_base(0, i);
      const double gy = origin(1) + lam * rays_base(1, i);

      // Use floor rather than integer truncation so points just outside the
      // grid do not incorrectly get assigned to cell zero.
      const int xi = static_cast<int>(std::floor((gx - origin_x) / res_));
      const int yi = static_cast<int>(std::floor((gy - origin_y) / res_));

      if (xi >= 0 && xi < map_w_cells_ && yi >= 0 && yi < map_h_cells_) {
        const std::size_t index = static_cast<std::size_t>(yi) *
          static_cast<std::size_t>(map_w_cells_) + static_cast<std::size_t>(xi);

        // Only positively classified road pixels are projected. A projected
        // road cell is known road (0); everything else remains unknown (-1).
        grid[index] = 0;
      }
    }

    // ---- Publish OccupancyGrid ----
    nav_msgs::msg::OccupancyGrid og;
    og.header.stamp    = msg->header.stamp;
    og.header.frame_id = base_frame_;
    og.info.resolution = static_cast<float>(res_);
    og.info.width      = map_w_cells_;
    og.info.height     = map_h_cells_;
    og.info.origin.position.x = origin_x;
    og.info.origin.position.y = origin_y;
    og.info.origin.position.z = 0.0;
    og.info.origin.orientation.w = 1.0;
    og.data = std::move(grid);

    grid_pub_->publish(og);
  }
};

// ---------------------------------------------------------------------------
int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MaskToOccupancyGrid>());
  rclcpp::shutdown();
  return 0;
}
