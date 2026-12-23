// stereo_anaglyph_node.cpp
// Reads two V4L2 cameras, rectifies them with stereo calibration maps,
// builds a red/cyan anaglyph and publishes it as sensor_msgs/Image.
//
// Topics (all names are parameters, defaults shown):
//   anaglyph_topic  = camera/anaglyph          (always)
//   left_topic      = camera/left/image_rect   (if publish_rectified:=true)
//   right_topic     = camera/right/image_rect  (if publish_rectified:=true)
//
// Live-tunable parameters:
//   ros2 param set /<node_name> tx 5     # converge
//   ros2 param set /<node_name> tx -5    # diverge
//   ros2 param set /<node_name> tx 0     # reset

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>

class StereoAnaglyphNode : public rclcpp::Node
{
public:
  StereoAnaglyphNode() : Node("stereo_anaglyph_node")
  {
    // ---------- parameters ----------
    declare_parameter<std::string>("stereo_params_file", "./data/stereo_params.xml");
    declare_parameter<double>("fps", 25.0);
    declare_parameter<int>("cam_left_index", 2);
    declare_parameter<int>("cam_right_index", 4);
    declare_parameter<bool>("use_mjpg", true);
    declare_parameter<int>("tx", -34);
    declare_parameter<int>("ty", 0);
    declare_parameter<bool>("publish_rectified", false);
    declare_parameter<std::string>("frame_id", "stereo_camera");
    declare_parameter<std::string>("anaglyph_topic", "camera/anaglyph");
    declare_parameter<std::string>("left_topic", "camera/left/image_rect");
    declare_parameter<std::string>("right_topic", "camera/right/image_rect");

    const std::string params_file = get_parameter("stereo_params_file").as_string();
    const double fps = get_parameter("fps").as_double();
    const int cam_l_index = get_parameter("cam_left_index").as_int();
    const int cam_r_index = get_parameter("cam_right_index").as_int();
    const bool use_mjpg = get_parameter("use_mjpg").as_bool();
    tx_ = get_parameter("tx").as_int();
    ty_ = get_parameter("ty").as_int();
    publish_rectified_ = get_parameter("publish_rectified").as_bool();
    frame_id_ = get_parameter("frame_id").as_string();
    const std::string anaglyph_topic = get_parameter("anaglyph_topic").as_string();
    const std::string left_topic = get_parameter("left_topic").as_string();
    const std::string right_topic = get_parameter("right_topic").as_string();

    if (fps <= 0.0) {
      throw std::runtime_error("Parameter 'fps' must be > 0");
    }

    // ---------- stereo calibration ----------
    RCLCPP_INFO(get_logger(), "Opening stereo calibration file: %s", params_file.c_str());
    cv::FileStorage fsi(params_file, cv::FileStorage::READ);
    if (!fsi.isOpened()) {
      throw std::runtime_error("Could not open stereo calibration file: " + params_file);
    }
    fsi["Left_Stereo_Map_x"] >> left_map1_;
    fsi["Left_Stereo_Map_y"] >> left_map2_;
    fsi["Right_Stereo_Map_x"] >> right_map1_;
    fsi["Right_Stereo_Map_y"] >> right_map2_;
    fsi.release();

    if (left_map1_.empty() || left_map2_.empty() || right_map1_.empty() || right_map2_.empty()) {
      throw std::runtime_error("Stereo maps are empty. Check the keys in the calibration file.");
    }
    map_size_ = left_map1_.size();  // cameras must run at the calibration resolution

    // ---------- cameras ----------
    cam_l_.open(cam_l_index, cv::CAP_V4L2);
    cam_r_.open(cam_r_index, cv::CAP_V4L2);
    if (!cam_l_.isOpened()) {
      throw std::runtime_error("Could not open left camera /dev/video" + std::to_string(cam_l_index));
    }
    if (!cam_r_.isOpened()) {
      throw std::runtime_error("Could not open right camera /dev/video" + std::to_string(cam_r_index));
    }
    for (cv::VideoCapture * cam : {&cam_l_, &cam_r_}) {
      if (use_mjpg) {
        // MJPG keeps two USB cameras from saturating the bus
        cam->set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));
      }
      cam->set(cv::CAP_PROP_FRAME_WIDTH, map_size_.width);
      cam->set(cv::CAP_PROP_FRAME_HEIGHT, map_size_.height);
      cam->set(cv::CAP_PROP_BUFFERSIZE, 1);
    }
    RCLCPP_INFO(get_logger(), "Left camera:  %.0fx%.0f",
      cam_l_.get(cv::CAP_PROP_FRAME_WIDTH), cam_l_.get(cv::CAP_PROP_FRAME_HEIGHT));
    RCLCPP_INFO(get_logger(), "Right camera: %.0fx%.0f",
      cam_r_.get(cv::CAP_PROP_FRAME_WIDTH), cam_r_.get(cv::CAP_PROP_FRAME_HEIGHT));

    // ---------- publishers ----------
    anaglyph_pub_ = create_publisher<sensor_msgs::msg::Image>(anaglyph_topic, 10);
    if (publish_rectified_) {
      left_pub_ = create_publisher<sensor_msgs::msg::Image>(left_topic, 10);
      right_pub_ = create_publisher<sensor_msgs::msg::Image>(right_topic, 10);
    }

    // ---------- live parameter updates ----------
    param_cb_ = add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "tx") {
            tx_ = static_cast<int>(p.as_int());
            RCLCPP_INFO(get_logger(), "tx = %d", tx_);
          } else if (p.get_name() == "ty") {
            ty_ = static_cast<int>(p.as_int());
            RCLCPP_INFO(get_logger(), "ty = %d", ty_);
          }
        }
        return result;
      });

    // ---------- timer ----------
    timer_ = create_wall_timer(
      std::chrono::milliseconds(static_cast<int>(1000.0 / fps)),
      std::bind(&StereoAnaglyphNode::on_timer, this));

    RCLCPP_INFO(get_logger(), "Publishing anaglyph on %s at %.1f FPS",
      anaglyph_pub_->get_topic_name(), fps);
  }

private:
  void on_timer()
  {
    // grab() both first, then retrieve(): keeps the two frames closer in time
    if (!cam_l_.grab() || !cam_r_.grab()) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Could not grab frames from both cameras");
      return;
    }
    cv::Mat frame_l, frame_r;
    if (!cam_l_.retrieve(frame_l) || !cam_r_.retrieve(frame_r)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
        "Could not retrieve frames from both cameras");
      return;
    }

    if (frame_l.size() != map_size_ || frame_r.size() != map_size_) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000,
        "Camera frame size (%dx%d / %dx%d) does not match calibration maps (%dx%d). "
        "Your cameras may not support that resolution.",
        frame_l.cols, frame_l.rows, frame_r.cols, frame_r.rows,
        map_size_.width, map_size_.height);
      return;
    }

    // rectification (INTER_LINEAR instead of LANCZOS4: much faster, fine for live video)
    cv::Mat left_rect, right_rect;
    cv::remap(frame_l, left_rect, left_map1_, left_map2_, cv::INTER_LINEAR, cv::BORDER_CONSTANT);
    cv::remap(frame_r, right_rect, right_map1_, right_map2_, cv::INTER_LINEAR, cv::BORDER_CONSTANT);

    // horizontal/vertical shift to tune depth perception
    const cv::Mat t_right = (cv::Mat_<double>(2, 3) << 1, 0, tx_, 0, 1, ty_);
    const cv::Mat t_left = (cv::Mat_<double>(2, 3) << 1, 0, -tx_, 0, 1, ty_);
    cv::Mat right_shifted, left_shifted;
    cv::warpAffine(right_rect, right_shifted, t_right, right_rect.size());
    cv::warpAffine(left_rect, left_shifted, t_left, left_rect.size());

    // red/cyan anaglyph (BGR): B,G from the right image, R from the left image
    cv::Mat left_split[3], right_split[3];
    cv::split(left_shifted, left_split);
    cv::split(right_shifted, right_split);
    std::vector<cv::Mat> channels{right_split[0], right_split[1], left_split[2]};
    cv::Mat anaglyph;
    cv::merge(channels, anaglyph);

    // publish
    std_msgs::msg::Header header;
    header.stamp = now();
    header.frame_id = frame_id_;

    anaglyph_pub_->publish(*cv_bridge::CvImage(header, "bgr8", anaglyph).toImageMsg());
    if (publish_rectified_) {
      left_pub_->publish(*cv_bridge::CvImage(header, "bgr8", left_rect).toImageMsg());
      right_pub_->publish(*cv_bridge::CvImage(header, "bgr8", right_rect).toImageMsg());
    }
  }

  // calibration
  cv::Mat left_map1_, left_map2_, right_map1_, right_map2_;
  cv::Size map_size_;

  // cameras
  cv::VideoCapture cam_l_, cam_r_;

  // state
  int tx_{0};
  int ty_{0};
  bool publish_rectified_{false};
  std::string frame_id_;

  // ROS
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr anaglyph_pub_, left_pub_, right_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  OnSetParametersCallbackHandle::SharedPtr param_cb_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<StereoAnaglyphNode>());
  } catch (const std::exception & e) {
    RCLCPP_FATAL(rclcpp::get_logger("stereo_anaglyph_node"), "%s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}