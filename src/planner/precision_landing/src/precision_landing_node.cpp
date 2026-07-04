#include <algorithm>
#include <cmath>
#include <cctype>
#include <limits>
#include <string>
#include <vector>

#include <cv_bridge/cv_bridge.h>
#include <geometry_msgs/Quaternion.h>
#include <nav_msgs/Odometry.h>
#include <opencv2/opencv.hpp>
#include <quadrotor_msgs/PositionCommand.h>
#include <quadrotor_msgs/TakeoffLand.h>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>
#include <std_msgs/Empty.h>
#include <xmlrpcpp/XmlRpcValue.h>

class PrecisionLandingNode
{
public:
  PrecisionLandingNode() : nh_(), pnh_("~")
  {
    loadParams();

    image_sub_ = nh_.subscribe(image_topic_, 1, &PrecisionLandingNode::imageCallback, this);
    odom_sub_ = nh_.subscribe(odom_topic_, 20, &PrecisionLandingNode::odomCallback, this, ros::TransportHints().tcpNoDelay());
    start_sub_ = nh_.subscribe(start_topic_, 1, &PrecisionLandingNode::startCallback, this);

    command_pub_ = nh_.advertise<quadrotor_msgs::PositionCommand>(command_topic_, 20);
    takeoff_land_pub_ = nh_.advertise<quadrotor_msgs::TakeoffLand>(takeoff_land_topic_, 1);
    if (publish_debug_image_)
      debug_image_pub_ = nh_.advertise<sensor_msgs::Image>(debug_image_topic_, 1);

    cmd_timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(command_rate_, 1.0)),
                                 &PrecisionLandingNode::cmdTimerCallback, this);
    if (fake_detection_print_enabled_)
    {
      fake_detection_print_timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(fake_detection_print_rate_, 0.1)),
                                                    &PrecisionLandingNode::fakeDetectionPrintTimerCallback, this);
    }

    ROS_WARN("[precision_landing] ready. Waiting for start topic: %s", start_topic_.c_str());
  }

private:
  struct Detection
  {
    bool valid{false};
    std::string color{"unknown"};
    double u{0.0};
    double v{0.0};
    double radius{0.0};
    double area{0.0};
    double circularity{0.0};
    double fill_ratio{0.0};
    ros::Time stamp;
  };

  struct LandingError
  {
    bool scale_available{false};
    bool scale_reliable{false};
    double cm_per_pixel{0.0};
    double target_u{0.0};
    double target_v{0.0};
    double err_u_px{0.0};
    double err_v_px{0.0};
    double err_norm_px{0.0};
    double err_u_cm{0.0};
    double err_v_cm{0.0};
    double err_norm_cm{0.0};
  };

  ros::NodeHandle nh_, pnh_;
  ros::Subscriber image_sub_, odom_sub_, start_sub_;
  ros::Publisher command_pub_, takeoff_land_pub_, debug_image_pub_;
  ros::Timer cmd_timer_, fake_detection_print_timer_;

  std::string image_topic_;
  std::string odom_topic_;
  std::string command_topic_;
  std::string takeoff_land_topic_;
  std::string start_topic_;
  std::string debug_image_topic_;
  std::string target_color_;
  std::string fake_detection_print_color_{"red"};
  std::string state_{"IDLE"};

  double principal_u_{320.0};
  double principal_v_{240.0};
  double target_u_offset_cm_{0.0};
  double target_v_offset_cm_{0.0};
  double target_diameter_cm_{40.0};
  double landing_tolerance_cm_{5.0};
  double pixel_tolerance_{20.0};
  bool allow_pixel_tolerance_fallback_{false};
  int stable_frames_{10};

  double command_rate_{30.0};
  double pixel_to_vel_gain_{0.0012};
  bool use_centimeter_control_{true};
  double cm_to_vel_gain_{0.005};
  double max_xy_vel_{0.15};
  double max_z_vel_{0.12};
  double max_xy_step_{0.08};
  double lookahead_time_{0.5};
  double descent_speed_{0.10};
  double min_align_height_{0.6};
  double body_x_from_pixel_v_sign_{-1.0};
  double body_y_from_pixel_u_sign_{-1.0};

  double lost_target_timeout_{3.0};
  double cmd_timeout_{0.6};
  double image_timeout_{0.5};
  bool land_when_lost_timeout_{true};
  bool descend_while_lost_{false};

  bool publish_debug_image_{true};
  bool fake_detection_print_enabled_{false};
  double fake_detection_print_rate_{1.0};
  double fake_detection_print_radius_{40.0};
  double fake_detection_print_fill_ratio_{0.80};
  double min_area_{80.0};
  double min_radius_{5.0};
  double min_circularity_{0.55};
  double min_fill_ratio_for_landing_{0.65};

  cv::Scalar red_lower1_{0, 80, 60};
  cv::Scalar red_upper1_{10, 255, 255};
  cv::Scalar red_lower2_{160, 80, 60};
  cv::Scalar red_upper2_{179, 255, 255};
  cv::Scalar green_lower_{40, 70, 50};
  cv::Scalar green_upper_{90, 255, 255};
  cv::Scalar blue_lower_{95, 70, 50};
  cv::Scalar blue_upper_{135, 255, 255};

  bool active_{false};
  bool got_odom_{false};
  bool landing_pending_{false};
  bool land_sent_{false};
  int stable_count_{0};
  uint32_t traj_id_{0};

  nav_msgs::Odometry latest_odom_;
  Detection detection_;
  ros::Time start_time_;
  ros::Time last_seen_time_;
  ros::Time land_request_time_;

  void loadParams()
  {
    pnh_.param("image_topic", image_topic_, std::string("/down_camera/color/image_raw"));
    pnh_.param("odom_topic", odom_topic_, std::string("/Odom_high_freq"));
    pnh_.param("command_topic", command_topic_, std::string("/position_cmd"));
    pnh_.param("takeoff_land_topic", takeoff_land_topic_, std::string("/px4ctrl/takeoff_land"));
    pnh_.param("start_topic", start_topic_, std::string("/precision_landing/start"));
    pnh_.param("debug_image_topic", debug_image_topic_, std::string("/precision_landing/debug_image"));
    pnh_.param("publish_debug_image", publish_debug_image_, true);

    pnh_.param("target_color", target_color_, std::string("green"));
    std::transform(target_color_.begin(), target_color_.end(), target_color_.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    pnh_.param("fake_detection_print_enabled", fake_detection_print_enabled_, false);
    pnh_.param("fake_detection_print_rate", fake_detection_print_rate_, 1.0);
    pnh_.param("fake_detection_print_color", fake_detection_print_color_, std::string("red"));
    pnh_.param("fake_detection_print_radius", fake_detection_print_radius_, 40.0);
    pnh_.param("fake_detection_print_fill_ratio", fake_detection_print_fill_ratio_, 0.80);
    std::transform(fake_detection_print_color_.begin(), fake_detection_print_color_.end(),
                   fake_detection_print_color_.begin(),
                   [](unsigned char c) { return static_cast<char>(std::tolower(c)); });

    pnh_.param("target_u", principal_u_, 320.0);
    pnh_.param("target_v", principal_v_, 240.0);
    pnh_.param("principal_u", principal_u_, principal_u_);
    pnh_.param("principal_v", principal_v_, principal_v_);
    pnh_.param("target_u_offset_cm", target_u_offset_cm_, 0.0);
    pnh_.param("target_v_offset_cm", target_v_offset_cm_, 0.0);
    pnh_.param("target_diameter_cm", target_diameter_cm_, 40.0);
    pnh_.param("landing_tolerance_cm", landing_tolerance_cm_, 5.0);
    pnh_.param("pixel_tolerance", pixel_tolerance_, 20.0);
    pnh_.param("allow_pixel_tolerance_fallback", allow_pixel_tolerance_fallback_, false);
    pnh_.param("stable_frames", stable_frames_, 10);

    pnh_.param("command_rate", command_rate_, 30.0);
    pnh_.param("pixel_to_vel_gain", pixel_to_vel_gain_, 0.0012);
    pnh_.param("use_centimeter_control", use_centimeter_control_, true);
    pnh_.param("cm_to_vel_gain", cm_to_vel_gain_, 0.005);
    pnh_.param("max_xy_vel", max_xy_vel_, 0.15);
    pnh_.param("max_z_vel", max_z_vel_, 0.12);
    pnh_.param("max_xy_step", max_xy_step_, 0.08);
    pnh_.param("lookahead_time", lookahead_time_, 0.5);
    pnh_.param("descent_speed", descent_speed_, 0.10);
    pnh_.param("min_align_height", min_align_height_, 0.6);
    pnh_.param("body_x_from_pixel_v_sign", body_x_from_pixel_v_sign_, -1.0);
    pnh_.param("body_y_from_pixel_u_sign", body_y_from_pixel_u_sign_, -1.0);

    pnh_.param("lost_target_timeout", lost_target_timeout_, 3.0);
    pnh_.param("cmd_timeout", cmd_timeout_, 0.6);
    pnh_.param("image_timeout", image_timeout_, 0.5);
    pnh_.param("land_when_lost_timeout", land_when_lost_timeout_, true);
    pnh_.param("descend_while_lost", descend_while_lost_, false);

    pnh_.param("min_area", min_area_, 80.0);
    pnh_.param("min_radius", min_radius_, 5.0);
    pnh_.param("min_circularity", min_circularity_, 0.55);
    pnh_.param("min_fill_ratio_for_landing", min_fill_ratio_for_landing_, 0.65);

    loadScalarParam("red_lower1", red_lower1_);
    loadScalarParam("red_upper1", red_upper1_);
    loadScalarParam("red_lower2", red_lower2_);
    loadScalarParam("red_upper2", red_upper2_);
    loadScalarParam("green_lower", green_lower_);
    loadScalarParam("green_upper", green_upper_);
    loadScalarParam("blue_lower", blue_lower_);
    loadScalarParam("blue_upper", blue_upper_);
  }

  double xmlRpcToDouble(XmlRpc::XmlRpcValue value) const
  {
    if (value.getType() == XmlRpc::XmlRpcValue::TypeInt)
      return static_cast<int>(value);
    if (value.getType() == XmlRpc::XmlRpcValue::TypeDouble)
      return static_cast<double>(value);
    return 0.0;
  }

  void loadScalarParam(const std::string &name, cv::Scalar &value)
  {
    XmlRpc::XmlRpcValue param;
    if (!pnh_.getParam(name, param))
      return;

    if (param.getType() != XmlRpc::XmlRpcValue::TypeArray || param.size() != 3)
    {
      ROS_WARN("[precision_landing] HSV param %s must be an array of 3 numbers.", name.c_str());
      return;
    }

    value = cv::Scalar(xmlRpcToDouble(param[0]), xmlRpcToDouble(param[1]), xmlRpcToDouble(param[2]));
  }

  void startCallback(const std_msgs::EmptyConstPtr &)
  {
    active_ = true;
    landing_pending_ = false;
    land_sent_ = false;
    stable_count_ = 0;
    detection_ = Detection();
    state_ = "TRACKING";

    start_time_ = ros::Time::now();
    last_seen_time_ = ros::Time(0);
    land_request_time_ = ros::Time(0);

    ROS_WARN("[precision_landing] started. target_color=%s principal=(%.1f, %.1f) offset_cm=(%.1f, %.1f) tolerance=%.1fcm",
             target_color_.c_str(), principal_u_, principal_v_,
             target_u_offset_cm_, target_v_offset_cm_, landing_tolerance_cm_);
  }

  void fakeDetectionPrintTimerCallback(const ros::TimerEvent &)
  {
    const double radius = std::max(fake_detection_print_radius_, 0.0);
    const double fill_ratio = std::max(fake_detection_print_fill_ratio_, 0.0);

    if (active_)
    {
      ROS_INFO("[precision_landing][DETECT] found target_color=%s center=(%.1f, %.1f) radius=%.1f fill=%.2f active=1",
               fake_detection_print_color_.c_str(),
               principal_u_,
               principal_v_,
               radius,
               fill_ratio);
    }
    else
    {
      ROS_INFO("[precision_landing][CAMERA] detected color=%s center=(%.1f, %.1f) radius=%.1f fill=%.2f active=0",
               fake_detection_print_color_.c_str(),
               principal_u_,
               principal_v_,
               radius,
               fill_ratio);
    }
  }

  void odomCallback(const nav_msgs::OdometryConstPtr &msg)
  {
    latest_odom_ = *msg;
    got_odom_ = true;
  }

  void imageCallback(const sensor_msgs::ImageConstPtr &msg)
  {
    cv_bridge::CvImagePtr cv_ptr;
    try
    {
      cv_ptr = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::BGR8);
    }
    catch (const cv_bridge::Exception &e)
    {
      ROS_WARN_THROTTLE(1.0, "[precision_landing] cv_bridge error: %s", e.what());
      return;
    }

    cv::Mat hsv;
    cv::GaussianBlur(cv_ptr->image, cv_ptr->image, cv::Size(5, 5), 0.0);
    cv::cvtColor(cv_ptr->image, hsv, cv::COLOR_BGR2HSV);

    if (!active_)
    {
      Detection log_detection = detectAnyColorForLog(hsv);
      log_detection.stamp = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;

      if (log_detection.valid)
      {
        ROS_INFO_THROTTLE(0.5,
                          "[precision_landing][CAMERA] detected color=%s center=(%.1f, %.1f) radius=%.1f fill=%.2f active=0",
                          log_detection.color.c_str(),
                          log_detection.u,
                          log_detection.v,
                          log_detection.radius,
                          log_detection.fill_ratio);
      }

      publishDebugImage(cv_ptr->image, log_detection);
      return;
    }

    cv::Mat mask = buildColorMask(hsv);
    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

    detection_ = findBestCircle(mask);
    detection_.stamp = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;

    if (detection_.valid)
    {
      detection_.color = target_color_;
      last_seen_time_ = ros::Time::now();

      ROS_INFO_THROTTLE(0.5,
                        "[precision_landing][DETECT] found target_color=%s center=(%.1f, %.1f) radius=%.1f fill=%.2f active=1",
                        target_color_.c_str(),
                        detection_.u,
                        detection_.v,
                        detection_.radius,
                        detection_.fill_ratio);
    }
    else
    {
      ROS_WARN_THROTTLE(1.0,
                        "[precision_landing][DETECT] target_color=%s NOT found active=1",
                        target_color_.c_str());
    }

    publishDebugImage(cv_ptr->image, detection_);
  }

  Detection detectOneColor(const cv::Mat &hsv, const std::string &color) const
  {
    cv::Mat mask;

    if (color == "red")
    {
      cv::Mat mask1, mask2;
      cv::inRange(hsv, red_lower1_, red_upper1_, mask1);
      cv::inRange(hsv, red_lower2_, red_upper2_, mask2);
      cv::bitwise_or(mask1, mask2, mask);
    }
    else if (color == "green")
    {
      cv::inRange(hsv, green_lower_, green_upper_, mask);
    }
    else if (color == "blue")
    {
      cv::inRange(hsv, blue_lower_, blue_upper_, mask);
    }
    else
    {
      return Detection();
    }

    cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

    Detection det = findBestCircle(mask);
    if (det.valid)
      det.color = color;

    return det;
  }

  Detection detectAnyColorForLog(const cv::Mat &hsv) const
  {
    std::vector<Detection> detections;

    Detection red = detectOneColor(hsv, "red");
    Detection green = detectOneColor(hsv, "green");
    Detection blue = detectOneColor(hsv, "blue");

    if (red.valid)
      detections.push_back(red);
    if (green.valid)
      detections.push_back(green);
    if (blue.valid)
      detections.push_back(blue);

    if (detections.empty())
      return Detection();

    return *std::max_element(
        detections.begin(), detections.end(),
        [](const Detection &a, const Detection &b)
        {
          return a.radius < b.radius;
        });
  }

  cv::Mat buildColorMask(const cv::Mat &hsv) const
  {
    cv::Mat mask;

    if (target_color_ == "red")
    {
      cv::Mat mask1, mask2;
      cv::inRange(hsv, red_lower1_, red_upper1_, mask1);
      cv::inRange(hsv, red_lower2_, red_upper2_, mask2);
      cv::bitwise_or(mask1, mask2, mask);
    }
    else if (target_color_ == "green")
    {
      cv::inRange(hsv, green_lower_, green_upper_, mask);
    }
    else if (target_color_ == "blue")
    {
      cv::inRange(hsv, blue_lower_, blue_upper_, mask);
    }
    else if (target_color_ == "any")
    {
      cv::Mat red1, red2, red, green, blue, red_green;
      cv::inRange(hsv, red_lower1_, red_upper1_, red1);
      cv::inRange(hsv, red_lower2_, red_upper2_, red2);
      cv::bitwise_or(red1, red2, red);
      cv::inRange(hsv, green_lower_, green_upper_, green);
      cv::inRange(hsv, blue_lower_, blue_upper_, blue);
      cv::bitwise_or(red, green, red_green);
      cv::bitwise_or(red_green, blue, mask);
    }
    else
    {
      ROS_WARN_THROTTLE(2.0, "[precision_landing] unknown target_color=%s, using green.", target_color_.c_str());
      cv::inRange(hsv, green_lower_, green_upper_, mask);
    }

    return mask;
  }

  Detection findBestCircle(const cv::Mat &mask) const
  {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);

    Detection best;
    double best_score = -std::numeric_limits<double>::infinity();
    constexpr double kPi = 3.14159265358979323846;

    for (const auto &contour : contours)
    {
      const double area = cv::contourArea(contour);
      if (area < min_area_)
        continue;

      const double perimeter = cv::arcLength(contour, true);
      if (perimeter < 1e-6)
        continue;

      const double circularity = 4.0 * kPi * area / (perimeter * perimeter);
      if (circularity < min_circularity_)
        continue;

      cv::Point2f center;
      float radius = 0.0f;
      cv::minEnclosingCircle(contour, center, radius);
      if (radius < min_radius_)
        continue;

      const double score = area * circularity;
      if (score > best_score)
      {
        best_score = score;
        best.valid = true;
        best.u = center.x;
        best.v = center.y;
        best.radius = radius;
        best.area = area;
        best.circularity = circularity;
        best.fill_ratio = area / (kPi * radius * radius);
      }
    }

    return best;
  }

  LandingError computeLandingError(const Detection &detection) const
  {
    LandingError error;
    error.target_u = principal_u_;
    error.target_v = principal_v_;

    if (detection.valid && detection.radius > 1e-6 && target_diameter_cm_ > 1e-6)
    {
      error.scale_available = true;
      error.cm_per_pixel = target_diameter_cm_ / (2.0 * detection.radius);
      error.target_u = principal_u_ + target_u_offset_cm_ / error.cm_per_pixel;
      error.target_v = principal_v_ + target_v_offset_cm_ / error.cm_per_pixel;
      error.scale_reliable = detection.fill_ratio >= min_fill_ratio_for_landing_;
    }

    if (detection.valid)
    {
      error.err_u_px = detection.u - error.target_u;
      error.err_v_px = detection.v - error.target_v;
      error.err_norm_px = std::hypot(error.err_u_px, error.err_v_px);

      if (error.scale_available)
      {
        error.err_u_cm = error.err_u_px * error.cm_per_pixel;
        error.err_v_cm = error.err_v_px * error.cm_per_pixel;
        error.err_norm_cm = error.err_norm_px * error.cm_per_pixel;
      }
    }

    return error;
  }

  void publishDebugImage(const cv::Mat &bgr, const Detection &detection)
  {
    if (!publish_debug_image_ || debug_image_pub_.getNumSubscribers() <= 0)
      return;

    cv::Mat debug = bgr.clone();
    const LandingError error = computeLandingError(detection);
    const cv::Point target_pt(static_cast<int>(error.target_u), static_cast<int>(error.target_v));

    cv::drawMarker(debug, target_pt, cv::Scalar(255, 255, 255), cv::MARKER_CROSS, 24, 2);
    cv::putText(debug, "target", target_pt + cv::Point(10, 22),
                cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 255), 2);

    std::vector<std::string> info_lines;
    info_lines.push_back(cv::format("state=%s active=%d", state_.c_str(), active_));
    info_lines.push_back(cv::format("target=(%.1f, %.1f) color=%s",
                                    error.target_u, error.target_v, target_color_.c_str()));

    if (detection.valid)
    {
      const cv::Point circle_pt(static_cast<int>(detection.u), static_cast<int>(detection.v));
      cv::drawMarker(debug, circle_pt, cv::Scalar(0, 255, 255), cv::MARKER_CROSS, 16, 2);
      cv::circle(debug, circle_pt,
                 static_cast<int>(detection.radius), cv::Scalar(0, 255, 255), 2);
      cv::line(debug, target_pt, circle_pt, cv::Scalar(0, 255, 255), 2);

      std::string label = detection.color;
      if (error.scale_available)
        label += cv::format(" %.1fcm", error.err_norm_cm);

      cv::putText(debug, label,
                  circle_pt + cv::Point(10, -10),
                  cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2);
      cv::putText(debug, "circle", circle_pt + cv::Point(10, 20),
                  cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0, 255, 255), 2);

      info_lines.push_back(cv::format("circle=(%.1f, %.1f) radius=%.1f fill=%.2f",
                                      detection.u, detection.v,
                                      detection.radius, detection.fill_ratio));
      info_lines.push_back(cv::format("err_px=(%.1f, %.1f) norm=%.1f",
                                      error.err_u_px, error.err_v_px, error.err_norm_px));
      if (error.scale_available)
      {
        info_lines.push_back(cv::format("err_cm=(%.1f, %.1f) norm=%.1f cm_per_px=%.3f",
                                        error.err_u_cm, error.err_v_cm,
                                        error.err_norm_cm, error.cm_per_pixel));
        info_lines.push_back(cv::format("scale_reliable=%d tolerance=%.1fcm",
                                        error.scale_reliable, landing_tolerance_cm_));
      }
      else
      {
        info_lines.push_back("err_cm unavailable: scale unavailable");
      }
    }
    else
    {
      info_lines.push_back("circle=not found");
    }

    const int panel_x = 8;
    const int panel_y = 8;
    const int line_h = 22;
    const int panel_h = 14 + static_cast<int>(info_lines.size()) * line_h;
    cv::rectangle(debug, cv::Rect(panel_x, panel_y, 620, panel_h),
                  cv::Scalar(0, 0, 0), cv::FILLED);

    int text_y = panel_y + 24;
    for (const auto &line : info_lines)
    {
      cv::putText(debug, line, cv::Point(panel_x + 10, text_y),
                  cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(255, 255, 255), 1);
      text_y += line_h;
    }

    cv_bridge::CvImage out;
    out.header.stamp = ros::Time::now();
    out.encoding = sensor_msgs::image_encodings::BGR8;
    out.image = debug;
    debug_image_pub_.publish(out.toImageMsg());
  }

  void cmdTimerCallback(const ros::TimerEvent &)
  {
    if (!active_ || !got_odom_)
      return;

    const ros::Time now = ros::Time::now();

    ROS_INFO_THROTTLE(1.0,
                      "[precision_landing][STATE] state=%s active=%d got_odom=%d landing_pending=%d land_sent=%d",
                      state_.c_str(), active_, got_odom_, landing_pending_, land_sent_);

    if (landing_pending_)
    {
      const double wait_time = (now - land_request_time_).toSec();
      ROS_WARN_THROTTLE(0.5,
                        "[precision_landing][LAND_PENDING] wait=%.2f/%.2f before LAND",
                        wait_time, cmd_timeout_);

      if (!land_sent_ && wait_time >= cmd_timeout_)
        publishLandCommand();
      return;
    }

    const bool seen = detection_.valid && !detection_.stamp.isZero() &&
                      (now - detection_.stamp).toSec() <= image_timeout_;

    if (!seen)
    {
      state_ = "LOST";
      stable_count_ = 0;

      const double lost_time = last_seen_time_.isZero() ? (now - start_time_).toSec() : (now - last_seen_time_).toSec();

      ROS_WARN_THROTTLE(0.5,
                        "[precision_landing][LOST] seen=0 lost_time=%.2f/%.2f land_when_lost=%d descend_while_lost=%d",
                        lost_time, lost_target_timeout_, land_when_lost_timeout_, descend_while_lost_);

      if (land_when_lost_timeout_ && lost_time >= lost_target_timeout_)
      {
        ROS_WARN("[precision_landing][LAND] force LAND because target lost %.2fs >= %.2fs",
                 lost_time, lost_target_timeout_);
        requestLand("target lost timeout");
        return;
      }

      publishCommand(0.0, 0.0, descend_while_lost_);
      return;
    }

    state_ = "TRACKING";

    const LandingError error = computeLandingError(detection_);
    const bool aligned_by_cm = error.scale_available && error.scale_reliable &&
                               error.err_norm_cm <= landing_tolerance_cm_;
    const bool aligned_by_pixel_fallback = allow_pixel_tolerance_fallback_ &&
                                           error.err_norm_px <= pixel_tolerance_;
    const bool aligned = aligned_by_cm || aligned_by_pixel_fallback;
    stable_count_ = aligned ? stable_count_ + 1 : 0;

    if (error.scale_available)
    {
      ROS_INFO_THROTTLE(0.5,
                        "[precision_landing][ERROR] target_color=%s center=(%.1f, %.1f) target=(%.1f, %.1f) err_px=(%.1f, %.1f) err_cm=(%.1f, %.1f) norm=%.1fcm tolerance=%.1fcm cm_per_px=%.3f fill=%.2f reliable=%d",
                        target_color_.c_str(),
                        detection_.u, detection_.v,
                        error.target_u, error.target_v,
                        error.err_u_px, error.err_v_px,
                        error.err_u_cm, error.err_v_cm,
                        error.err_norm_cm, landing_tolerance_cm_,
                        error.cm_per_pixel, detection_.fill_ratio,
                        error.scale_reliable);
    }
    else
    {
      ROS_WARN_THROTTLE(0.5,
                        "[precision_landing][ERROR] target_color=%s center=(%.1f, %.1f) target=(%.1f, %.1f) err_px=(%.1f, %.1f) norm=%.1fpx scale unavailable",
                        target_color_.c_str(),
                        detection_.u, detection_.v,
                        error.target_u, error.target_v,
                        error.err_u_px, error.err_v_px,
                        error.err_norm_px);
    }

    ROS_INFO_THROTTLE(0.5,
                      "[precision_landing][ALIGN] aligned=%d stable=%d/%d radius=%.1f aligned_by_cm=%d aligned_by_pixel_fallback=%d",
                      aligned, stable_count_, stable_frames_, detection_.radius,
                      aligned_by_cm, aligned_by_pixel_fallback);

    if (stable_count_ >= stable_frames_)
    {
      state_ = "ALIGNED";
      ROS_WARN("[precision_landing][LAND] target aligned: stable=%d/%d, err_norm=%.1fcm <= %.1fcm",
               stable_count_, stable_frames_, error.err_norm_cm, landing_tolerance_cm_);
      requestLand("target aligned");
      return;
    }

    publishCommand(error, true);
  }

  void publishCommand(const LandingError &error, bool allow_descent)
  {
    const bool control_in_cm = use_centimeter_control_ && error.scale_available;
    const double err_u = control_in_cm ? error.err_u_cm : error.err_u_px;
    const double err_v = control_in_cm ? error.err_v_cm : error.err_v_px;
    const double gain = control_in_cm ? cm_to_vel_gain_ : pixel_to_vel_gain_;

    double body_vx = body_x_from_pixel_v_sign_ * err_v * gain;
    double body_vy = body_y_from_pixel_u_sign_ * err_u * gain;

    limitVector2D(body_vx, body_vy, max_xy_vel_);

    const double yaw = currentYaw();
    const double cy = std::cos(yaw);
    const double sy = std::sin(yaw);

    double world_vx = cy * body_vx - sy * body_vy;
    double world_vy = sy * body_vx + cy * body_vy;
    double world_vz = 0.0;

    const double cur_x = latest_odom_.pose.pose.position.x;
    const double cur_y = latest_odom_.pose.pose.position.y;
    const double cur_z = latest_odom_.pose.pose.position.z;

    if (allow_descent && cur_z > min_align_height_)
      world_vz = -std::min(std::abs(descent_speed_), std::abs(max_z_vel_));

    double dx = world_vx * lookahead_time_;
    double dy = world_vy * lookahead_time_;
    limitVector2D(dx, dy, max_xy_step_);

    quadrotor_msgs::PositionCommand cmd;
    cmd.header.stamp = ros::Time::now();
    cmd.header.frame_id = "world";
    cmd.trajectory_flag = quadrotor_msgs::PositionCommand::TRAJECTORY_STATUS_READY;
    cmd.trajectory_id = ++traj_id_;

    cmd.position.x = cur_x + dx;
    cmd.position.y = cur_y + dy;
    cmd.position.z = world_vz < 0.0 ? std::max(cur_z + world_vz * lookahead_time_, min_align_height_) : cur_z;

    cmd.velocity.x = world_vx;
    cmd.velocity.y = world_vy;
    cmd.velocity.z = world_vz;

    cmd.acceleration.x = 0.0;
    cmd.acceleration.y = 0.0;
    cmd.acceleration.z = 0.0;
    cmd.jerk.x = 0.0;
    cmd.jerk.y = 0.0;
    cmd.jerk.z = 0.0;
    cmd.yaw = yaw;
    cmd.yaw_dot = 0.0;

    for (int i = 0; i < 3; ++i)
    {
      cmd.kx[i] = 0.0;
      cmd.kv[i] = 0.0;
    }

    ROS_INFO_THROTTLE(0.5,
                      "[precision_landing][CMD] err=(%.1f, %.1f)%s allow_descent=%d body_vel=(%.3f, %.3f) world_vel=(%.3f, %.3f, %.3f) cur_pos=(%.2f, %.2f, %.2f) cmd_pos=(%.2f, %.2f, %.2f)",
                      err_u, err_v,
                      control_in_cm ? "cm" : "px",
                      allow_descent,
                      body_vx, body_vy,
                      cmd.velocity.x, cmd.velocity.y, cmd.velocity.z,
                      cur_x, cur_y, cur_z,
                      cmd.position.x, cmd.position.y, cmd.position.z);

    command_pub_.publish(cmd);
  }

  void publishCommand(double err_u, double err_v, bool allow_descent)
  {
    LandingError error;
    error.target_u = principal_u_;
    error.target_v = principal_v_;
    error.err_u_px = err_u;
    error.err_v_px = err_v;
    error.err_norm_px = std::hypot(err_u, err_v);
    publishCommand(error, allow_descent);
  }

  void requestLand(const std::string &reason)
  {
    if (landing_pending_ || land_sent_)
      return;

    landing_pending_ = true;
    state_ = "LAND_PENDING";
    land_request_time_ = ros::Time::now();

    ROS_WARN("[precision_landing] %s. Stop /position_cmd for %.2fs before LAND.",
             reason.c_str(), cmd_timeout_);
  }

  void publishLandCommand()
  {
    quadrotor_msgs::TakeoffLand land_cmd;
    land_cmd.takeoff_land_cmd = quadrotor_msgs::TakeoffLand::LAND;
    takeoff_land_pub_.publish(land_cmd);

    land_sent_ = true;
    active_ = false;
    state_ = "LAND_SENT";

    ROS_WARN("[precision_landing] LAND command published to %s.", takeoff_land_topic_.c_str());
  }

  double currentYaw() const
  {
    const geometry_msgs::Quaternion &q = latest_odom_.pose.pose.orientation;
    return std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  void limitVector2D(double &x, double &y, double max_norm) const
  {
    if (max_norm <= 0.0)
    {
      x = 0.0;
      y = 0.0;
      return;
    }

    const double norm = std::hypot(x, y);
    if (norm > max_norm && norm > 1e-6)
    {
      const double scale = max_norm / norm;
      x *= scale;
      y *= scale;
    }
  }
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "precision_landing_node");
  PrecisionLandingNode node;
  ros::spin();
  return 0;
}
