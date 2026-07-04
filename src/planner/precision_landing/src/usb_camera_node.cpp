#include <string>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/opencv.hpp>
#include <ros/ros.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/image_encodings.h>

class UsbCameraNode
{
public:
  UsbCameraNode() : nh_(), pnh_("~")
  {
    pnh_.param("device", device_, std::string("/dev/video0"));
    pnh_.param("image_topic", image_topic_, std::string("/down_camera/color/image_raw"));
    pnh_.param("frame_id", frame_id_, std::string("down_camera"));
    pnh_.param("width", width_, 640);
    pnh_.param("height", height_, 480);
    pnh_.param("fps", fps_, 30.0);
    pnh_.param("use_mjpeg", use_mjpeg_, true);

    image_pub_ = nh_.advertise<sensor_msgs::Image>(image_topic_, 1);

    if (!openCamera())
    {
      ROS_ERROR("[usb_camera] failed to open camera device: %s", device_.c_str());
      ros::shutdown();
      return;
    }

    timer_ = nh_.createTimer(ros::Duration(1.0 / std::max(fps_, 1.0)), &UsbCameraNode::timerCallback, this);
    ROS_WARN("[usb_camera] publishing %s from %s (%dx%d @ %.1f fps)",
             image_topic_.c_str(), device_.c_str(), width_, height_, fps_);
  }

private:
  ros::NodeHandle nh_, pnh_;
  ros::Publisher image_pub_;
  ros::Timer timer_;
  cv::VideoCapture cap_;

  std::string device_;
  std::string image_topic_;
  std::string frame_id_;
  int width_{640};
  int height_{480};
  double fps_{30.0};
  bool use_mjpeg_{true};

  bool openCamera()
  {
    cap_.open(device_, cv::CAP_V4L2);
    if (!cap_.isOpened())
      cap_.open(device_);

    if (!cap_.isOpened())
      return false;

    if (use_mjpeg_)
      cap_.set(cv::CAP_PROP_FOURCC, cv::VideoWriter::fourcc('M', 'J', 'P', 'G'));

    cap_.set(cv::CAP_PROP_FRAME_WIDTH, width_);
    cap_.set(cv::CAP_PROP_FRAME_HEIGHT, height_);
    cap_.set(cv::CAP_PROP_FPS, fps_);

    return true;
  }

  void timerCallback(const ros::TimerEvent &)
  {
    if (!cap_.isOpened())
      return;

    cv::Mat frame;
    if (!cap_.read(frame) || frame.empty())
    {
      ROS_WARN_THROTTLE(1.0, "[usb_camera] empty frame from %s", device_.c_str());
      return;
    }

    if (frame.channels() == 1)
      cv::cvtColor(frame, frame, cv::COLOR_GRAY2BGR);
    else if (frame.channels() == 4)
      cv::cvtColor(frame, frame, cv::COLOR_BGRA2BGR);

    cv_bridge::CvImage out;
    out.header.stamp = ros::Time::now();
    out.header.frame_id = frame_id_;
    out.encoding = sensor_msgs::image_encodings::BGR8;
    out.image = frame;
    image_pub_.publish(out.toImageMsg());
  }
};

int main(int argc, char **argv)
{
  ros::init(argc, argv, "usb_camera_node");
  UsbCameraNode node;
  ros::spin();
  return 0;
}
