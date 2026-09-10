#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"

class GnssRepublisher : public rclcpp::Node
{
public:
  GnssRepublisher()
  : Node("gnss_republisher")
  {
    // Publisher
    pub_ = this->create_publisher<sensor_msgs::msg::NavSatFix>("/gps/fix", 10);

    // Subscriber
    sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
      "gnss", 10,
      std::bind(&GnssRepublisher::gnss_callback, this, std::placeholders::_1)
    );
  }

private:
  void gnss_callback(const sensor_msgs::msg::NavSatFix::SharedPtr msg)
  {
    auto new_msg = *msg;
    new_msg.header.frame_id = "gps_link";
    pub_->publish(new_msg);
  }

  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GnssRepublisher>());
  rclcpp::shutdown();
  return 0;
}

