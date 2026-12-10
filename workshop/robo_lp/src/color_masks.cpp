#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "cv_bridge/cv_bridge.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"

static const std::vector<std::pair<std::string, std::vector<int64_t>>> kCoresPadrao = {
  {"vermelho", {170, 120, 70, 10, 255, 255}},
  {"verde", {40, 100, 50, 80, 255, 255}},
  {"azul", {100, 120, 50, 130, 255, 255}},
  {"amarelo", {20, 120, 80, 35, 255, 255}},
};

class ColorMasks : public rclcpp::Node {
public:
  ColorMasks() : Node("color_masks") {
    declare_parameter("kernel_size", 5);
    for (const auto & [cor, limites] : kCoresPadrao) {
      declare_parameter(cor, limites);
      mask_pubs_[cor] = create_publisher<sensor_msgs::msg::Image>("/vision/mask/" + cor, 10);
    }

    sub_ = create_subscription<sensor_msgs::msg::Image>(
        "/camera/image_raw", rclcpp::SensorDataQoS(),
        std::bind(&ColorMasks::on_image, this, std::placeholders::_1));
  }

private:
  static cv::Mat mascara(const cv::Mat & hsv, const std::vector<int64_t> & l) {
    cv::Mat mask;
    if (l[0] <= l[3]) {
      cv::inRange(hsv, cv::Scalar(l[0], l[1], l[2]), cv::Scalar(l[3], l[4], l[5]), mask);
    } else {
      cv::Mat m1, m2;
      cv::inRange(hsv, cv::Scalar(0, l[1], l[2]), cv::Scalar(l[3], l[4], l[5]), m1);
      cv::inRange(hsv, cv::Scalar(l[0], l[1], l[2]), cv::Scalar(179, l[4], l[5]), m2);
      cv::bitwise_or(m1, m2, mask);
    }
    return mask;
  }

  void on_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg) {
    cv::Mat frame = cv_bridge::toCvShare(msg, "bgr8")->image;
    cv::Mat hsv;
    cv::cvtColor(frame, hsv, cv::COLOR_BGR2HSV);

    const int k = static_cast<int>(get_parameter("kernel_size").as_int());
    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT, cv::Size(k, k));
    std::string pixels;

    for (const auto & [cor, padrao] : kCoresPadrao) {
      (void)padrao;
      const auto limites = get_parameter(cor).as_integer_array();
      if (limites.size() != 6) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s: são 6 números", cor.c_str());
        continue;
      }
      cv::Mat mask = mascara(hsv, limites);
      cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
      cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);

      mask_pubs_[cor]->publish(*cv_bridge::CvImage(msg->header, "mono8", mask).toImageMsg());

      int n = cv::countNonZero(mask);
      if (n > 0) {
        pixels += (pixels.empty() ? "" : ", ") + cor + ": " + std::to_string(n) + " px";
      }
    }

    if (!pixels.empty()) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "vejo %s", pixels.c_str());
    }
  }

  std::map<std::string, rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr> mask_pubs_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ColorMasks>());
  rclcpp::shutdown();
  return 0;
}
