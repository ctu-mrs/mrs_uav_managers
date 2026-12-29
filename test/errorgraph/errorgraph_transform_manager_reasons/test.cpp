#include <rclcpp/rclcpp.hpp>

#include <mrs_uav_testing/test_generic.h>
#include <mrs_msgs/msg/errorgraph_element_array.hpp>
#include <mrs_msgs/msg/errorgraph_error.hpp>
#include <mrs_msgs/msg/float64_stamped.hpp>
#include <mrs_msgs/msg/uav_state.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <nav_msgs/msg/odometry.hpp>

#include <limits>
#include <mutex>
#include <string>
#include <vector>

// NaN on several transform_manager inputs (incl. a TfSource) at once: each must be reported as its own error

class Tester : public mrs_uav_testing::TestGeneric {

public:
  Tester();

  bool test(void);

private:
  std::mutex                                    mtx_;
  std::vector<mrs_msgs::msg::ErrorgraphElement> elements_;

  rclcpp::Subscription<mrs_msgs::msg::ErrorgraphElementArray>::SharedPtr sub_;

  rclcpp::Publisher<mrs_msgs::msg::UavState>::SharedPtr       pub_uav_state_;
  rclcpp::Publisher<mrs_msgs::msg::Float64Stamped>::SharedPtr pub_height_agl_;
  rclcpp::Publisher<sensor_msgs::msg::NavSatFix>::SharedPtr   pub_gnss_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr       pub_gps_garmin_odom_;

  void publishNans();

  static bool hasError(const mrs_msgs::msg::ErrorgraphElement &element, const std::string &text);
  static bool hasErrorContaining(const mrs_msgs::msg::ErrorgraphElement &element, const std::string &part);

  bool gotAllErrors();
};

Tester::Tester() : mrs_uav_testing::TestGeneric() {

  sub_ = node_->create_subscription<mrs_msgs::msg::ErrorgraphElementArray>(
      "/uav1/errors", 100, [this](const mrs_msgs::msg::ErrorgraphElementArray::SharedPtr msg) {
        std::scoped_lock lck(mtx_);
        for (const auto &element : msg->elements) {
          if (element.source_node.node == "TransformManager" && element.source_node.component == "main") {
            elements_.push_back(element);
          }
        }
      });

  pub_uav_state_  = node_->create_publisher<mrs_msgs::msg::UavState>("/uav1/estimation_manager/uav_state", 10);
  pub_height_agl_ = node_->create_publisher<mrs_msgs::msg::Float64Stamped>("/uav1/estimation_manager/height_agl", 10);
  pub_gnss_       = node_->create_publisher<sensor_msgs::msg::NavSatFix>("/uav1/hw_api/gnss", 10);

  // a TfSource input (gps_garmin is the only estimator in this test)
  pub_gps_garmin_odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/uav1/estimation_manager/gps_garmin/odom", 10);
}

void Tester::publishNans() {

  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto   now = clock_->now();

  mrs_msgs::msg::UavState uav_state;
  uav_state.header.stamp         = now;
  uav_state.header.frame_id      = "uav1/gps_garmin_origin";
  uav_state.child_frame_id       = "uav1/fcu";
  uav_state.estimator_horizontal = "gps_garmin";
  uav_state.pose.position.x      = nan;
  uav_state.pose.orientation.w   = 1.0;
  pub_uav_state_->publish(uav_state);

  mrs_msgs::msg::Float64Stamped height_agl;
  height_agl.header.stamp    = now;
  height_agl.header.frame_id = "uav1/garmin_agl_origin";
  height_agl.value           = nan;
  pub_height_agl_->publish(height_agl);

  sensor_msgs::msg::NavSatFix gnss;
  gnss.header.stamp  = now;
  gnss.status.status = sensor_msgs::msg::NavSatStatus::STATUS_FIX;
  gnss.latitude      = nan;
  gnss.longitude     = 14.0;
  gnss.altitude      = 300.0;
  pub_gnss_->publish(gnss);

  nav_msgs::msg::Odometry odom;
  odom.header.stamp            = now;
  odom.header.frame_id         = "uav1/gps_garmin_origin";
  odom.child_frame_id          = "uav1/fcu";
  odom.pose.pose.position.x    = nan;
  odom.pose.pose.orientation.w = 1.0;
  pub_gps_garmin_odom_->publish(odom);
}

bool Tester::hasError(const mrs_msgs::msg::ErrorgraphElement &element, const std::string &text) {
  for (const auto &error : element.errors) {
    if (error.type == mrs_msgs::msg::ErrorgraphError::TYPE_GENERAL && error.description == text) {
      return true;
    }
  }
  return false;
}

bool Tester::hasErrorContaining(const mrs_msgs::msg::ErrorgraphElement &element, const std::string &part) {
  for (const auto &error : element.errors) {
    if (error.type == mrs_msgs::msg::ErrorgraphError::TYPE_GENERAL && error.description.find(part) != std::string::npos) {
      return true;
    }
  }
  return false;
}

bool Tester::gotAllErrors() {

  std::scoped_lock lck(mtx_);

  for (const auto &element : elements_) {

    const bool uav_state  = hasErrorContaining(element, "NaN in UAV state");
    const bool height_agl = hasError(element, "NaN in AGL height, height_agl not published");
    const bool gnss       = hasError(element, "NaN in GNSS, UTM not computed");
    const bool gps_garmin = hasError(element, "NaN in gps_garmin odometry, TF not published");

    if (uav_state && height_agl && gnss && gps_garmin) {
      return true;
    }
  }

  return false;
}

bool Tester::test(void) {

  // 10 Hz until all four errors are reported, at most 60 s
  for (int i = 0; i < 600 && rclcpp::ok(); i++) {

    publishNans();
    sleep(0.1);

    if (gotAllErrors()) {
      RCLCPP_INFO(node_->get_logger(), "SUCCESS: NaN in UAV state, AGL height, GNSS and gps_garmin odometry reported as separate errors");
      return true;
    }
  }

  std::scoped_lock lck(mtx_);

  RCLCPP_ERROR(node_->get_logger(), "FAILED: no TransformManager.main element with all four errors (%zu elements received)", elements_.size());
  for (const auto &element : elements_) {
    for (const auto &error : element.errors) {
      RCLCPP_ERROR(node_->get_logger(), "  got: '%s'", error.description.c_str());
    }
  }

  return false;
}

int main(int argc, char *argv[]) {

  rclcpp::init(argc, argv);

  Tester tester;

  bool test_result = tester.test();

  tester.sleep(2.0);

  std::cout << "Test: reporting test results" << std::endl;

  tester.reportTestResult(test_result);

  tester.join();
}
