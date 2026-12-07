#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>

#include <mrs_msgs/msg/uav_info.hpp>
#include <mrs_msgs/msg/general_robot_info.hpp>
#include <mrs_msgs/msg/errorgraph_element_array.hpp>
#include <mrs_msgs/msg/errorgraph_error.hpp>
#include <mrs_msgs/msg/errorgraph.hpp>

#include <mrs_uav_testing/test_generic.h>

#include <algorithm>
#include <mutex>
#include <optional>

using namespace std::chrono_literals;

class Tester : public mrs_uav_testing::TestGeneric {

public:
  Tester() : mrs_uav_testing::TestGeneric() {
    sub_errors_ = node_->create_subscription<mrs_msgs::msg::ErrorgraphElementArray>("/uav1/errors", 100,
                                                                                    [this](const mrs_msgs::msg::ErrorgraphElementArray::SharedPtr msg) {
                                                                                      for (const auto &element : msg->elements) {
                                                                                        errorsCallback(element);
                                                                                      }
                                                                                    });
  }

  bool test(void);

private:
  rclcpp::Subscription<mrs_msgs::msg::ErrorgraphElementArray>::SharedPtr sub_errors_;
  std::mutex                                                             errors_mtx_;
  std::optional<mrs_msgs::msg::ErrorgraphElement>                        last_diagnostics_manager_msg_;
  bool                                                                   saw_any_waiting_error_ = false;

  void errorsCallback(const mrs_msgs::msg::ErrorgraphElement &element);
};

void Tester::errorsCallback(const mrs_msgs::msg::ErrorgraphElement &element) {
  std::scoped_lock lck(errors_mtx_);
  if (element.source_node.node == "DiagnosticsManager" && element.source_node.component == "main") {
    last_diagnostics_manager_msg_ = element;

    for (const auto &error : element.errors) {
      if (error.type == mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_NODE) {
        saw_any_waiting_error_ = true;
        break;
      }
    }
  }
}

bool Tester::test(void) {

  const std::string uav_name = "uav1";

  {
    auto [uhopt, message] = getUAVHandler(uav_name);

    if (!uhopt) {
      RCLCPP_ERROR(node_->get_logger(), "Failed obtain handler for '%s': '%s'", uav_name.c_str(), message.c_str());
      return false;
    }
  }

  std::shared_ptr<mrs_msgs::msg::UavInfo> received_msg;

  auto sub = node_->create_subscription<mrs_msgs::msg::UavInfo>("/" + uav_name + "/diagnostics_manager/uav_info", rclcpp::SystemDefaultsQoS(),
                                                                [&received_msg](const mrs_msgs::msg::UavInfo::SharedPtr msg) { received_msg = msg; });

  const auto deadline = node_->get_clock()->now() + rclcpp::Duration(20s);

  while (rclcpp::ok() && !received_msg && node_->get_clock()->now() < deadline) {
    sleep(0.1);
  }

  if (!received_msg) {
    RCLCPP_ERROR(node_->get_logger(),
                 "no message received on 'diagnostics_manager/uav_info' within 20s — DiagnosticsManager is not running as part of the core stack");
    return false;
  }

  std::mutex                                       general_robot_info_mtx;
  std::shared_ptr<mrs_msgs::msg::GeneralRobotInfo> general_robot_info_msg;

  auto sub2 = node_->create_subscription<mrs_msgs::msg::GeneralRobotInfo>(
      "/" + uav_name + "/diagnostics_manager/general_robot_info", rclcpp::SystemDefaultsQoS(),
      [&general_robot_info_mtx, &general_robot_info_msg](const mrs_msgs::msg::GeneralRobotInfo::SharedPtr msg) {
        std::scoped_lock lck(general_robot_info_mtx);
        general_robot_info_msg = msg;
      });

  const auto latest_general_robot_info = [&general_robot_info_mtx, &general_robot_info_msg]() {
    std::scoped_lock lck(general_robot_info_mtx);
    return general_robot_info_msg;
  };

  auto all_ok = [](const mrs_msgs::msg::PreflightStatus &s) { return s.speed_ok && s.height_ok && s.gyro_ok && s.topics_ok && s.position_valid; };

  const auto preflight_deadline = node_->get_clock()->now() + rclcpp::Duration(20s);

  while (rclcpp::ok() && node_->get_clock()->now() < preflight_deadline) {

    const auto info = latest_general_robot_info();
    if (info && all_ok(info->preflight_status)) {
      break;
    }

    sleep(0.1);
  }

  const auto preflight_info = latest_general_robot_info();

  if (!preflight_info) {
    RCLCPP_ERROR(node_->get_logger(), "no message received on 'diagnostics_manager/general_robot_info' within 20s");
    return false;
  }

  if (!all_ok(preflight_info->preflight_status)) {
    RCLCPP_ERROR(node_->get_logger(), "general_robot_info.preflight_status did not become fully ok within 20s on a healthy sim stack");
    return false;
  }

  // DiagnosticsManager reports waiting_for_node for its delegated managers, then stops once healthy.
  const int required_consecutive_clean = 3;
  int       consecutive_clean          = 0;

  const auto clean_deadline = node_->get_clock()->now() + rclcpp::Duration(90s);

  while (rclcpp::ok() && node_->get_clock()->now() < clean_deadline && consecutive_clean < required_consecutive_clean) {

    sleep(0.2);

    std::scoped_lock lck(errors_mtx_);

    if (!last_diagnostics_manager_msg_.has_value()) {
      continue;
    }

    bool has_waiting_for_node = false;
    for (const auto &error : last_diagnostics_manager_msg_->errors) {
      if (error.type == mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_NODE) {
        has_waiting_for_node = true;
        break;
      }
    }

    consecutive_clean = has_waiting_for_node ? 0 : consecutive_clean + 1;
  }

  if (consecutive_clean < required_consecutive_clean) {
    RCLCPP_ERROR(node_->get_logger(), "DiagnosticsManager still reported waiting_for_node errors on a healthy sim stack");
    return false;
  }

  {
    std::scoped_lock lck(errors_mtx_);
    if (!saw_any_waiting_error_) {
      RCLCPP_ERROR(node_->get_logger(), "never observed a waiting_for_node error, so clearing proves nothing");
      return false;
    }
  }

  // the whole errorgraph: valid ids, and general_robot_info shows errors while the graph has roots and none while it has none
  // (that the lines match the roots exactly is tested in error_lines/test.cpp; the two topics are not synchronized here)
  std::mutex                                 graph_mtx;
  std::shared_ptr<mrs_msgs::msg::Errorgraph> graph_msg;
  size_t                                     graph_msgs = 0;

  auto sub3 = node_->create_subscription<mrs_msgs::msg::Errorgraph>("/" + uav_name + "/diagnostics_manager/errorgraph", rclcpp::SystemDefaultsQoS(),
                                                                    [&](const mrs_msgs::msg::Errorgraph::SharedPtr msg) {
                                                                      std::scoped_lock lck(graph_mtx);
                                                                      graph_msg = msg;
                                                                      graph_msgs++;
                                                                    });

  const size_t required_graphs = 5;
  size_t       last_checked    = 0;
  bool         graph_roots     = false;
  bool         graph_no_roots  = false;
  bool         info_errors     = false;
  bool         info_no_errors  = false;
  const auto   graph_deadline  = node_->get_clock()->now() + rclcpp::Duration(20s);

  while (rclcpp::ok() && node_->get_clock()->now() < graph_deadline && last_checked < required_graphs) {

    sleep(0.05);

    if (const auto info = latest_general_robot_info()) {
      (info->errors.empty() ? info_no_errors : info_errors) = true;
    }

    std::shared_ptr<mrs_msgs::msg::Errorgraph> graph;
    {
      std::scoped_lock lck(graph_mtx);
      if (graph_msgs == last_checked) {
        continue;
      }
      last_checked = graph_msgs;
      graph        = graph_msg;
    }

    for (const auto &element : graph->elements) {
      for (const auto id : element.waiting_for) {
        if (std::none_of(graph->elements.begin(), graph->elements.end(), [id](const auto &other) { return other.id == id; })) {
          RCLCPP_ERROR(node_->get_logger(), "errorgraph element %u waits for the unknown element %u", element.id, id);
          return false;
        }
      }
    }

    const bool has_roots = std::any_of(graph->elements.begin(), graph->elements.end(), [](const auto &element) { return element.error_root; });
    (has_roots ? graph_roots : graph_no_roots) = true;
  }

  if (last_checked < required_graphs) {
    RCLCPP_ERROR(node_->get_logger(), "only %zu errorgraphs on 'diagnostics_manager/errorgraph' within 20s", last_checked);
    return false;
  }

  // general_robot_info may still be catching up with the last graph
  const auto mismatch      = [&]() { return (graph_roots && !info_errors) || (graph_no_roots && !info_no_errors); };
  const auto info_deadline = node_->get_clock()->now() + rclcpp::Duration(1s);

  while (rclcpp::ok() && mismatch() && node_->get_clock()->now() < info_deadline) {
    sleep(0.05);
    if (const auto info = latest_general_robot_info()) {
      (info->errors.empty() ? info_no_errors : info_errors) = true;
    }
  }

  if (mismatch()) {
    RCLCPP_ERROR(node_->get_logger(), "errorgraph had %s, but general_robot_info never showed %s",
                 graph_roots && !info_errors ? "error roots" : "no error roots", graph_roots && !info_errors ? "errors" : "no errors");
    return false;
  }

  return true;
}

int main(int argc, char *argv[]) {

  rclcpp::init(argc, argv);

  bool test_result = true;

  Tester tester;

  test_result &= tester.test();

  tester.sleep(2.0);

  std::cout << "Test: reporting test results" << std::endl;

  tester.reportTestResult(test_result);

  tester.join();
}
