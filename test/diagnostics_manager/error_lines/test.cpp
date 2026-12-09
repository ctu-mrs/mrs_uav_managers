#include <gtest/gtest.h>

#include <algorithm>

#include <mrs_uav_managers/diagnostics_manager/error_lines.hpp>

using mrs_lib::errorgraph::Errorgraph;
using mrs_lib::errorgraph::node_id_t;
using mrs_uav_managers::diagnostics_manager::error_lines;

namespace
{

Errorgraph::node_info_t node(const std::string &name, const std::vector<std::string> &descriptions, bool not_reporting = false) {
  std::vector<Errorgraph::error_t> errors;
  for (const auto &description : descriptions) {
    mrs_msgs::msg::ErrorgraphError msg;
    msg.type        = mrs_msgs::msg::ErrorgraphError::TYPE_GENERAL;
    msg.description = description;
    errors.emplace_back(msg);
  }
  return Errorgraph::node_info_t{node_id_t{name, "main"}, errors, rclcpp::Time(), not_reporting};
}

Errorgraph::topic_info_t topic(const std::string &topic_name, const node_id_t &waiting_node, const std::optional<node_id_t> &expected_publisher,
                               bool not_reporting = false) {
  return Errorgraph::topic_info_t{topic_name, waiting_node, expected_publisher, rclcpp::Time(), not_reporting};
}

} // namespace

TEST(ErrorLines, NodeErrors) {
  const auto lines = error_lines({node("EstimationManager", {"no state estimator", "no gnss"})});
  EXPECT_EQ(lines, (std::vector<std::string>{"EstimationManager.main: no state estimator", "EstimationManager.main: no gnss"}));
}

TEST(ErrorLines, NodeWaitsAreReadable) {
  // a node root with a genuine error also lists its waits: a wait for a node names the node, a wait for a topic is left
  // out (the topic has its own line)
  mrs_msgs::msg::ErrorgraphError genuine, waiting_for_node, waiting_for_topic;
  genuine.type                               = mrs_msgs::msg::ErrorgraphError::TYPE_GENERAL;
  genuine.description                        = "no state estimator";
  waiting_for_node.type                      = mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_NODE;
  waiting_for_node.waited_for_node.node      = "HwApiManager";
  waiting_for_node.waited_for_node.component = "main";
  waiting_for_topic.type                     = mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_TOPIC;
  waiting_for_topic.waited_for_topic         = "/uav1/hw_api/gnss";

  const Errorgraph::node_info_t estimation_manager{
      node_id_t{"EstimationManager", "main"},
      {Errorgraph::error_t(genuine), Errorgraph::error_t(waiting_for_node), Errorgraph::error_t(waiting_for_topic)},
      rclcpp::Time(),
      false};

  const auto lines = error_lines({estimation_manager, topic("/uav1/hw_api/gnss", {"EstimationManager", "main"}, node_id_t{"HwApiManager", "main"})});
  EXPECT_EQ(lines, (std::vector<std::string>{
                       "EstimationManager.main: no state estimator",
                       "EstimationManager.main: waiting for HwApiManager.main",
                       "EstimationManager.main: waiting for /uav1/hw_api/gnss (expected from HwApiManager.main)",
                   }));
}

TEST(ErrorLines, NodeNotResponding) {
  const auto lines = error_lines({node("HwApiManager", {}, true)});
  EXPECT_EQ(lines, (std::vector<std::string>{"HwApiManager.main: not responding"}));
}

TEST(ErrorLines, TopicWithExpectedPublisher) {
  const auto lines = error_lines({topic("/uav1/hw_api/imu", {"DiagnosticsManager", "imu"}, node_id_t{"HwApiManager", "main"})});
  EXPECT_EQ(lines, (std::vector<std::string>{"DiagnosticsManager.imu: waiting for /uav1/hw_api/imu (expected from HwApiManager.main)"}));
}

TEST(ErrorLines, TopicWithoutExpectedPublisher) {
  const auto lines = error_lines({topic("/uav1/odometry/rtk", {"EstimationManager", "rtk"}, std::nullopt)});
  EXPECT_EQ(lines, (std::vector<std::string>{"EstimationManager.rtk: waiting for /uav1/odometry/rtk"}));
}

TEST(ErrorLines, NodesWaitingForTheSameTopicShareALine) {
  const node_id_t hw_api{"HwApiManager", "main"};
  const auto      lines =
      error_lines({topic("/uav1/hw_api/imu", {"DiagnosticsManager", "imu"}, hw_api), topic("/uav1/hw_api/gnss", {"DiagnosticsManager", "gnss"}, hw_api),
                   topic("/uav1/hw_api/imu", {"EstimationManager", "main"}, hw_api)});
  EXPECT_EQ(lines, (std::vector<std::string>{
                       "DiagnosticsManager.imu, EstimationManager.main: waiting for /uav1/hw_api/imu (expected from HwApiManager.main)",
                       "DiagnosticsManager.gnss: waiting for /uav1/hw_api/gnss (expected from HwApiManager.main)",
                   }));
}

TEST(ErrorLines, LongListOfWaitingNodesIsCut) {
  const node_id_t hw_api{"HwApiManager", "main"};
  const auto      lines =
      error_lines({topic("/uav1/hw_api/gnss", {"EstimationManager", "main"}, hw_api), topic("/uav1/hw_api/gnss", {"EstimationManager", "lat_gps"}, hw_api),
                   topic("/uav1/hw_api/gnss", {"EstimationManager", "alt_gps"}, hw_api), topic("/uav1/hw_api/gnss", {"EstimationManager", "hdg_gps"}, hw_api)});
  EXPECT_EQ(lines, (std::vector<std::string>{
                       "EstimationManager.main, EstimationManager.lat_gps +2 more: waiting for /uav1/hw_api/gnss (expected from HwApiManager.main)"}));
}

TEST(ErrorLines, SameTopicFromDifferentPublishersIsTwoLines) {
  const auto lines = error_lines({topic("/t", {"A", "main"}, node_id_t{"P", "main"}), topic("/t", {"B", "main"}, std::nullopt)});
  EXPECT_EQ(lines, (std::vector<std::string>{"A.main: waiting for /t (expected from P.main)", "B.main: waiting for /t"}));
}

TEST(ErrorLines, NotRespondingWaitingNodeIsListedOnce) {
  // a waiting node that stopped reporting: its waits are stale, it is listed once as not responding
  const node_id_t waiting{"DiagnosticsManager", "imu"};
  const auto      lines = error_lines({topic("/a", waiting, std::nullopt, true), topic("/b", waiting, std::nullopt, true)});
  EXPECT_EQ(lines, (std::vector<std::string>{"DiagnosticsManager.imu: not responding"}));
}

TEST(ErrorLines, Mixed) {
  const auto lines = error_lines({node("ControlManager", {"no tracker"}), topic("/t", {"A", "main"}, std::nullopt), node("UavManager", {}, true)});
  EXPECT_EQ(lines, (std::vector<std::string>{"ControlManager.main: no tracker", "UavManager.main: not responding", "A.main: waiting for /t"}));
}

/* lines from real errorgraphs //{ */

// GeneralRobotInfo.errors are error_lines() of the snapshot's error_roots: they must be empty exactly when no element of the
// published graph is an error root
namespace
{

struct wait_t
{
  std::string topic;              // a wait for a topic if not empty
  node_id_t   expected_publisher; // of the topic
  node_id_t   node;               // otherwise a wait for this node
};

mrs_msgs::msg::ErrorgraphElement report(const rclcpp::Time &stamp, const node_id_t &id, const std::vector<std::string> &descriptions,
                                        const std::vector<wait_t> &waits = {}) {
  mrs_msgs::msg::ErrorgraphElement msg;
  msg.stamp                 = stamp;
  msg.source_node.node      = id.node;
  msg.source_node.component = id.component;
  for (const auto &description : descriptions) {
    mrs_msgs::msg::ErrorgraphError error;
    error.stamp       = stamp;
    error.type        = mrs_msgs::msg::ErrorgraphError::TYPE_GENERAL;
    error.description = description;
    msg.errors.push_back(error);
  }
  for (const auto &wait : waits) {
    mrs_msgs::msg::ErrorgraphError error;
    error.stamp = stamp;
    if (!wait.topic.empty()) {
      error.type                         = mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_TOPIC;
      error.waited_for_topic             = wait.topic;
      error.expected_publisher.node      = wait.expected_publisher.node;
      error.expected_publisher.component = wait.expected_publisher.component;
    } else {
      error.type                      = mrs_msgs::msg::ErrorgraphError::TYPE_WAITING_FOR_NODE;
      error.waited_for_node.node      = wait.node.node;
      error.waited_for_node.component = wait.node.component;
    }
    msg.errors.push_back(error);
  }
  return msg;
}

class ErrorLinesFromGraph : public ::testing::Test {
protected:
  rclcpp::Clock::SharedPtr clock_ = std::make_shared<rclcpp::Clock>(RCL_ROS_TIME);
  Errorgraph               graph_{clock_};

  const node_id_t a_{"A", "main"};
  const node_id_t b_{"B", "main"};
  const node_id_t c_{"C", "main"};

  void add(const node_id_t &id, const std::vector<std::string> &descriptions, const std::vector<wait_t> &waits = {}) {
    graph_.add_element_from_msg(report(clock_->now(), id, descriptions, waits));
  }

  void add_stale(const node_id_t &id, const std::vector<std::string> &descriptions, const std::vector<wait_t> &waits = {}) {
    graph_.add_element_from_msg(report(clock_->now() - rclcpp::Duration::from_seconds(10.0), id, descriptions, waits));
  }

  // lines exactly when the graph has a root; returns whether it has one
  bool expect_lines_iff_roots() {
    const auto snapshot  = graph_.get_graph();
    const bool has_roots = std::any_of(snapshot.elements.begin(), snapshot.elements.end(), [](const auto &element) { return element.error_root; });
    const auto lines     = error_lines(snapshot.error_roots);
    EXPECT_EQ(has_roots, !lines.empty()) << (lines.empty() ? std::string("no lines") : "first line: " + lines.front());
    return has_roots;
  }
};

} // namespace

TEST_F(ErrorLinesFromGraph, Healthy) {
  add(a_, {});
  add(b_, {});
  EXPECT_FALSE(expect_lines_iff_roots());
}

TEST_F(ErrorLinesFromGraph, TopicFromHealthyPublisher) {
  add(a_, {}, {{"/t", b_, {}}});
  add(b_, {});
  EXPECT_TRUE(expect_lines_iff_roots());
}

TEST_F(ErrorLinesFromGraph, TopicFromBrokenPublisher) {
  add(a_, {}, {{"/t", b_, {}}});
  add(b_, {"broken"});
  EXPECT_TRUE(expect_lines_iff_roots());
}

TEST_F(ErrorLinesFromGraph, ChainEndingAtHealthyNode) {
  add(a_, {}, {{"", {}, b_}});
  add(b_, {}, {{"", {}, c_}});
  add(c_, {});
  EXPECT_TRUE(expect_lines_iff_roots());
}

TEST_F(ErrorLinesFromGraph, NodeLoop) {
  add(a_, {}, {{"", {}, b_}});
  add(b_, {}, {{"", {}, a_}});
  EXPECT_TRUE(expect_lines_iff_roots());
}

TEST_F(ErrorLinesFromGraph, LoopThroughTopic) {
  add(a_, {}, {{"/t", b_, {}}});
  add(b_, {}, {{"", {}, a_}});
  EXPECT_TRUE(expect_lines_iff_roots());
}

TEST_F(ErrorLinesFromGraph, NotReportingNode) {
  add_stale(a_, {});
  EXPECT_TRUE(expect_lines_iff_roots());
}

TEST_F(ErrorLinesFromGraph, NotReportingWaiterOfHealthyNode) {
  add_stale(a_, {}, {{"", {}, b_}});
  add(b_, {});
  EXPECT_TRUE(expect_lines_iff_roots());
}

TEST_F(ErrorLinesFromGraph, NotReportingWaiterOfTopic) {
  add_stale(a_, {}, {{"/t", b_, {}}});
  add(b_, {});
  EXPECT_TRUE(expect_lines_iff_roots());
}

TEST_F(ErrorLinesFromGraph, WaitForTopicAndBrokenNode) {
  add(a_, {}, {{"/t", b_, {}}, {"", {}, c_}});
  add(b_, {});
  add(c_, {"broken"});
  EXPECT_TRUE(expect_lines_iff_roots());
}

TEST_F(ErrorLinesFromGraph, OwnErrorAndTopicWait) {
  add(a_, {"broken"}, {{"/t", b_, {}}});
  add(b_, {});
  EXPECT_TRUE(expect_lines_iff_roots());
}

//}
