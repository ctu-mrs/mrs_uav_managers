/* includes //{ */

#include <rclcpp/rclcpp.hpp>

#include <mrs_lib/node.h>
#include <mrs_lib/param_loader.h>
#include <mrs_lib/subscriber_handler.h>
#include <mrs_lib/publisher_handler.h>
#include <mrs_lib/service_server_handler.h>
#include <mrs_lib/service_client_handler.h>
#include <mrs_lib/timer_handler.h>
#include <mrs_lib/attitude_converter.h>
#include <mrs_lib/transformer.h>
#include <mrs_lib/transform_broadcaster.h>
#include <mrs_lib/gps_conversions.h>
#include <mrs_lib/errorgraph/error_publisher.h>

#include <mrs_msgs/msg/uav_state.hpp>
#include <mrs_msgs/msg/float64_stamped.hpp>
#include <mrs_msgs/msg/hw_api_altitude.hpp>
#include <mrs_msgs/msg/rtk_gps.hpp>
#include <mrs_msgs/srv/reference_stamped_srv.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <nav_msgs/msg/odometry.hpp>

#include <algorithm>
#include <memory>
#include <string>

#include <mrs_uav_managers/estimation_manager/support.h>
#include <mrs_uav_managers/estimation_manager/common_handlers.h>
#include <transform_manager/tf_source.h>
#include <transform_manager/tf_mapping_origin.h>
#include <transform_manager/error_types.h>

#include <ament_index_cpp/get_package_share_directory.hpp>

//}

/* using //{ */

using namespace std::chrono_literals;

//}

/* typedefs //{ */

#if USE_ROS_TIMER == 1
typedef mrs_lib::ROSTimer TimerType;
#else
typedef mrs_lib::ThreadTimer TimerType;
#endif

//}

namespace mrs_uav_managers
{

namespace transform_manager
{

/*//{ class TransformManager */
class TransformManager : public mrs_lib::Node {

  using Support = estimation_manager::Support;

public:
  TransformManager(rclcpp::NodeOptions options);

  std::atomic<bool> is_initialized_ = false;

  std::string getName() const;

  std::string getPrintName() const;

private:
  // | ---------------------- node & config ---------------------- |

  rclcpp::Node::SharedPtr  node_;
  rclcpp::Clock::SharedPtr clock_;

  rclcpp::CallbackGroup::SharedPtr cbkgrp_subs_;
  rclcpp::CallbackGroup::SharedPtr cbkgrp_ss_;

  void initialize();

  std::string _custom_config_;
  std::string _platform_config_;
  std::string _world_config_;
  bool        _use_shared_tf_buffer_;

  const std::string package_name_ = "mrs_uav_managers";
  const std::string nodelet_name_ = "TransformManager";
  const std::string name_         = "transform_manager";

  // | -------------------- error publisher --------------------- |

  // before the subscribers, services and timers, so that it is destroyed after them
  std::unique_ptr<mrs_lib::errorgraph::ErrorPublisher> error_publisher_;

  // one error list per input, ids by reason (transform_manager::error_type_t)
  std::unique_ptr<mrs_lib::errorgraph::ErrorPublisher> error_pub_uav_state_;
  std::unique_ptr<mrs_lib::errorgraph::ErrorPublisher> error_pub_height_agl_;
  std::unique_ptr<mrs_lib::errorgraph::ErrorPublisher> error_pub_gnss_;
  std::unique_ptr<mrs_lib::errorgraph::ErrorPublisher> error_pub_rtk_;
  std::unique_ptr<mrs_lib::errorgraph::ErrorPublisher> error_pub_orientation_;

  // | ------------------ tf publishing config ------------------- |

  bool publish_fcu_untilted_tf_;

  std::string ns_local_origin_parent_frame_id_;
  std::string ns_local_origin_child_frame_id_;
  bool        publish_local_origin_tf_;

  std::string ns_stable_origin_parent_frame_id_;
  std::string ns_stable_origin_child_frame_id_;
  bool        publish_stable_origin_tf_;

  std::string                     ns_fixed_origin_parent_frame_id_;
  std::string                     ns_fixed_origin_child_frame_id_;
  bool                            publish_fixed_origin_tf_;
  geometry_msgs::msg::PoseStamped pose_first_;
  geometry_msgs::msg::Pose        pose_fixed_;
  geometry_msgs::msg::Pose        pose_fixed_diff_;

  std::string ns_amsl_origin_parent_frame_id_;
  std::string ns_amsl_origin_child_frame_id_;
  bool        publish_amsl_origin_tf_;

  // | ------------------- static world_origin ------------------- |

  geometry_msgs::msg::Point world_origin_;
  bool                      world_origin_use_home_position_;

  mrs_lib::ServiceServerHandler<mrs_msgs::srv::ReferenceStampedSrv> srvs_set_world_origin_;
  bool callbackSetWorldOrigin(const std::shared_ptr<mrs_msgs::srv::ReferenceStampedSrv::Request>  request,
                              const std::shared_ptr<mrs_msgs::srv::ReferenceStampedSrv::Response> response);

  // | ------------- home-position world_origin push ------------ |

  // With use_home_position the world origin is not known at startup, so the estimators come up on
  // the configured (0, 0) origin and report full UTM coordinates. Once the first usable fix arrives
  // the origin is pushed out through the existing runtime path - EstimationManager, which resets the
  // estimators onto the new origin and forwards it back here and to SafetyAreaManager - and takeoff
  // is gated on that round trip completing (is_world_origin_ready).
  //
  // The reset re-anchors every estimator's odometry frame, and anything holding a reference taken
  // before it keeps describing the old frame unless it is dropped in callbackSetWorldOrigin. That
  // has already caught TfSource::first_msg_, the local_origin latches (pose_first_ and its static
  // tf) and the safety area, which is rebuilt around the new origin. Treat any new one-shot capture
  // derived from the estimator frame as needing the same treatment.

  void captureHomeWorldOrigin(const geometry_msgs::msg::Point &utm_origin);

  mrs_lib::ServiceClientHandler<mrs_msgs::srv::ReferenceStampedSrv> srvch_set_world_origin_out_;

  rclcpp::CallbackGroup::SharedPtr cbkgrp_timers_;
  std::shared_ptr<TimerType>       timer_set_home_world_origin_;
  void                             timerSetHomeWorldOrigin();

  std::atomic<bool>                                                                                home_position_ready_     = false;
  std::atomic<bool>                                                                                home_position_confirmed_ = false;
  std::optional<std::shared_future<std::shared_ptr<mrs_msgs::srv::ReferenceStampedSrv::Response>>> home_position_pending_future_;

  mrs_lib::ServiceServerHandler<std_srvs::srv::Trigger> srvs_is_world_origin_ready_;
  bool                                                  callbackIsWorldOriginReady(const std::shared_ptr<std_srvs::srv::Trigger::Request>  request,
                                                                                   const std::shared_ptr<std_srvs::srv::Trigger::Response> response);

  // | ---------------- tf sources & broadcasting ---------------- |

  std::vector<std::string>               tf_source_names_, estimator_names_;
  std::vector<std::unique_ptr<TfSource>> tf_sources_;

  std::vector<std::string> utm_source_priority_list_;
  std::string              utm_source_name_;

  std::mutex mtx_broadcast_utm_origin_;
  std::mutex mtx_broadcast_world_origin_;

  std::shared_ptr<estimation_manager::CommonHandlers_t> ch_;

  std::shared_ptr<mrs_lib::TransformBroadcaster>       broadcaster_;
  std::shared_ptr<tf2_ros::StaticTransformBroadcaster> static_broadcaster_;

  std::unique_ptr<TfMappingOrigin> tf_mapping_origin_;

  // | ----------------- subscribers & callbacks ----------------- |

  void timeoutCallback(const std::string &topic, const rclcpp::Time &last_msg);

  mrs_lib::SubscriberHandler<mrs_msgs::msg::UavState> sh_uav_state_;
  void                                                callbackUavState(const mrs_msgs::msg::UavState::ConstSharedPtr msg);
  std::string                                         first_frame_id_;
  std::string                                         last_frame_id_;
  std::atomic_bool                                    is_first_frame_id_set_        = false;
  std::atomic_bool                                    is_local_static_tf_published_ = false;

  mrs_lib::SubscriberHandler<mrs_msgs::msg::Float64Stamped> sh_height_agl_;
  void                                                      callbackHeightAgl(const mrs_msgs::msg::Float64Stamped::ConstSharedPtr msg);

  mrs_lib::SubscriberHandler<mrs_msgs::msg::HwApiAltitude> sh_altitude_amsl_;
  void                                                     callbackAltitudeAmsl(const mrs_msgs::msg::HwApiAltitude::ConstSharedPtr msg);

  mrs_lib::SubscriberHandler<geometry_msgs::msg::QuaternionStamped> sh_hw_api_orientation_;
  void                                                              callbackHwApiOrientation(const geometry_msgs::msg::QuaternionStamped::ConstSharedPtr msg);

  mrs_lib::SubscriberHandler<sensor_msgs::msg::NavSatFix> sh_gnss_;
  void                                                    callbackGnss(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg);
  std::atomic<bool>                                       got_utm_offset_ = false;

  mrs_lib::SubscriberHandler<mrs_msgs::msg::RtkGps> sh_rtk_gps_;
  void                                              callbackRtkGps(const mrs_msgs::msg::RtkGps::ConstSharedPtr msg);

  std::optional<geometry_msgs::msg::Pose> transformRtkToFcu(const geometry_msgs::msg::PoseStamped &pose_in) const;

  bool isRtkUsed() const;
  bool isGarminUsed() const;

  // | ------------------- static tf check ---------------------- |

  // The FCU -> RTK antenna and FCU -> garmin static tfs are checked from a timer, not in the
  // constructor. With use_sim_time, sleeping in the constructor waits for /clock, and the
  // component container cannot load the simulator (which provides /clock and the static tfs)
  // until this constructor returns.

  rclcpp::CallbackGroup::SharedPtr cbkgrp_static_tfs_;
  std::shared_ptr<TimerType>       timer_check_static_tfs_;
  void                             timerCheckStaticTfs();

  std::atomic<bool> static_tfs_checked_       = false;
  int               static_tfs_attempts_      = 0;
  bool              got_rtk_antenna_tf_       = false;
  bool              got_garmin_tf_            = false;
  const int         _static_tfs_max_attempts_ = 20;

  // | ----------------- tf publishing routines ------------------ |

  void publishFcuUntiltedTf(const geometry_msgs::msg::QuaternionStamped::ConstSharedPtr msg);

  void publishLocalTf();

  void publishAmslTf(const double altitude, const rclcpp::Time &stamp, const std::string &input_name, mrs_lib::errorgraph::ErrorPublisher &error_pub);
};
/*//}*/

/* TransformManager() //{ */

TransformManager::TransformManager(rclcpp::NodeOptions options) : mrs_lib::Node("transform_manager", options) {

  this->initialize();
}

//}

/* initialize() //{ */

void TransformManager::initialize() {

  node_  = this_node_ptr();
  clock_ = node_->get_clock();

  error_publisher_ = std::make_unique<mrs_lib::errorgraph::ErrorPublisher>(node_, clock_, "TransformManager", "main");

  error_pub_uav_state_   = error_publisher_->createComponent("main");
  error_pub_height_agl_  = error_publisher_->createComponent("main");
  error_pub_gnss_        = error_publisher_->createComponent("main");
  error_pub_rtk_         = error_publisher_->createComponent("main");
  error_pub_orientation_ = error_publisher_->createComponent("main");

  ch_ = std::make_shared<estimation_manager::CommonHandlers_t>();

  ch_->nodelet_name = nodelet_name_;
  ch_->package_name = package_name_;

  cbkgrp_subs_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cbkgrp_ss_   = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  RCLCPP_INFO(node_->get_logger(), "[%s]: initializing", getPrintName().c_str());

  auto use_intra = node_->get_node_options().use_intra_process_comms();
  RCLCPP_INFO(node_->get_logger(), "Intra-process comms is: %s", use_intra ? "ON" : "OFF");

  broadcaster_        = std::make_shared<mrs_lib::TransformBroadcaster>(node_);
  static_broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node_);

  mrs_lib::ParamLoader param_loader(node_);

  param_loader.loadParam("custom_config", _custom_config_);
  param_loader.loadParam("platform_config", _platform_config_);
  param_loader.loadParam("world_config", _world_config_);

  if (_custom_config_ != "") {
    if (!param_loader.addYamlFile(_custom_config_)) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load custom_config", getPrintName().c_str());
      error_publisher_->addOneshotError("failed to load custom_config");
      error_publisher_->flushAndShutdown();
    }
  }

  if (_platform_config_ != "") {
    if (!param_loader.addYamlFile(_platform_config_)) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load platform_config", getPrintName().c_str());
      error_publisher_->addOneshotError("failed to load platform_config");
      error_publisher_->flushAndShutdown();
    }
  }

  if (_world_config_ != "") {
    if (!param_loader.addYamlFile(_world_config_)) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load world_config", getPrintName().c_str());
      error_publisher_->addOneshotError("failed to load world_config");
      error_publisher_->flushAndShutdown();
    }
  }

  if (!param_loader.addYamlFileFromParam("private_config")) {
    RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load private_config", getPrintName().c_str());
    error_publisher_->addOneshotError("failed to load private_config");
    error_publisher_->flushAndShutdown();
  }

  if (!param_loader.addYamlFileFromParam("public_config")) {
    RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load public_config", getPrintName().c_str());
    error_publisher_->addOneshotError("failed to load public_config");
    error_publisher_->flushAndShutdown();
  }

  if (!param_loader.addYamlFileFromParam("estimators_config")) {
    RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load estimators_config", getPrintName().c_str());
    error_publisher_->addOneshotError("failed to load estimators_config");
    error_publisher_->flushAndShutdown();
  }

  const std::string yaml_prefix = "mrs_uav_managers/transform_manager/";

  param_loader.loadParam("uav_name", ch_->uav_name);
  param_loader.loadParam("use_shared_tf_buffer", _use_shared_tf_buffer_, true);

  /*//{ initialize scope timer */
  param_loader.loadParam(yaml_prefix + "scope_timer/enabled", ch_->scope_timer.enabled);
  std::string       filepath;
  const std::string time_logger_filepath = ament_index_cpp::get_package_share_directory(package_name_) + "/scope_timer/transform_manager_scope_timer.txt";
  ch_->scope_timer.logger                = std::make_shared<mrs_lib::ScopeTimerLogger>(node_, time_logger_filepath, ch_->scope_timer.enabled);
  /*//}*/

  /*//{ load world_origin parameters */

  {
    double world_origin_x = 0;
    double world_origin_y = 0;

    Support::loadWorldOrigin(param_loader, node_->get_logger(), *error_publisher_, getPrintName(), world_origin_x, world_origin_y,
                             world_origin_use_home_position_);

    world_origin_.x = world_origin_x;
    world_origin_.y = world_origin_y;
    world_origin_.z = 0;
  }

  /*//}*/

  /*//{ load local_origin parameters */
  std::string local_origin_parent_frame_id;
  param_loader.loadParam(yaml_prefix + "local_origin_tf/parent", local_origin_parent_frame_id);
  ns_local_origin_parent_frame_id_ = ch_->uav_name + "/" + local_origin_parent_frame_id;

  std::string local_origin_child_frame_id;
  param_loader.loadParam(yaml_prefix + "local_origin_tf/child", local_origin_child_frame_id);
  ns_local_origin_child_frame_id_ = ch_->uav_name + "/" + local_origin_child_frame_id;

  param_loader.loadParam(yaml_prefix + "local_origin_tf/enabled", publish_local_origin_tf_);
  /*//}*/

  /*//{ load stable_origin parameters */
  std::string stable_origin_parent_frame_id;
  param_loader.loadParam(yaml_prefix + "stable_origin_tf/parent", stable_origin_parent_frame_id);
  ns_stable_origin_parent_frame_id_ = ch_->uav_name + "/" + stable_origin_parent_frame_id;

  std::string stable_origin_child_frame_id;
  param_loader.loadParam(yaml_prefix + "stable_origin_tf/child", stable_origin_child_frame_id);
  ns_stable_origin_child_frame_id_ = ch_->uav_name + "/" + stable_origin_child_frame_id;

  param_loader.loadParam(yaml_prefix + "stable_origin_tf/enabled", publish_stable_origin_tf_);
  /*//}*/

  /*//{ load fixed_origin parameters */
  std::string fixed_origin_parent_frame_id;
  param_loader.loadParam(yaml_prefix + "fixed_origin_tf/parent", fixed_origin_parent_frame_id);
  ns_fixed_origin_parent_frame_id_ = ch_->uav_name + "/" + fixed_origin_parent_frame_id;

  std::string fixed_origin_child_frame_id;
  param_loader.loadParam(yaml_prefix + "fixed_origin_tf/child", fixed_origin_child_frame_id);
  ns_fixed_origin_child_frame_id_ = ch_->uav_name + "/" + fixed_origin_child_frame_id;

  param_loader.loadParam(yaml_prefix + "fixed_origin_tf/enabled", publish_fixed_origin_tf_);
  /*//}*/

  /*//{ load fcu_untilted parameters */
  std::string fcu_frame_id;
  param_loader.loadParam(yaml_prefix + "fcu_untilted_tf/parent", fcu_frame_id);
  ch_->frames.fcu    = fcu_frame_id;
  ch_->frames.ns_fcu = ch_->uav_name + "/" + fcu_frame_id;

  std::string fcu_untilted_frame_id;
  param_loader.loadParam(yaml_prefix + "fcu_untilted_tf/child", fcu_untilted_frame_id);
  ch_->frames.fcu_untilted    = fcu_untilted_frame_id;
  ch_->frames.ns_fcu_untilted = ch_->uav_name + "/" + fcu_untilted_frame_id;

  param_loader.loadParam(yaml_prefix + "fcu_untilted_tf/enabled", publish_fcu_untilted_tf_);
  /*//}*/

  /*//{ load amsl_origin parameters*/
  std::string amsl_parent_frame_id, amsl_child_frame_id;
  param_loader.loadParam(yaml_prefix + "altitude_amsl_tf/enabled", publish_amsl_origin_tf_);
  param_loader.loadParam(yaml_prefix + "altitude_amsl_tf/parent", amsl_parent_frame_id);
  param_loader.loadParam(yaml_prefix + "altitude_amsl_tf/child", amsl_child_frame_id);
  ch_->frames.amsl                = amsl_child_frame_id;
  ch_->frames.ns_amsl             = ch_->uav_name + "/" + amsl_child_frame_id;
  ns_amsl_origin_parent_frame_id_ = ch_->uav_name + "/" + amsl_parent_frame_id;
  ns_amsl_origin_child_frame_id_  = ch_->uav_name + "/" + amsl_child_frame_id;

  /*//}*/

  param_loader.loadParam(yaml_prefix + "rtk_antenna/frame_id", ch_->frames.rtk_antenna);
  ch_->frames.ns_rtk_antenna = ch_->uav_name + "/" + ch_->frames.rtk_antenna;

  param_loader.loadParam("mrs_uav_managers/estimation_manager/state_estimators", estimator_names_);
  param_loader.loadParam(yaml_prefix + "tf_sources", tf_source_names_);

  param_loader.loadParam(yaml_prefix + "utm_source_priority", utm_source_priority_list_);

  for (auto utm_source : utm_source_priority_list_) {

    if (Support::isStringInVector(utm_source, estimator_names_)) {
      RCLCPP_INFO(node_->get_logger(), "[%s]: the source for utm_origin and world origin is: %s", getPrintName().c_str(), utm_source.c_str());
      utm_source_name_ = utm_source;
      break;
    }
  }

  /*//{ initialize tf sources */
  for (size_t i = 0; i < tf_source_names_.size(); i++) {

    const std::string tf_source_name = tf_source_names_[i];
    const bool        is_utm_source  = tf_source_name == utm_source_name_;

    RCLCPP_INFO(node_->get_logger(), "[%s]: loading tf source: %s", getPrintName().c_str(), tf_source_name.c_str());

    auto source_param_loader = std::make_shared<mrs_lib::ParamLoader>(node_, "TransformManager/" + tf_source_name);

    if (_custom_config_ != "") {
      if (!source_param_loader->addYamlFile(_custom_config_)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load custom_config for tf source '%s'", getPrintName().c_str(), tf_source_name.c_str());
        error_publisher_->addOneshotError("failed to load custom_config for tf source '" + tf_source_name + "'");
        error_publisher_->flushAndShutdown();
      }
    }

    if (_platform_config_ != "") {
      if (!source_param_loader->addYamlFile(_platform_config_)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load platform_config for tf source '%s'", getPrintName().c_str(), tf_source_name.c_str());
        error_publisher_->addOneshotError("failed to load platform_config for tf source '" + tf_source_name + "'");
        error_publisher_->flushAndShutdown();
      }
    }

    if (_world_config_ != "") {
      if (!source_param_loader->addYamlFile(_world_config_)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load world_config for tf source '%s'", getPrintName().c_str(), tf_source_name.c_str());
        error_publisher_->addOneshotError("failed to load world_config for tf source '" + tf_source_name + "'");
        error_publisher_->flushAndShutdown();
      }
    }

    if (!source_param_loader->addYamlFileFromParam("private_config")) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load private_config for tf source '%s'", getPrintName().c_str(), tf_source_name.c_str());
      error_publisher_->addOneshotError("failed to load private_config for tf source '" + tf_source_name + "'");
      error_publisher_->flushAndShutdown();
    }

    if (!source_param_loader->addYamlFileFromParam("public_config")) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load public_config for tf source '%s'", getPrintName().c_str(), tf_source_name.c_str());
      error_publisher_->addOneshotError("failed to load public_config for tf source '" + tf_source_name + "'");
      error_publisher_->flushAndShutdown();
    }

    if (!source_param_loader->addYamlFileFromParam("estimators_config")) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load estimators_config for tf source '%s'", getPrintName().c_str(), tf_source_name.c_str());
      error_publisher_->addOneshotError("failed to load estimators_config for tf source '" + tf_source_name + "'");
      error_publisher_->flushAndShutdown();
    }

    tf_sources_.push_back(std::make_unique<TfSource>(tf_source_name, node_, source_param_loader, broadcaster_, ch_, is_utm_source, error_publisher_.get()));
  }

  // additionally publish tf of all available estimators
  for (int i = 0; i < int(estimator_names_.size()); i++) {

    const std::string estimator_name = estimator_names_[i];
    const bool        is_utm_source  = estimator_name == utm_source_name_;

    RCLCPP_INFO(node_->get_logger(), "[%s]: loading tf source of estimator: %s", getPrintName().c_str(), estimator_name.c_str());

    auto estimator_param_loader = std::make_shared<mrs_lib::ParamLoader>(node_, "TransformManager/" + estimator_name);

    if (_custom_config_ != "") {
      if (!estimator_param_loader->addYamlFile(_custom_config_)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load custom_config for estimator '%s'", getPrintName().c_str(), estimator_name.c_str());
        error_publisher_->addOneshotError("failed to load custom_config for estimator '" + estimator_name + "'");
        error_publisher_->flushAndShutdown();
      }
    }

    if (_platform_config_ != "") {
      if (!estimator_param_loader->addYamlFile(_platform_config_)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load platform_config for estimator '%s'", getPrintName().c_str(), estimator_name.c_str());
        error_publisher_->addOneshotError("failed to load platform_config for estimator '" + estimator_name + "'");
        error_publisher_->flushAndShutdown();
      }
    }

    if (_world_config_ != "") {
      if (!estimator_param_loader->addYamlFile(_world_config_)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load world_config for estimator '%s'", getPrintName().c_str(), estimator_name.c_str());
        error_publisher_->addOneshotError("failed to load world_config for estimator '" + estimator_name + "'");
        error_publisher_->flushAndShutdown();
      }
    }

    if (!estimator_param_loader->addYamlFileFromParam("private_config")) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load private_config for estimator '%s'", getPrintName().c_str(), estimator_name.c_str());
      error_publisher_->addOneshotError("failed to load private_config for estimator '" + estimator_name + "'");
      error_publisher_->flushAndShutdown();
    }

    if (!estimator_param_loader->addYamlFileFromParam("public_config")) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load public_config for estimator '%s'", getPrintName().c_str(), estimator_name.c_str());
      error_publisher_->addOneshotError("failed to load public_config for estimator '" + estimator_name + "'");
      error_publisher_->flushAndShutdown();
    }

    if (!estimator_param_loader->addYamlFileFromParam("estimators_config")) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load estimators_config for estimator '%s'", getPrintName().c_str(), estimator_name.c_str());
      error_publisher_->addOneshotError("failed to load estimators_config for estimator '" + estimator_name + "'");
      error_publisher_->flushAndShutdown();
    }

    tf_sources_.push_back(std::make_unique<TfSource>(estimator_name, node_, estimator_param_loader, broadcaster_, ch_, is_utm_source, error_publisher_.get()));
  }

  // initialize mapping_origin tf
  bool mapping_origin_tf_enabled;
  param_loader.loadParam(yaml_prefix + "mapping_origin_tf/enabled", mapping_origin_tf_enabled, false);

  if (mapping_origin_tf_enabled) {

    auto mapping_param_loader = std::make_shared<mrs_lib::ParamLoader>(node_, "TransformManager/mapping_origin_tf");

    if (_custom_config_ != "") {
      if (!mapping_param_loader->addYamlFile(_custom_config_)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load custom_config for mapping_origin_tf", getPrintName().c_str());
        error_publisher_->addOneshotError("failed to load custom_config for mapping_origin_tf");
        error_publisher_->flushAndShutdown();
      }
    }

    if (_platform_config_ != "") {
      if (!mapping_param_loader->addYamlFile(_platform_config_)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load platform_config for mapping_origin_tf", getPrintName().c_str());
        error_publisher_->addOneshotError("failed to load platform_config for mapping_origin_tf");
        error_publisher_->flushAndShutdown();
      }
    }

    if (_world_config_ != "") {
      if (!mapping_param_loader->addYamlFile(_world_config_)) {
        RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load world_config for mapping_origin_tf", getPrintName().c_str());
        error_publisher_->addOneshotError("failed to load world_config for mapping_origin_tf");
        error_publisher_->flushAndShutdown();
      }
    }

    if (!mapping_param_loader->addYamlFileFromParam("private_config")) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load private_config for mapping_origin_tf", getPrintName().c_str());
      error_publisher_->addOneshotError("failed to load private_config for mapping_origin_tf");
      error_publisher_->flushAndShutdown();
    }

    if (!mapping_param_loader->addYamlFileFromParam("public_config")) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load public_config for mapping_origin_tf", getPrintName().c_str());
      error_publisher_->addOneshotError("failed to load public_config for mapping_origin_tf");
      error_publisher_->flushAndShutdown();
    }

    if (!mapping_param_loader->addYamlFileFromParam("estimators_config")) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: failed to load estimators_config for mapping_origin_tf", getPrintName().c_str());
      error_publisher_->addOneshotError("failed to load estimators_config for mapping_origin_tf");
      error_publisher_->flushAndShutdown();
    }

    tf_mapping_origin_ = std::make_unique<TfMappingOrigin>(node_, mapping_param_loader, broadcaster_, ch_, error_publisher_.get());
  }

  //}

  /*//{ initialize subscribers */
  mrs_lib::SubscriberHandlerOptions shopts;

  shopts.node                                = node_;
  shopts.node_name                           = getPrintName();
  shopts.no_message_timeout                  = mrs_lib::no_timeout;
  shopts.threadsafe                          = true;
  shopts.autostart                           = true;
  shopts.subscription_options.callback_group = cbkgrp_subs_;

  sh_uav_state_ = mrs_lib::SubscriberHandler<mrs_msgs::msg::UavState>(shopts, "~/uav_state_in", &TransformManager::callbackUavState, this);

  sh_height_agl_ = mrs_lib::SubscriberHandler<mrs_msgs::msg::Float64Stamped>(shopts, "~/height_agl_in", &TransformManager::callbackHeightAgl, this);

  sh_altitude_amsl_ = mrs_lib::SubscriberHandler<mrs_msgs::msg::HwApiAltitude>(shopts, "~/altitude_amsl_in", &TransformManager::callbackAltitudeAmsl, this);

  sh_hw_api_orientation_ =
      mrs_lib::SubscriberHandler<geometry_msgs::msg::QuaternionStamped>(shopts, "~/orientation_in", &TransformManager::callbackHwApiOrientation, this);

  if (isRtkUsed()) {
    sh_rtk_gps_ = mrs_lib::SubscriberHandler<mrs_msgs::msg::RtkGps>(shopts, "~/rtk_gps_in", &TransformManager::callbackRtkGps, this);
  } else {
    sh_gnss_ = mrs_lib::SubscriberHandler<sensor_msgs::msg::NavSatFix>(shopts, "~/gnss_in", &TransformManager::callbackGnss, this);
  }
  /*//}*/

  /*//{ initialize service servers*/
  srvs_set_world_origin_ = mrs_lib::ServiceServerHandler<mrs_msgs::srv::ReferenceStampedSrv>(
      node_, "~/set_world_origin_in", std::bind(&TransformManager::callbackSetWorldOrigin, this, std::placeholders::_1, std::placeholders::_2),
      rclcpp::SystemDefaultsQoS(), cbkgrp_ss_);

  srvs_is_world_origin_ready_ = mrs_lib::ServiceServerHandler<std_srvs::srv::Trigger>(
      node_, "~/is_world_origin_ready_in", std::bind(&TransformManager::callbackIsWorldOriginReady, this, std::placeholders::_1, std::placeholders::_2),
      rclcpp::SystemDefaultsQoS(), cbkgrp_ss_);
  /*//}*/

  /*//{ initialize home-position world_origin push */
  if (world_origin_use_home_position_) {

    srvch_set_world_origin_out_ = mrs_lib::ServiceClientHandler<mrs_msgs::srv::ReferenceStampedSrv>(node_, "~/set_world_origin_out");

    cbkgrp_timers_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    mrs_lib::TimerHandlerOptions topts;
    topts.node           = node_;
    topts.autostart      = true;
    topts.callback_group = cbkgrp_timers_;

    std::function<void()> callback_fcn = std::bind(&TransformManager::timerSetHomeWorldOrigin, this);

    timer_set_home_world_origin_ = std::make_shared<TimerType>(topts, rclcpp::Rate(1.0, clock_), callback_fcn);
  }
  /*//}*/

  if (!param_loader.loadedSuccessfully()) {
    RCLCPP_ERROR(node_->get_logger(), "[%s]: Could not load all non-optional parameters. Shutting down.", getPrintName().c_str());
    error_publisher_->addOneshotError("Could not load all non-optional parameters.");
    error_publisher_->flushAndShutdown();
  }

  // | --------------------- tf transformer --------------------- |

  // the transform manager owns the TF buffer shared by the other managers in the same container
  RCLCPP_INFO(node_->get_logger(), "Shared TF buffer is: %s", _use_shared_tf_buffer_ ? "ON (owner)" : "OFF");

  ch_->transformer = std::make_shared<mrs_lib::Transformer>(node_, _use_shared_tf_buffer_ ? mrs_lib::Transformer::buffer_mode_t::shared_owner
                                                                                          : mrs_lib::Transformer::buffer_mode_t::own);
  ch_->transformer->retryLookupNewest(true);

  // | -------------------- static tf checks -------------------- |

  if (isRtkUsed() || isGarminUsed()) {

    cbkgrp_static_tfs_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

    mrs_lib::TimerHandlerOptions topts;
    topts.node           = node_;
    topts.autostart      = true;
    topts.callback_group = cbkgrp_static_tfs_;

    std::function<void()> callback_fcn = std::bind(&TransformManager::timerCheckStaticTfs, this);

    timer_check_static_tfs_ = std::make_shared<TimerType>(topts, rclcpp::Rate(1.0, clock_), callback_fcn);

    RCLCPP_INFO(node_->get_logger(), "[%s]: waiting for the static tfs before finishing the initialization", getPrintName().c_str());

  } else {

    static_tfs_checked_ = true;
    is_initialized_     = true;
    RCLCPP_INFO(node_->get_logger(), "[%s]: initialized", getPrintName().c_str());
  }
}

//}

/* callbackUavState() //{ */

void TransformManager::callbackUavState(const mrs_msgs::msg::UavState::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  mrs_lib::ScopeTimer scope_timer = mrs_lib::ScopeTimer(node_, "TransformManager::publishFcuUntilted", ch_->scope_timer.logger, ch_->scope_timer.enabled);

  // obtain first frame_id
  if (!is_first_frame_id_set_) {
    first_frame_id_                = msg->header.frame_id;
    last_frame_id_                 = msg->header.frame_id;
    pose_fixed_                    = msg->pose;
    pose_first_.pose               = msg->pose;
    pose_first_.header             = msg->header;
    pose_fixed_diff_.orientation.w = 1;

    // we don't want vins_kickoff to be our first estimator
    if (msg->header.frame_id != ch_->uav_name + "/vins_kickoff_origin") {
      is_first_frame_id_set_ = true;
    }
  }

  // publish static tf from fixed_origin to local_origin based on the first message
  if (publish_local_origin_tf_ && !is_local_static_tf_published_) {
    publishLocalTf();
  }

  // sent together in one tf message after the fixed_origin tf
  std::vector<geometry_msgs::msg::TransformStamped> tf_msgs;

  if (publish_stable_origin_tf_) {
    /*//{ publish stable_origin tf*/
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp    = msg->header.stamp;
    tf_msg.header.frame_id = ns_stable_origin_parent_frame_id_;
    tf_msg.child_frame_id  = ns_stable_origin_child_frame_id_;

    // transform pose to first frame_id
    geometry_msgs::msg::PoseStamped pose;
    pose.header = msg->header;
    pose.pose   = msg->pose;
    if (pose.pose.orientation.w == 0 && pose.pose.orientation.z == 0 && pose.pose.orientation.y == 0 && pose.pose.orientation.x == 0) {
      RCLCPP_WARN_ONCE(node_->get_logger(), "[%s]: Uninitialized quaternion detected during publishing stable_origin tf of %s. Setting w=1",
                       getPrintName().c_str(), pose.header.frame_id.c_str());
      pose.pose.orientation.w = 1.0;
    }

    auto res = ch_->transformer->transformSingle(pose, first_frame_id_);

    if (res) {
      const tf2::Transform           tf       = Support::tf2FromPose(res->pose);
      const tf2::Transform           tf_inv   = tf.inverse();
      const geometry_msgs::msg::Pose pose_inv = Support::poseFromTf2(tf_inv);
      tf_msg.transform.translation            = Support::pointToVector3(pose_inv.position);
      tf_msg.transform.rotation               = pose_inv.orientation;

      if (Support::noNans(tf_msg)) {
        tf_msgs.push_back(tf_msg);
      } else {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: NaN detected in transform from %s to %s. Not publishing tf.", getPrintName().c_str(),
                             tf_msg.header.frame_id.c_str(), tf_msg.child_frame_id.c_str());
        error_pub_uav_state_->addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in UAV state, stable_origin not published");
      }
      RCLCPP_INFO_ONCE(node_->get_logger(), "[%s]: Broadcasting transform from parent frame: %s to child frame: %s", getPrintName().c_str(),
                       tf_msg.header.frame_id.c_str(), tf_msg.child_frame_id.c_str());
    } else {
      RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: Could not transform pose to %s. Not publishing stable_origin transform.",
                            getPrintName().c_str(), first_frame_id_.c_str());
      error_pub_uav_state_->addGeneralError(transform_manager::error_type_t::transform_failed,
                                            "Could not transform UAV state to " + first_frame_id_ + ", stable_origin not published");
      return;
    }
    /*//}*/
  }

  if (publish_fixed_origin_tf_) {
    /*//{ publish fixed_origin tf*/
    if (msg->header.frame_id != last_frame_id_) {
      RCLCPP_WARN(node_->get_logger(), "[%s]: Detected estimator change from %s to %s. Updating offset for fixed origin.", getPrintName().c_str(),
                  last_frame_id_.c_str(), msg->header.frame_id.c_str());

      pose_fixed_diff_ = Support::getPoseDiff(msg->pose, pose_fixed_);
    }


    pose_fixed_ = Support::applyPoseDiff(msg->pose, pose_fixed_diff_);

    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp    = msg->header.stamp;
    tf_msg.header.frame_id = ns_fixed_origin_parent_frame_id_;
    tf_msg.child_frame_id  = ns_fixed_origin_child_frame_id_;

    const tf2::Transform           tf       = Support::tf2FromPose(pose_fixed_);
    const tf2::Transform           tf_inv   = tf.inverse();
    const geometry_msgs::msg::Pose pose_inv = Support::poseFromTf2(tf_inv);
    tf_msg.transform.translation            = Support::pointToVector3(pose_inv.position);
    tf_msg.transform.rotation               = pose_inv.orientation;

    if (Support::noNans(tf_msg)) {
      tf_msgs.push_back(tf_msg);
    } else {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: NaN detected in transform from %s to %s. Not publishing tf.", getPrintName().c_str(),
                           tf_msg.header.frame_id.c_str(), tf_msg.child_frame_id.c_str());
      error_pub_uav_state_->addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in UAV state, fixed_origin not published");
    }
    RCLCPP_INFO_ONCE(node_->get_logger(), "[%s]: Broadcasting transform from parent frame: %s to child frame: %s", getPrintName().c_str(),
                     tf_msg.header.frame_id.c_str(), tf_msg.child_frame_id.c_str());
    /*//}*/
  }

  if (!tf_msgs.empty()) {
    try {
      broadcaster_->sendTransform(tf_msgs);
    }
    catch (...) {
      RCLCPP_ERROR(node_->get_logger(), "exception caught ");
      error_pub_uav_state_->addGeneralError(transform_manager::error_type_t::transform_failed, "Could not publish UAV state TFs");
    }
  }

  /*//{ choose another source of utm and world tfs after estimator switch */
  if (msg->header.frame_id != last_frame_id_) {

    const std::string last_estimator_name    = Support::frameIdToEstimatorName(last_frame_id_);
    const std::string current_estimator_name = Support::frameIdToEstimatorName(msg->header.frame_id);

    RCLCPP_INFO(node_->get_logger(), "[%s]: Detected estimator switch: %s -> %s", getPrintName().c_str(), last_estimator_name.c_str(),
                current_estimator_name.c_str());

    bool   valid_utm_source_found = false;
    size_t potential_utm_source_index;

    for (size_t i = 0; i < tf_sources_.size(); i++) {

      // first check if tf source can publish utm origin and is not the switched-from estimator
      if (tf_sources_.at(i)->getIsUtmBased() && tf_sources_.at(i)->getName() != last_estimator_name) {

        valid_utm_source_found     = true;
        potential_utm_source_index = i;

        // check if switched-to estimator is utm_based, if so, use it
        if (tf_sources_.at(i)->getIsUtmBased() && tf_sources_.at(i)->getName() == current_estimator_name) {
          potential_utm_source_index = i;
          break;
        }
      }
    }


    // if we found a valid utm source, use it, otherwise stay with the switched-from estimator
    if (valid_utm_source_found) {

      // stop all estimators from publishing utm source
      for (size_t i = 0; i < tf_sources_.size(); i++) {
        if (tf_sources_.at(i)->getIsUtmSource()) {
          tf_sources_.at(i)->setIsUtmSource(false);
          RCLCPP_INFO(node_->get_logger(), "[%s]: setting is_utm_source of estimator %s to false", getPrintName().c_str(), last_estimator_name.c_str());
        }
      }

      tf_sources_.at(potential_utm_source_index)->setIsUtmSource(true);
      RCLCPP_INFO(node_->get_logger(), "[%s]: setting is_utm_source of estimator %s to true", getPrintName().c_str(), current_estimator_name.c_str());
    }
  }
  /*//}*/

  last_frame_id_ = msg->header.frame_id;
}

//}

/* callbackHeightAgl() //{ */

void TransformManager::callbackHeightAgl(const mrs_msgs::msg::Float64Stamped::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  mrs_lib::ScopeTimer scope_timer = mrs_lib::ScopeTimer(node_, "TransformManager::callbackHeightAgl", ch_->scope_timer.logger, ch_->scope_timer.enabled);

  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp    = msg->header.stamp;
  tf_msg.header.frame_id = ch_->frames.ns_fcu_untilted;
  tf_msg.child_frame_id  = msg->header.frame_id;

  tf_msg.transform.translation.x = 0;
  tf_msg.transform.translation.y = 0;
  tf_msg.transform.translation.z = -msg->value;
  tf_msg.transform.rotation.x    = 0;
  tf_msg.transform.rotation.y    = 0;
  tf_msg.transform.rotation.z    = 0;
  tf_msg.transform.rotation.w    = 1;

  if (Support::noNans(tf_msg)) {
    try {
      broadcaster_->sendTransform(tf_msg);
    }
    catch (...) {
      RCLCPP_ERROR(node_->get_logger(), "exception caught ");
      error_pub_height_agl_->addGeneralError(transform_manager::error_type_t::transform_failed, "Could not publish height_agl TF");
    }
  } else {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: NaN detected in transform from %s to %s. Not publishing tf.", getPrintName().c_str(),
                         tf_msg.header.frame_id.c_str(), tf_msg.child_frame_id.c_str());
    error_pub_height_agl_->addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in AGL height, height_agl not published");
  }
  RCLCPP_INFO_ONCE(node_->get_logger(), "[%s]: Broadcasting transform from parent frame: %s to child frame: %s", getPrintName().c_str(),
                   tf_msg.header.frame_id.c_str(), tf_msg.child_frame_id.c_str());
}

//}

/* callbackAltitudeAmsl() //{ */

void TransformManager::callbackAltitudeAmsl([[maybe_unused]] const mrs_msgs::msg::HwApiAltitude::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  // Currently not used. Not clear what this message from hw_api should be for. Transform manager publishes the AMSL altitude from RTK or GNSS messages.
}

//}

/* publishAmslTf() //{ */

void TransformManager::publishAmslTf(const double altitude, const rclcpp::Time &stamp, const std::string &input_name,
                                     mrs_lib::errorgraph::ErrorPublisher &error_pub) {

  if (!is_initialized_) {
    return;
  }

  // Currently not used. Not clear what this message should be for. Altitude data is taken eiter from RTK or GNSS.
  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp    = stamp;
  tf_msg.header.frame_id = ch_->frames.ns_fcu_untilted;
  tf_msg.child_frame_id  = ch_->frames.ns_amsl;

  tf_msg.transform.translation.x = 0;
  tf_msg.transform.translation.y = 0;
  tf_msg.transform.translation.z = -altitude;
  tf_msg.transform.rotation.x    = 0;
  tf_msg.transform.rotation.y    = 0;
  tf_msg.transform.rotation.z    = 0;
  tf_msg.transform.rotation.w    = 1;

  if (Support::noNans(tf_msg)) {
    try {
      broadcaster_->sendTransform(tf_msg);
    }
    catch (...) {
      RCLCPP_ERROR(node_->get_logger(), "exception caught ");
      error_pub.addGeneralError(transform_manager::error_type_t::transform_failed, "Could not publish AMSL TF from " + input_name);
    }
  } else {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: NaN detected in transform from %s to %s. Not publishing tf.", getPrintName().c_str(),
                         tf_msg.header.frame_id.c_str(), tf_msg.child_frame_id.c_str());
    error_pub.addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in " + input_name + " altitude, AMSL not published");
  }
  RCLCPP_INFO_ONCE(node_->get_logger(), "[%s]: Broadcasting transform from parent frame: %s to child frame: %s", getPrintName().c_str(),
                   tf_msg.header.frame_id.c_str(), tf_msg.child_frame_id.c_str());
}

//}

/* callbackHwApiOrientation() //{ */

void TransformManager::callbackHwApiOrientation(const geometry_msgs::msg::QuaternionStamped::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  mrs_lib::ScopeTimer scope_timer = mrs_lib::ScopeTimer(node_, "TransformManager::publishFcuUntilted", ch_->scope_timer.logger, ch_->scope_timer.enabled);

  if (publish_fcu_untilted_tf_) {
    publishFcuUntiltedTf(msg);
  }
}

//}

/* callbackGnss() //{ */

void TransformManager::callbackGnss(const sensor_msgs::msg::NavSatFix::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  mrs_lib::ScopeTimer scope_timer = mrs_lib::ScopeTimer(node_, "TransformManager::callbackGnss", ch_->scope_timer.logger, ch_->scope_timer.enabled);

  double out_x;
  double out_y;

  mrs_lib::UTM(msg->latitude, msg->longitude, &out_x, &out_y);

  if (!std::isfinite(out_x)) {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: NaN detected in UTM variable \"out_x\"!!!", getPrintName().c_str());
    error_pub_gnss_->addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in GNSS, UTM not computed");
    return;
  }

  if (!std::isfinite(out_y)) {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: NaN detected in UTM variable \"out_y\"!!!", getPrintName().c_str());
    error_pub_gnss_->addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in GNSS, UTM not computed");
    return;
  }

  if (msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX) {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: NavSatFix has no GNSS fix!!!", getPrintName().c_str());
    if (world_origin_use_home_position_ && !home_position_ready_) {
      error_pub_gnss_->addGeneralError(transform_manager::error_type_t::no_fix, "No GNSS fix for the home-position world origin");
    }
    return;
  }

  geometry_msgs::msg::Point utm_origin;
  utm_origin.x = out_x;
  utm_origin.y = out_y;
  utm_origin.z = msg->altitude;

  publishAmslTf(msg->altitude, msg->header.stamp, "GNSS", *error_pub_gnss_);

  if (got_utm_offset_) {
    return;
  }

  // in home-position mode, pin the world_origin to this first usable fix
  if (world_origin_use_home_position_) {
    captureHomeWorldOrigin(utm_origin);
  }

  RCLCPP_INFO(node_->get_logger(), "[%s]: utm_origin position calculated as: x: %.2f, y: %.2f, z: %.2f from GNSS", getPrintName().c_str(), utm_origin.x,
              utm_origin.y, utm_origin.z);

  geometry_msgs::msg::Point world_origin;
  {
    std::scoped_lock lock(mtx_broadcast_world_origin_);
    world_origin = world_origin_;
  }

  for (size_t i = 0; i < tf_sources_.size(); i++) {
    tf_sources_[i]->setUtmOrigin(utm_origin);
    tf_sources_[i]->setWorldOrigin(world_origin);
  }

  got_utm_offset_ = true;
}

//}

/* callbackRtkGps() //{ */

void TransformManager::callbackRtkGps(const mrs_msgs::msg::RtkGps::ConstSharedPtr msg) {

  if (!is_initialized_) {
    return;
  }

  mrs_lib::ScopeTimer scope_timer = mrs_lib::ScopeTimer(node_, "TransformManager::callbackRtkGps", ch_->scope_timer.logger, ch_->scope_timer.enabled);

  geometry_msgs::msg::PoseStamped rtk_pos;

  if (!std::isfinite(msg->gps.latitude)) {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s] NaN detected in RTK variable \"msg->latitude\"!!!", getPrintName().c_str());
    error_pub_rtk_->addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in RTK latitude");
    return;
  }

  if (!std::isfinite(msg->gps.longitude)) {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s] NaN detected in RTK variable \"msg->longitude\"!!!", getPrintName().c_str());
    error_pub_rtk_->addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in RTK longitude");
    return;
  }

  if (!std::isfinite(msg->gps.altitude)) {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s] NaN detected in RTK variable \"msg->altitude\"!!!", getPrintName().c_str());
    error_pub_rtk_->addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in RTK altitude");
    return;
  }

  if (msg->fix_type.fix_type != mrs_msgs::msg::RtkFixType::RTK_FIX) {
    RCLCPP_INFO_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s] %s RTK FIX", getPrintName().c_str(), Support::waiting_for_string.c_str());
    if (world_origin_use_home_position_ && !home_position_ready_) {
      error_pub_rtk_->addGeneralError(transform_manager::error_type_t::no_fix, "No RTK FIX for the home-position world origin");
    }
    return;
  }

  rtk_pos.header = msg->header;
  mrs_lib::UTM(msg->gps.latitude, msg->gps.longitude, &rtk_pos.pose.position.x, &rtk_pos.pose.position.y);
  rtk_pos.pose.position.z  = msg->gps.altitude;
  rtk_pos.pose.orientation = mrs_lib::AttitudeConverter(0, 0, 0);

  // transform the RTK position from antenna to FCU
  auto res = transformRtkToFcu(rtk_pos);
  if (res) {
    rtk_pos.pose = res.value();
  } else {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: transform to fcu failed", getPrintName().c_str());
    error_pub_rtk_->addGeneralError(transform_manager::error_type_t::transform_failed, "Could not transform RTK to FCU");
    return;
  }

  geometry_msgs::msg::Point utm_origin;
  utm_origin.x = rtk_pos.pose.position.x;
  utm_origin.y = rtk_pos.pose.position.y;
  utm_origin.z = rtk_pos.pose.position.z;

  publishAmslTf(rtk_pos.pose.position.z, msg->header.stamp, "RTK", *error_pub_rtk_);

  if (got_utm_offset_) {
    return;
  }

  // in home-position mode, pin the world_origin to this first usable fix
  if (world_origin_use_home_position_) {
    captureHomeWorldOrigin(utm_origin);
  }

  RCLCPP_INFO(node_->get_logger(), "[%s]: utm_origin position calculated as: x: %.2f, y: %.2f, z: %.2f from RTK msg", getPrintName().c_str(), utm_origin.x,
              utm_origin.y, utm_origin.z);

  geometry_msgs::msg::Point world_origin;
  {
    std::scoped_lock lock(mtx_broadcast_world_origin_);
    world_origin = world_origin_;
  }

  for (size_t i = 0; i < tf_sources_.size(); i++) {
    tf_sources_[i]->setUtmOrigin(utm_origin);
    tf_sources_[i]->setWorldOrigin(world_origin);
  }

  got_utm_offset_ = true;
}

/*//{ callbackSetWorldOrigin() */
bool TransformManager::callbackSetWorldOrigin(const std::shared_ptr<mrs_msgs::srv::ReferenceStampedSrv::Request>  request,
                                              const std::shared_ptr<mrs_msgs::srv::ReferenceStampedSrv::Response> response) {

  if (!is_initialized_) {
    response->success = false;
    response->message = "Could not set world origin";
    return true;
  }

  mrs_lib::ScopeTimer scope_timer = mrs_lib::ScopeTimer(node_, "TransformManager::callbackSetWorldOrigin", ch_->scope_timer.logger, ch_->scope_timer.enabled);


  geometry_msgs::msg::Point world_origin;

  if (request->header.frame_id.find("latlon_origin") != std::string::npos) {
    const double lat = request->reference.position.x;
    const double lon = request->reference.position.y;
    mrs_lib::UTM(lat, lon, &world_origin.x, &world_origin.y);
    RCLCPP_INFO(node_->get_logger(), "Setting world origin to lat: %.6f lon: %.6f", request->reference.position.x, request->reference.position.y);
  } else if (request->header.frame_id.find("utm_origin") != std::string::npos) {
    world_origin.x = request->reference.position.x;
    world_origin.y = request->reference.position.y;
    RCLCPP_INFO(node_->get_logger(), "Setting world origin to x: %.2f y: %.2f UTM", request->reference.position.x, request->reference.position.y);
  } else {
    RCLCPP_WARN(node_->get_logger(), "Requested unsupported frame_id: \"%s\" in set_world_origin service. Supported are: latlon_origin, utm_origin",
                request->header.frame_id.c_str());
    response->success = false;
    response->message = "Requested unsupported frame_id. Supported are: latlon_origin, utm_origin";
    return true;
  }

  for (size_t i = 0; i < tf_sources_.size(); i++) {
    tf_sources_[i]->changeWorldOrigin(world_origin);
  }

  // local_origin is anchored to the first uav_state, which was received in the pre-reset frame; drop
  // it so the next uav_state re-anchors it, otherwise the frame stays offset by the world origin
  is_first_frame_id_set_        = false;
  is_local_static_tf_published_ = false;

  response->success = true;
  response->message = "World origin set successfully";

  return true;
}
/*//}*/

/*//{ captureHomeWorldOrigin() */
// Pins the world_origin to the first usable GNSS/RTK fix, so the UAV starts at (0, 0) in the
// world_origin frame. The world_origin frame is therefore offset from utm_origin by exactly these
// UTM coordinates of the home position.
void TransformManager::captureHomeWorldOrigin(const geometry_msgs::msg::Point &utm_origin) {

  {
    std::scoped_lock lock(mtx_broadcast_world_origin_);
    world_origin_.x = utm_origin.x;
    world_origin_.y = utm_origin.y;
    world_origin_.z = 0;
  }

  home_position_ready_ = true;
}
/*//}*/

/*//{ timerSetHomeWorldOrigin() */
void TransformManager::timerSetHomeWorldOrigin() {

  if (home_position_confirmed_) {
    timer_set_home_world_origin_->stop();
    return;
  }

  if (!home_position_ready_) {
    return;
  }

  if (home_position_pending_future_.has_value()) {

    if (home_position_pending_future_->wait_for(std::chrono::seconds(0)) != std::future_status::ready) {
      return;
    }

    const auto res = home_position_pending_future_->get();
    home_position_pending_future_.reset();

    if (res && res->success) {
      RCLCPP_INFO(node_->get_logger(), "[%s]: home-position world_origin confirmed by EstimationManager", getPrintName().c_str());
      home_position_confirmed_ = true;
      timer_set_home_world_origin_->stop();
      return;
    }

    RCLCPP_INFO_THROTTLE(node_->get_logger(), *clock_, 5000, "[%s]: %s EstimationManager to accept the home-position world_origin, retrying",
                         getPrintName().c_str(), Support::waiting_for_string.c_str());
  }

  // the "home_position_" prefix marks this as the automated push so EstimationManager can tell it
  // apart from an unrelated caller during the boot window when its callback guard is relaxed
  auto request             = std::make_shared<mrs_msgs::srv::ReferenceStampedSrv::Request>();
  request->header.frame_id = "home_position_utm_origin";

  {
    std::scoped_lock lock(mtx_broadcast_world_origin_);
    request->reference.position.x = world_origin_.x;
    request->reference.position.y = world_origin_.y;
  }

  home_position_pending_future_ = srvch_set_world_origin_out_.callAsync(request);
}
/*//}*/

/*//{ callbackIsWorldOriginReady() */
bool TransformManager::callbackIsWorldOriginReady([[maybe_unused]] const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
                                                  const std::shared_ptr<std_srvs::srv::Trigger::Response>                 response) {

  response->success = !world_origin_use_home_position_ || home_position_confirmed_;
  response->message = response->success ? "" : "waiting for home-position world_origin to be confirmed by EstimationManager";

  return true;
}
/*//}*/

/* timerCheckStaticTfs() //{ */
void TransformManager::timerCheckStaticTfs() {

  if (static_tfs_checked_) {
    return;
  }

  static_tfs_attempts_++;

  if (isRtkUsed() && !got_rtk_antenna_tf_) {
    if (ch_->transformer->getTransform(ch_->frames.ns_rtk_antenna, ch_->frames.ns_fcu, clock_->now())) {
      RCLCPP_INFO(node_->get_logger(), "[%s] got tf from FCU to RTK antenna", getPrintName().c_str());
      got_rtk_antenna_tf_ = true;
    } else {
      RCLCPP_INFO(node_->get_logger(), "[%s] %s tf from FCU to RTK antenna", getPrintName().c_str(), Support::waiting_for_string.c_str());
    }
  }

  const std::string ns_garmin = ch_->uav_name + "/garmin";

  if (isGarminUsed() && !got_garmin_tf_) {
    if (ch_->transformer->getTransform(ns_garmin, ch_->frames.ns_fcu, clock_->now())) {
      RCLCPP_INFO(node_->get_logger(), "[%s] got tf from FCU to GARMIN", getPrintName().c_str());
      got_garmin_tf_ = true;
    } else {
      RCLCPP_INFO(node_->get_logger(), "[%s] %s tf from FCU to GARMIN", getPrintName().c_str(), Support::waiting_for_string.c_str());
    }
  }

  const bool rtk_ok    = !isRtkUsed() || got_rtk_antenna_tf_;
  const bool garmin_ok = !isGarminUsed() || got_garmin_tf_;

  if (rtk_ok && garmin_ok) {
    static_tfs_checked_ = true;
    is_initialized_     = true;
    RCLCPP_INFO(node_->get_logger(), "[%s]: initialized", getPrintName().c_str());
    return;
  }

  if (static_tfs_attempts_ < _static_tfs_max_attempts_) {
    return;
  }

  static_tfs_checked_ = true;

  if (!rtk_ok) {
    RCLCPP_ERROR(node_->get_logger(), "[%s]: The transform from FCU to RTK antenna is not defined. Please provide static tf from %s to %s.",
                 getPrintName().c_str(), ch_->frames.ns_fcu.c_str(), ch_->frames.ns_rtk_antenna.c_str());
    error_publisher_->addOneshotError("RTK antenna TF not available.");
  }

  if (!garmin_ok) {
    RCLCPP_ERROR(node_->get_logger(), "[%s]: The transform from FCU to GARMIN is not defined. Please provide static tf from %s to %s.", getPrintName().c_str(),
                 ch_->frames.ns_fcu.c_str(), ns_garmin.c_str());
    error_publisher_->addOneshotError("Garmin TF not available.");
  }

  error_publisher_->flushAndShutdown();
}
//}

/* isRtkUsed() //{ */
bool TransformManager::isRtkUsed() const {
  return utm_source_name_ == "rtk" || utm_source_name_ == "rtk_garmin";
}
//}

/* isGarminUsed() //{ */
bool TransformManager::isGarminUsed() const {
  return std::any_of(estimator_names_.begin(), estimator_names_.end(),
                     [](const std::string &estimator_name) { return estimator_name.find("garmin") != std::string::npos; });
}
//}

/*//{ publishFcuUntiltedTf() */
void TransformManager::publishFcuUntiltedTf(const geometry_msgs::msg::QuaternionStamped::ConstSharedPtr msg) {

  mrs_lib::ScopeTimer scope_timer = mrs_lib::ScopeTimer(node_, "TransformManager::publishFcuUntilted", ch_->scope_timer.logger, ch_->scope_timer.enabled);

  if (!Support::noNans(msg->quaternion)) {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: NaN in orientation, not publishing fcu_untilted tf", getPrintName().c_str());
    error_pub_orientation_->addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in orientation, fcu_untilted not published");
    return;
  }

  double heading;

  try {
    heading = mrs_lib::AttitudeConverter(msg->quaternion).getHeading();
  }
  catch (...) {
    RCLCPP_ERROR(node_->get_logger(), "[%s]: Exception caught during getting heading", getPrintName().c_str());
    error_pub_orientation_->addGeneralError(transform_manager::error_type_t::transform_failed,
                                            "Could not get heading from orientation, fcu_untilted not published");
    return;
  }
  scope_timer.checkpoint("heading");

  const Eigen::Matrix3d odom_pixhawk_R = mrs_lib::AttitudeConverter(msg->quaternion);
  const Eigen::Matrix3d undo_heading_R = mrs_lib::AttitudeConverter(Eigen::AngleAxis(-heading, Eigen::Vector3d(0, 0, 1)));

  const tf2::Quaternion q     = mrs_lib::AttitudeConverter(undo_heading_R * odom_pixhawk_R);
  const tf2::Quaternion q_inv = q.inverse();

  scope_timer.checkpoint("q inverse");

  geometry_msgs::msg::TransformStamped tf;
  tf.header.stamp            = msg->header.stamp; // TODO(petrlmat) rclcpp::Time::now()?
  tf.header.frame_id         = ch_->frames.ns_fcu;
  tf.child_frame_id          = ch_->frames.ns_fcu_untilted;
  tf.transform.translation.x = 0.0;
  tf.transform.translation.y = 0.0;
  tf.transform.translation.z = 0.0;
  tf.transform.rotation      = mrs_lib::AttitudeConverter(q_inv);

  scope_timer.checkpoint("tf fill");
  if (Support::noNans(tf)) {
    broadcaster_->sendTransform(tf);
  } else {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: NaN encountered in fcu_untilted tf", getPrintName().c_str());
    error_pub_orientation_->addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in orientation, fcu_untilted not published");
  }
  scope_timer.checkpoint("tf pub");
}

//}

/* publishLocalTf() //{ */

void TransformManager::publishLocalTf() {

  mrs_lib::ScopeTimer scope_timer = mrs_lib::ScopeTimer(node_, getPrintName() + "::publishLocalTf", ch_->scope_timer.logger, ch_->scope_timer.enabled);

  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = pose_first_.header.stamp;

  tf_msg.header.frame_id       = ns_fixed_origin_child_frame_id_;
  tf_msg.child_frame_id        = ns_local_origin_child_frame_id_;
  tf_msg.transform.translation = Support::pointToVector3(pose_first_.pose.position);
  tf_msg.transform.rotation    = pose_first_.pose.orientation;

  if (Support::noNans(tf_msg)) {

    try {
      static_broadcaster_->sendTransform(tf_msg);
    }
    catch (...) {
      RCLCPP_ERROR(node_->get_logger(), "[%s]: exception caught while publishing tf from %s to %s", getPrintName().c_str(), tf_msg.header.frame_id.c_str(),
                   tf_msg.child_frame_id.c_str());
      error_pub_uav_state_->addGeneralError(transform_manager::error_type_t::transform_failed, "Could not publish local_origin TF");
    }

  } else {
    RCLCPP_WARN_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: NaN detected in transform from %s to %s. Not publishing tf.", getPrintName().c_str(),
                         tf_msg.header.frame_id.c_str(), tf_msg.child_frame_id.c_str());
    error_pub_uav_state_->addGeneralError(transform_manager::error_type_t::nan_in_data, "NaN in UAV state, local_origin not published");
  }
  RCLCPP_INFO_ONCE(node_->get_logger(), "[%s]: Broadcasting transform from parent frame: %s to child frame: %s", getPrintName().c_str(),
                   tf_msg.header.frame_id.c_str(), tf_msg.child_frame_id.c_str());
  is_local_static_tf_published_ = true;
}

//}

/* transformRtkToFcu() //{ */

std::optional<geometry_msgs::msg::Pose> TransformManager::transformRtkToFcu(const geometry_msgs::msg::PoseStamped &pose_in) const {

  geometry_msgs::msg::PoseStamped pose_tmp = pose_in;

  // inject current orientation into rtk pose
  auto res1 = ch_->transformer->getTransform(ch_->frames.ns_fcu_untilted, ch_->frames.ns_fcu, clock_->now());
  if (res1) {
    pose_tmp.pose.orientation = res1.value().transform.rotation;
  } else {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: Could not obtain transform from %s to %s.", getPrintName().c_str(),
                          ch_->frames.ns_fcu_untilted.c_str(), ch_->frames.ns_fcu.c_str());
    return {};
  }

  // invert tf
  tf2::Transform                  tf_utm_to_antenna = Support::tf2FromPose(pose_tmp.pose);
  geometry_msgs::msg::PoseStamped utm_in_antenna;
  utm_in_antenna.pose            = Support::poseFromTf2(tf_utm_to_antenna.inverse());
  utm_in_antenna.header.stamp    = pose_in.header.stamp;
  utm_in_antenna.header.frame_id = ch_->frames.ns_rtk_antenna;

  // transform to fcu
  geometry_msgs::msg::PoseStamped utm_in_fcu;
  utm_in_fcu.header.frame_id = ch_->frames.ns_fcu;
  utm_in_fcu.header.stamp    = pose_in.header.stamp;
  auto res2                  = ch_->transformer->transformSingle(utm_in_antenna, ch_->frames.ns_fcu);

  if (res2) {
    utm_in_fcu = res2.value();
  } else {
    RCLCPP_ERROR_THROTTLE(node_->get_logger(), *clock_, 1000, "[%s]: Could not transform RTK pose from %s to %s.", getPrintName().c_str(),
                          utm_in_antenna.header.frame_id.c_str(), ch_->frames.ns_fcu.c_str());
    return {};
  }

  // invert tf
  tf2::Transform           tf_fcu_to_utm = Support::tf2FromPose(utm_in_fcu.pose);
  geometry_msgs::msg::Pose fcu_in_utm    = Support::poseFromTf2(tf_fcu_to_utm.inverse());

  return fcu_in_utm;
}

//}

/* getName() //{ */

std::string TransformManager::getName() const {
  return name_;
}

//}

/* getPrintName() //{ */

std::string TransformManager::getPrintName() const {
  return nodelet_name_;
}

//}

} // namespace transform_manager

} // namespace mrs_uav_managers

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mrs_uav_managers::transform_manager::TransformManager)
