#include "bota_driver/bota_driver_node.hpp"
#include "bota_driver/bota_driver_ros_logging.hpp"
#include <chrono>
#include <stdexcept>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/wrench_stamped.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "bota_driver/msg/bota_frame.hpp"
#include "std_srvs/srv/trigger.hpp"

#include <rclcpp_components/register_node_macro.hpp>

using namespace std::chrono_literals;

namespace bota_driver
{

// Construction errors are reported by throwing, never with rclcpp::shutdown():
// inside a component container a shutdown would take down every other component
// too. The container catches the exception and reports the failed load; the
// standalone executable (bota_driver_node_main.cpp) exits with an error code.
BotaDriverNode::BotaDriverNode(const rclcpp::NodeOptions &options)
    : Node("bota_driver_node", options)
{
  // Get mandatory config file parameter
  try
  {
    config_file_ = declare_parameter<std::string>("config_file");
    RCLCPP_INFO(get_logger(), "Using config file: '%s'", config_file_.c_str());
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(get_logger(),
                 "Required parameter 'config_file' was not provided. "
                 "Please set it in your launch file or via --ros-args -p config_file:=<path>");
    throw std::runtime_error("Required parameter 'config_file' was not provided");
  }

  // Get mandatory output_rate parameter
  try
  {
    // Try to declare it as a double
    output_rate_ = declare_parameter<float>("output_rate");
  }
  catch (const rclcpp::exceptions::InvalidParameterTypeException &e)
  {
    // They passed an integer → redeclare as int to pick it up
    RCLCPP_WARN(get_logger(),
                "Parameter 'output_rate' was provided as integer; converting to float");
    try
    {
      int tmp = declare_parameter<int>("output_rate");
      output_rate_ = static_cast<float>(tmp);
    }
    catch (const std::exception &e2)
    {
      // Even the int‐declare failed (i.e. no override at all)
      RCLCPP_FATAL(get_logger(),
                   "Required parameter 'output_rate' was not provided: %s",
                   e2.what());
      throw std::runtime_error("Required parameter 'output_rate' was not provided");
    }
  }
  catch (const std::exception &e)
  {
    // Any other problem (missing entirely, bad name, etc) → fatal
    RCLCPP_FATAL(get_logger(),
                 "Required parameter 'output_rate' was not provided or is invalid: %s",
                 e.what());
    throw std::runtime_error("Required parameter 'output_rate' was not provided or is invalid");
  }

  if (output_rate_ < 0.0)
  {
    RCLCPP_FATAL(get_logger(),
                 "output_rate must be >= 0 (0: rate set by the stream, >0: timed polling from the buffer)");
    throw std::runtime_error("Parameter 'output_rate' must be >= 0");
  }
  RCLCPP_INFO(get_logger(), "Using output rate: %.2f Hz", output_rate_);

  // The messages are published in the "<node name>_wrench" frame: the node name
  // must match the prefix given to the sensor xacro (link "${prefix}_wrench")
  frame_id_ = std::string(get_name()) + "_wrench";
  RCLCPP_INFO(get_logger(), "Publishing in frame: '%s'", frame_id_.c_str());

  // Initialize driver with the user-provided config file
  try
  {
    bota_driver::let_driver_messages_through(get_logger());
    driver_ = std::make_unique<bota::BotaDriver>(
        config_file_, bota_driver::make_ros_log_callback(get_logger()));
  }
  catch (const std::exception &e)
  {
    RCLCPP_FATAL(get_logger(),
                 "Failed to initialize BotaDriver with config file '%s': %s",
                 config_file_.c_str(), e.what());
    throw;
  }

  // Publishers and service are private to the node: /<namespace>/<node name>/...
  publisher_bota_wrench_ =
      create_publisher<geometry_msgs::msg::WrenchStamped>("~/wrench", 10);
  publisher_bota_imu_ =
      create_publisher<sensor_msgs::msg::Imu>("~/imu", 10);
  publisher_bota_frame_ =
      create_publisher<bota_driver::msg::BotaFrame>("~/bota_frame", 10);

  tare_service_ = create_service<std_srvs::srv::Trigger>(
      "~/tare", std::bind(&BotaDriverNode::tare_callback, this,
                          std::placeholders::_1, std::placeholders::_2));

  if(!driver_->configure())
  {
    RCLCPP_FATAL(get_logger(), "Failed to configure BotaDriver");
    throw std::runtime_error("Failed to configure BotaDriver");
  }

  if(!driver_->activate())
  {
    RCLCPP_FATAL(get_logger(), "Failed to activate BotaDriver");
    throw std::runtime_error("Failed to activate BotaDriver");
  }

  // Sync vs Async reading setup
  if (output_rate_ == 0.0)
  {
    RCLCPP_INFO(get_logger(),
                "Async reading: topic rate set by sensor stream");
    start_async_reading();
  }
  else
  {
    RCLCPP_INFO(get_logger(),
                "Sync reading: polling data from the buffer and publishing at %.2f Hz", output_rate_);
    auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::duration<double>(1.0 / output_rate_));
    timer_ = create_wall_timer(period, std::bind(&BotaDriverNode::read_sync_and_publish, this));
  }

  RCLCPP_INFO(get_logger(), "BotaDriverNode initialized successfully");
}

BotaDriverNode::~BotaDriverNode()
{
  RCLCPP_INFO(get_logger(), "%s shutting down", get_name());
  stop_async_reading();

  // No rclcpp::shutdown() here: the node may be one of several components in a
  // container, and the process is already going down or unloading this node.
  if(!driver_->deactivate()){
    RCLCPP_ERROR(get_logger(), "Failed to deactivate BotaDriver");
  }

  if(!driver_->shutdown()){
    RCLCPP_ERROR(get_logger(), "Failed to shutdown BotaDriver");
  }
}

void BotaDriverNode::publish_frame_data(const bota::BotaFrame &frame)
{
  // Get the current time so the topics can be stamped with the same time
  rclcpp::Time stamp = now();

  // Messages are allocated as unique_ptr and moved into publish(): with
  // intra-process communication enabled (use_intra_process_comms), subscribers
  // in the same process receive them without a copy (zero-copy).

  // Wrench
  auto wrench_msg = std::make_unique<geometry_msgs::msg::WrenchStamped>();
  wrench_msg->header.stamp = stamp;
  wrench_msg->header.frame_id = frame_id_;
  wrench_msg->wrench.force.x = frame.force[0];
  wrench_msg->wrench.force.y = frame.force[1];
  wrench_msg->wrench.force.z = frame.force[2];
  wrench_msg->wrench.torque.x = frame.torque[0];
  wrench_msg->wrench.torque.y = frame.torque[1];
  wrench_msg->wrench.torque.z = frame.torque[2];

  // Imu
  auto imu_msg = std::make_unique<sensor_msgs::msg::Imu>();
  imu_msg->header.stamp = stamp;
  imu_msg->header.frame_id = frame_id_;
  imu_msg->orientation.x = 0.0; // Assuming no orientation data available
  imu_msg->orientation.y = 0.0;
  imu_msg->orientation.z = 0.0;
  imu_msg->orientation.w = 1.0; // Default orientation (no rotation)
  imu_msg->angular_velocity.x = frame.angular_rate[0];
  imu_msg->angular_velocity.y = frame.angular_rate[1];
  imu_msg->angular_velocity.z = frame.angular_rate[2];
  imu_msg->linear_acceleration.x = frame.acceleration[0];
  imu_msg->linear_acceleration.y = frame.acceleration[1];
  imu_msg->linear_acceleration.z = frame.acceleration[2];
  imu_msg->orientation_covariance.fill(0.0);
  imu_msg->angular_velocity_covariance.fill(0.0);
  imu_msg->linear_acceleration_covariance.fill(0.0);

  // Full frame (embeds copies of the wrench and IMU messages, so it is filled
  // before those are moved out)
  auto bf_msg = std::make_unique<bota_driver::msg::BotaFrame>();

  bf_msg->throttled = frame.status.bits.throttled;
  bf_msg->overrange = frame.status.bits.overrange;
  bf_msg->invalid = frame.status.bits.invalid;
  bf_msg->raw = frame.status.bits.raw;

  bf_msg->wrench = *wrench_msg;
  bf_msg->imu = *imu_msg;
  bf_msg->temperature = frame.temperature;
  bf_msg->timestamp = frame.timestamp;

  publisher_bota_wrench_->publish(std::move(wrench_msg));
  publisher_bota_imu_->publish(std::move(imu_msg));
  publisher_bota_frame_->publish(std::move(bf_msg));
}

void BotaDriverNode::read_sync_and_publish()
{
  try
  {
    auto frame = driver_->readFrame();
    publish_frame_data(frame);
  }
  catch (const std::exception &e)
  {
    RCLCPP_ERROR(get_logger(), "Error reading sync: %s", e.what());

    if(!driver_->shutdown()){
      RCLCPP_ERROR(get_logger(), "Failed to shutdown BotaDriver after sync read error");
      rclcpp::shutdown();
    }
  }
}

void BotaDriverNode::start_async_reading()
{
  async_thread_running_ = true;
  async_thread_ = std::thread(&BotaDriverNode::async_reading_loop, this);
}

void BotaDriverNode::async_reading_loop()
{
  while (async_thread_running_ && rclcpp::ok())
  {
    try
    {
      auto frame = driver_->readFrameBlocking();
      publish_frame_data(frame);
    }
    catch (const std::exception &e)
    {
      RCLCPP_ERROR(get_logger(), "Error in async read: %s", e.what());

      if(!driver_->shutdown()){
        RCLCPP_ERROR(get_logger(), "Failed to shutdown BotaDriver after async read error");
        rclcpp::shutdown();
      }
      std::this_thread::sleep_for(100ms);
    }
  }
}

void BotaDriverNode::stop_async_reading()
{
  async_thread_running_ = false;
  if (async_thread_.joinable())
  {
    async_thread_.join();
  }
}

void BotaDriverNode::tare_callback(
    const std::shared_ptr<std_srvs::srv::Trigger::Request> request,
    std::shared_ptr<std_srvs::srv::Trigger::Response> response)
{
  (void)request; // Mark as unused

  try
  {
    // Stop the async reading if it's running
    if (async_thread_running_)
    {
      stop_async_reading();
    }

    // Bring the driver from ACTIVE to INACTIVE state
    if (!driver_->deactivate())
    {
      RCLCPP_ERROR(get_logger(), "Failed to deactivate BotaDriver before tare");
      rclcpp::shutdown();
      return;
    }

    // Call the tare method
    if (driver_->tare())
    {
      RCLCPP_INFO(get_logger(), "Sensor tared successfully");
      response->success = true;
      response->message = "Sensor tared successfully";
    }
    else
    {
      RCLCPP_ERROR(get_logger(), "Tare operation failed");
      response->success = false;
      response->message = "Tare operation failed";
    }

    // Bring the driver from INACTIVE to ACTIVE state
    if (!driver_->activate())
    {
      RCLCPP_ERROR(get_logger(), "Failed to activate BotaDriver after tare");
      rclcpp::shutdown();
      return;
    }

    // Start async reading again
    if (output_rate_ == 0.0)
    {
      start_async_reading();
    }
  }
  catch (const std::exception &e)
  {
    RCLCPP_ERROR(get_logger(), "Failed to tare sensor: %s", e.what());
    response->success = false;
    response->message = "Failed to tare sensor: " + std::string(e.what());
  }
}

}  // namespace bota_driver

// Register as a composable node: bota_driver::BotaDriverNode
RCLCPP_COMPONENTS_REGISTER_NODE(bota_driver::BotaDriverNode)
