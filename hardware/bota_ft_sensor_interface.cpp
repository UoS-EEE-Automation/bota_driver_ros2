#include <array>
#include <memory>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include <hardware_interface/sensor_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <hardware_interface/version.h>
#include <pluginlib/class_list_macros.hpp>

// ros2_control API selection
//   hardware_interface 2.x (Humble) and 4.x (Jazzy): legacy API
//     - on_init(const HardwareInfo &)
//     - export_state_interfaces() returning StateInterface objects bound to raw pointers
//   hardware_interface >= 5.x (Kilted, Lyrical, Rolling): new API
//     - on_init(const HardwareComponentInterfaceParams &)
//     - export_unlisted_state_interface_descriptions() + set_state()
//     (the legacy API is deprecated in 5.x and removed in 6.x)
#if HARDWARE_INTERFACE_VERSION_MAJOR >= 5
#define BOTA_HW_NEW_API 1
#endif

#include <rclcpp/logging.hpp>

#include "bota_driver.hpp"

namespace bota_driver
{

    class BotaFTSensor : public hardware_interface::SensorInterface
    {
    public:
        BotaFTSensor() = default;

#ifdef BOTA_HW_NEW_API
        hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams &params) override
        {
            // The base implementation stores the HardwareInfo in info_ and parses
            // the interfaces listed in the URDF.
            if (hardware_interface::SensorInterface::on_init(params) != hardware_interface::CallbackReturn::SUCCESS)
            {
                return hardware_interface::CallbackReturn::ERROR;
            }
            return init_from_hardware_info(params.hardware_info);
        }
#else
        hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo &hardware_info) override
        {
            info_ = hardware_info;
            return init_from_hardware_info(hardware_info);
        }
#endif

        hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & /*previous_state*/) override
        {
            if (!driver_)
            {
                RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "Driver is not initialized.");
                return hardware_interface::CallbackReturn::ERROR;
            }
            else
            {
                RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Configuring hardware interface...");

                // Call the driver's onConfigure() function.
                if (!driver_->configure())
                {
                    return hardware_interface::CallbackReturn::ERROR;
                }
            }
            RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Hardware interface configured successfully");
            return hardware_interface::CallbackReturn::SUCCESS;
        }

        hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & /*previous_state*/) override
        {
            if (!driver_)
            {
                RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "Driver is not initialized.");
                return hardware_interface::CallbackReturn::ERROR;
            }
            else
            {
                RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Cleaning up hardware interface...");

                // Call the driver's cleanup() function.
                if (!driver_->cleanup())
                {
                    return hardware_interface::CallbackReturn::ERROR;
                }
            }
            RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Hardware interface cleaned up successfully");
            return hardware_interface::CallbackReturn::SUCCESS;
        }

        hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & /*previous_state*/) override
        {
            if (!driver_)
            {
                RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "Driver is not initialized.");
                return hardware_interface::CallbackReturn::ERROR;
            }

            ///////////////////////////////////////////////////////////////
            if (tare_on_activation_)
            {
                RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Taring sensor...");
                if (!driver_->tare())
                {
                    RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "Failed to tare the sensor");
                    return hardware_interface::CallbackReturn::ERROR;
                }
                RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Sensor has been tared successfully");
            }
            else
            {
                RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Taring sensor on activation is disabled.");
            }

            ///////////////////////////////////////////////////////////////

            RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Activating hardware interface...");

            // Call the driver's activate() function.
            if (!driver_->activate())
            {
                return hardware_interface::CallbackReturn::ERROR;
            }

            // Set the hardware interface active flag to true
            hardware_interface_active_ = true;

            RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Hardware interface activated successfully");
            return hardware_interface::CallbackReturn::SUCCESS;
        }

        hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & /*previous_state*/) override
        {
            if (!driver_)
            {
                RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "Driver is not initialized.");
                return hardware_interface::CallbackReturn::ERROR;
            }
            else
            {
                RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Deactivating sensor...");

                // Call the driver's onDeactivate() function.
                if (!driver_->deactivate())
                {
                    return hardware_interface::CallbackReturn::ERROR;
                }
            }

            // Set the hardware interface active flag to false
            hardware_interface_active_ = false;

            RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Hardware interface deactivated successfully");
            return hardware_interface::CallbackReturn::SUCCESS;
        }

        hardware_interface::CallbackReturn on_shutdown(const rclcpp_lifecycle::State & /*previous_state*/) override
        {
            if (!driver_)
            {
                RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "Driver is not initialized.");
                return hardware_interface::CallbackReturn::ERROR;
            }
            else
            {
                RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Shutting down hardware interface...");

                // Call the driver's shutdown() function.
                if (!driver_->shutdown())
                {
                    return hardware_interface::CallbackReturn::ERROR;
                }
            }

            // Set the hardware interface active flag to false
            hardware_interface_active_ = false;

            RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Hardware interface shutdown successfully");
            return hardware_interface::CallbackReturn::SUCCESS;
        }

#ifdef BOTA_HW_NEW_API
        // None of these interfaces are listed in the URDF, so they are exported as
        // "unlisted" interfaces. ros2_control owns the storage and names them
        // "<sensor_name>/<interface>", exactly like the legacy API did.
        std::vector<hardware_interface::InterfaceDescription> export_unlisted_state_interface_descriptions() override
        {
            std::vector<hardware_interface::InterfaceDescription> descriptions;
            const auto table = state_table();
            descriptions.reserve(table.size());

            for (const auto &entry : table)
            {
                hardware_interface::InterfaceInfo interface_info;
                interface_info.name = entry.first;
                interface_info.data_type = "double";
                interface_info.size = 1;
                interface_info.enable_limits = false;
                descriptions.emplace_back(get_sensor_name(), interface_info);
            }
            return descriptions;
        }
#else
        std::vector<hardware_interface::StateInterface> export_state_interfaces() override
        {
            std::vector<hardware_interface::StateInterface> state_interfaces;
            const auto table = state_table();
            state_interfaces.reserve(table.size());

            for (const auto &entry : table)
            {
                state_interfaces.emplace_back(get_sensor_name(), entry.first, entry.second);
            }
            return state_interfaces;
        }
#endif

        // std::vector<hardware_interface::CommandInterface> export_command_interfaces() override
        // {
        //     std::vector<hardware_interface::CommandInterface> command_interfaces;

        //     return command_interfaces;
        // }

        hardware_interface::return_type read(const rclcpp::Time &, const rclcpp::Duration &) override
        {
            // RCLCPP_DEBUG(rclcpp::get_logger("BotaFTSensor"), "Reading sensor data.");

            if (!driver_)
            {
                RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "Driver is not initialized.");
                return hardware_interface::return_type::ERROR;
            }

            if (!hardware_interface_active_)
            {
                // RCLCPP_WARN(rclcpp::get_logger("BotaFTSensor"), "Hardware interface is not active.");

                // Fill the hardware interface with zeros
                status_throttled_ = 0.0;
                status_overrange_ = 0.0;
                status_invalid_ = 0.0;
                status_raw_ = 0.0;

                for (size_t i = 0; i < 3; ++i)
                {
                    force_data_[i] = 0.0;
                    torque_data_[i] = 0.0;
                    lin_acc_data_[i] = 0.0;
                    ang_vel_data_[i] = 0.0;
                }

                temperature_data_ = 0.0;
                timestamp_data_ = 0.0;

                publish_states();
                return hardware_interface::return_type::OK;
            }

            // If active, read the sensor data

            try
            {
                bota_frame_ = driver_->readFrame();
            }
            catch (const std::exception &e)
            {
                RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "Error reading sensor data: %s", e.what());
                RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "Measurements will default to zero.");

                status_ = 0.0;
                status_throttled_ = 0.0;
                status_overrange_ = 0.0;
                status_invalid_ = 0.0;
                status_raw_ = 0.0;

                for (size_t i = 0; i < 3; ++i)
                {
                    force_data_[i] = 0.0;
                    torque_data_[i] = 0.0;
                    lin_acc_data_[i] = 0.0;
                    ang_vel_data_[i] = 0.0;
                }

                publish_states();
                return hardware_interface::return_type::ERROR;
            }

            // Copy the data to the double variables that are exposed through the interfaces
            status_throttled_ = bota_frame_.status.bits.throttled ? 1.0 : 0.0;
            status_overrange_ = bota_frame_.status.bits.overrange ? 1.0 : 0.0;
            status_invalid_ = bota_frame_.status.bits.invalid ? 1.0 : 0.0;
            status_raw_ = bota_frame_.status.bits.raw ? 1.0 : 0.0;

            status_ = bota_frame_.status.bits.throttled &&
                              bota_frame_.status.bits.overrange &&
                              bota_frame_.status.bits.invalid &&
                              bota_frame_.status.bits.raw
                          ? 1.0
                          : 0.0;

            for (size_t i = 0; i < 3; ++i)
            {
                force_data_[i] = bota_frame_.force[i];
                torque_data_[i] = bota_frame_.torque[i];
                lin_acc_data_[i] = bota_frame_.acceleration[i];
                ang_vel_data_[i] = bota_frame_.angular_rate[i];
            }

            temperature_data_ = bota_frame_.temperature;
            timestamp_data_ = static_cast<double>(bota_frame_.timestamp);

            publish_states();
            return hardware_interface::return_type::OK;
        }

        // hardware_interface::return_type write(const rclcpp::Time &, const rclcpp::Duration &) override
        // {

        //     return hardware_interface::return_type::OK;
        // }

    private:
        hardware_interface::CallbackReturn init_from_hardware_info(const hardware_interface::HardwareInfo &hardware_info)
        {
            RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Initializing sensor...");

            ///////////////////////////////////////////

            if (hardware_info.hardware_parameters.find("config_file") == hardware_info.hardware_parameters.end())
            {
                RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "Missing 'config_file' parameter. Please provide an absolute path.");
                return hardware_interface::CallbackReturn::ERROR;
            }

            std::string config_file = hardware_info.hardware_parameters.at("config_file");

            /////////////////////////////////

            if (hardware_info.hardware_parameters.find("tare_on_activation") == hardware_info.hardware_parameters.end())
            {
                RCLCPP_WARN(rclcpp::get_logger("BotaFTSensor"), "Missing 'tare_on_activation' parameter. Defaulting to false.");
                tare_on_activation_ = false;
            }
            else
            {
                std::string tare_on_activation_str = hardware_info.hardware_parameters.at("tare_on_activation");
                if (tare_on_activation_str == "true")
                {
                    tare_on_activation_ = true;
                }
                else if (tare_on_activation_str == "false")
                {
                    tare_on_activation_ = false;
                }
                else
                {
                    RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "Invalid 'tare_on_activation' parameter value. Expected 'true' or 'false'.");
                    return hardware_interface::CallbackReturn::ERROR;
                }
            }

            /////////////////////////////////


            // Ensure the user provides an absolute path
            if (config_file.empty() || config_file[0] != '/')
            {
                RCLCPP_ERROR(rclcpp::get_logger("BotaFTSensor"), "The 'config_file' parameter must be an absolute path.");
                return hardware_interface::CallbackReturn::ERROR;
            }

            RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Loading sensor config from: %s", config_file.c_str());

            driver_ = std::make_unique<bota::BotaDriver>(config_file);

            // The interface only becomes active in on_activate()
            hardware_interface_active_ = false;

            RCLCPP_INFO(rclcpp::get_logger("BotaFTSensor"), "Hardware interface initialized successfully");
            return hardware_interface::CallbackReturn::SUCCESS;
        }

        // Single list of every exported state interface and the member that backs it.
        // Used by both the legacy and the new ros2_control API paths.
        std::vector<std::pair<std::string, double *>> state_table()
        {
            return {
                {"hardware_interface_active", &hardware_interface_active_},
                {"status", &status_},
                {"status.throttled", &status_throttled_},
                {"status.overrange", &status_overrange_},
                {"status.invalid", &status_invalid_},
                {"status.raw", &status_raw_},
                {"force.x", &force_data_[0]},
                {"force.y", &force_data_[1]},
                {"force.z", &force_data_[2]},
                {"torque.x", &torque_data_[0]},
                {"torque.y", &torque_data_[1]},
                {"torque.z", &torque_data_[2]},
                {"lin_acc.x", &lin_acc_data_[0]},
                {"lin_acc.y", &lin_acc_data_[1]},
                {"lin_acc.z", &lin_acc_data_[2]},
                {"ang_vel.x", &ang_vel_data_[0]},
                {"ang_vel.y", &ang_vel_data_[1]},
                {"ang_vel.z", &ang_vel_data_[2]},
                {"temperature", &temperature_data_},
                {"timestamp", &timestamp_data_},
            };
        }

        // Copy the member values into the interfaces owned by ros2_control.
        // With the legacy API the interfaces point straight at the members, so
        // there is nothing to do.
        void publish_states()
        {
#ifdef BOTA_HW_NEW_API
            // Look the handles up once, so read() does no string building or map lookups.
            if (state_handles_.empty())
            {
                const std::string prefix = get_sensor_name() + "/";
                for (const auto &entry : state_table())
                {
                    state_handles_.emplace_back(get_state_interface_handle(prefix + entry.first), entry.second);
                }
            }
            for (const auto &handle : state_handles_)
            {
                std::ignore = set_state(handle.first, *handle.second, true);
            }
#endif
        }

#ifdef BOTA_HW_NEW_API
        std::vector<std::pair<hardware_interface::StateInterface::SharedPtr, const double *>> state_handles_;
#endif

        std::string get_sensor_name() const
        {
            if (info_.name.empty())
            {
                RCLCPP_WARN(rclcpp::get_logger("BotaFTSensor"),
                            "Sensor name not found; defaulting to 'bota_ft_sensor'");
                return std::string("bota_ft_sensor");
            }
            return info_.name;
        }

        // Variable to hold the hardware interface active state
        double hardware_interface_active_{0.0};

        // Variables to hold the frame values
        double status_{0.0}; // summary of all the status bits
        double status_throttled_{0.0};
        double status_overrange_{0.0};
        double status_invalid_{0.0};
        double status_raw_{0.0};
        std::array<double, 3> force_data_ = {0.0, 0.0, 0.0};
        std::array<double, 3> torque_data_ = {0.0, 0.0, 0.0};
        std::array<double, 3> lin_acc_data_ = {0.0, 0.0, 0.0};
        std::array<double, 3> ang_vel_data_ = {0.0, 0.0, 0.0};
        double temperature_data_ = 0.0;
        double timestamp_data_ = 0.0;

        std::unique_ptr<bota::BotaDriver> driver_;
        bota::BotaFrame bota_frame_{bota::DataStatus{}, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}, 0, 0.0f, {0.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.0f}};

        bool tare_on_activation_{false};
    };

} // namespace bota_driver

// Register as a plugin
PLUGINLIB_EXPORT_CLASS(bota_driver::BotaFTSensor, hardware_interface::SensorInterface)