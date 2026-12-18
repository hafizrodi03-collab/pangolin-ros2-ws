#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>

class rosNodeClass : public rclcpp::Node
{
public:
        rosNodeClass() : Node("safetyHardware")
        {
                this->declare_parameter<int>("deviceNum", 0);
                this->declare_parameter<int>("boolDevice", 0);
                this->declare_parameter<int>("floatDevice", 0);
                this->declare_parameter<int>("doubleDevice", 0);
                this->declare_parameter<int>("imuDevice", 0);
                this->declare_parameter<int>("scanDevice", 0);
                this->declare_parameter<int>("cloudDevice", 0);
                this->declare_parameter<int>("odomDevice", 0);

                deviceNum    = this->get_parameter("deviceNum").as_int();
                boolDevice   = this->get_parameter("boolDevice").as_int();
                float32Device = this->get_parameter("floatDevice").as_int();
                float64Device = this->get_parameter("doubleDevice").as_int();
                imuDevice    = this->get_parameter("imuDevice").as_int();
                scanDevice   = this->get_parameter("scanDevice").as_int();
                cloudDevice  = this->get_parameter("cloudDevice").as_int();
                odomDevice   = this->get_parameter("odomDevice").as_int();

                auto setupDevices = [&](auto& subs, auto& times, auto& status,
                        auto& timeouts, int num, const std::string& prefix,
                        auto callback_fn)
                {
                        subs.resize(num);
                        times.resize(num, this->now());
                        status.resize(num, true);
                        timeouts.resize(num, 1.0);
                        for (int i = 0; i < num; ++i) {
                                this->declare_parameter<double>(prefix + "Timeout" + std::to_string(i), 1.0);
                                timeouts[i] = this->get_parameter(prefix + "Timeout" + std::to_string(i)).as_double();
                                subs[i] = callback_fn(i);
                        }
                };

                deviceStatusPublishers.resize(deviceNum);
                deviceSubscribers.resize(deviceNum);
                deviceTimes.resize(deviceNum, this->now());
                deviceStatus.resize(deviceNum, true);
                deviceTimeouts.resize(deviceNum, 1.0);
                for (int i = 0; i < deviceNum; ++i) {
                        this->declare_parameter<double>("deviceTimeout" + std::to_string(i), 1.0);
                        deviceTimeouts[i] = this->get_parameter("deviceTimeout" + std::to_string(i)).as_double();
                        deviceStatusPublishers[i] = this->create_publisher<std_msgs::msg::Bool>("error" + std::to_string(i), 1);
                        deviceSubscribers[i] = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                                "device" + std::to_string(i), 1,
                                [this, i](const sensor_msgs::msg::PointCloud2::SharedPtr) {
                                        deviceTimes[i] = this->now();
                                        deviceStatus[i] = false;
                                });
                }

                imuSubscribers.resize(imuDevice);
                imuTimes.resize(imuDevice, this->now());
                imuStatus.resize(imuDevice, true);
                imuTimeouts.resize(imuDevice, 1.0);
                for (int i = 0; i < imuDevice; ++i) {
                        this->declare_parameter<double>("imuTimeout" + std::to_string(i), 1.0);
                        imuTimeouts[i] = this->get_parameter("imuTimeout" + std::to_string(i)).as_double();
                        imuSubscribers[i] = this->create_subscription<sensor_msgs::msg::Imu>(
                                "imu" + std::to_string(i), 1,
                                [this, i](const sensor_msgs::msg::Imu::SharedPtr) {
                                        imuTimes[i] = this->now();
                                        imuStatus[i] = false;
                                });
                }

                cloudSubscribers.resize(cloudDevice);
                cloudTimes.resize(cloudDevice, this->now());
                cloudStatus.resize(cloudDevice, true);
                cloudTimeouts.resize(cloudDevice, 1.0);
                for (int i = 0; i < cloudDevice; ++i) {
                        this->declare_parameter<double>("cloudTimeout" + std::to_string(i), 1.0);
                        cloudTimeouts[i] = this->get_parameter("cloudTimeout" + std::to_string(i)).as_double();
                        cloudSubscribers[i] = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                                "cloud" + std::to_string(i), 1,
                                [this, i](const sensor_msgs::msg::PointCloud2::SharedPtr) {
                                        cloudTimes[i] = this->now();
                                        cloudStatus[i] = false;
                                });
                }

                odomSubscribers.resize(odomDevice);
                odomTimes.resize(odomDevice, this->now());
                odomStatus.resize(odomDevice, true);
                odomTimeouts.resize(odomDevice, 1.0);
                for (int i = 0; i < odomDevice; ++i) {
                        this->declare_parameter<double>("odomTimeout" + std::to_string(i), 1.0);
                        odomTimeouts[i] = this->get_parameter("odomTimeout" + std::to_string(i)).as_double();
                        odomSubscribers[i] = this->create_subscription<nav_msgs::msg::Odometry>(
                                "odom" + std::to_string(i), 1,
                                [this, i](const nav_msgs::msg::Odometry::SharedPtr) {
                                        odomTimes[i] = this->now();
                                        odomStatus[i] = false;
                                });
                }

                errorPublisher = this->create_publisher<std_msgs::msg::Bool>("error", 1);

                timeoutCheckerTimer = this->create_wall_timer(
                        std::chrono::milliseconds(20),
                        std::bind(&rosNodeClass::timeoutCheckerCallback, this));
        }

private:
        void timeoutCheckerCallback()
        {
                errorMsg.data = false;
                auto now = this->now();

                auto checkTimeout = [&](auto& status, auto& times, auto& timeouts,
                        int num, const std::string& label) {
                        for (int i = 0; i < num; ++i) {
                                if (timeouts[i] > 0) {
                                        if (!status[i]) {
                                                if ((now - times[i]).seconds() > timeouts[i]) {
                                                        status[i] = true;
                                                        RCLCPP_WARN(this->get_logger(), "%s%d timeout", label.c_str(), i);
                                                }
                                        }
                                } else {
                                        times[i] = now;
                                        status[i] = false;
                                }
                                if (status[i]) errorMsg.data = true;
                        }
                };

                for (int i = 0; i < deviceNum; ++i) {
                        if (deviceTimeouts[i] > 0) {
                                if (!deviceStatus[i]) {
                                        if ((now - deviceTimes[i]).seconds() > deviceTimeouts[i]) {
                                                deviceStatus[i] = true;
                                                RCLCPP_WARN(this->get_logger(), "device%d timeout", i);
                                        }
                                }
                        } else {
                                deviceTimes[i] = now;
                                deviceStatus[i] = false;
                        }
                        if (deviceStatus[i]) errorMsg.data = true;
                        std_msgs::msg::Bool msg;
                        msg.data = deviceStatus[i];
                        deviceStatusPublishers[i]->publish(msg);
                }

                checkTimeout(imuStatus,   imuTimes,   imuTimeouts,   imuDevice,   "imu");
                checkTimeout(cloudStatus, cloudTimes, cloudTimeouts, cloudDevice, "cloud");
                checkTimeout(odomStatus,  odomTimes,  odomTimeouts,  odomDevice,  "odom");

                errorPublisher->publish(errorMsg);
        }

        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr errorPublisher;
        std_msgs::msg::Bool errorMsg;
        rclcpp::TimerBase::SharedPtr timeoutCheckerTimer;

        int deviceNum, boolDevice, float32Device, float64Device;
        int imuDevice, scanDevice, cloudDevice, odomDevice;

        std::vector<rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr> deviceStatusPublishers;
        std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> deviceSubscribers;
        std::vector<rclcpp::Time> deviceTimes;
        std::vector<bool> deviceStatus;
        std::vector<double> deviceTimeouts;

        std::vector<rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr> imuSubscribers;
        std::vector<rclcpp::Time> imuTimes;
        std::vector<bool> imuStatus;
        std::vector<double> imuTimeouts;

        std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> cloudSubscribers;
        std::vector<rclcpp::Time> cloudTimes;
        std::vector<bool> cloudStatus;
        std::vector<double> cloudTimeouts;

        std::vector<rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr> odomSubscribers;
        std::vector<rclcpp::Time> odomTimes;
        std::vector<bool> odomStatus;
        std::vector<double> odomTimeouts;
};

int main(int argc, char** argv)
{
        rclcpp::init(argc, argv);
        rclcpp::spin(std::make_shared<rosNodeClass>());
        rclcpp::shutdown();
        return 0;
}
