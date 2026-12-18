#include <rclcpp/rclcpp.hpp>

#include <mutex>
#include <std_msgs/msg/bool.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

class rosNodeClass : public rclcpp::Node
{
public:
        rosNodeClass() : Node("safetySensor")
        {
                this->declare_parameter<double>("imuThreshold", 0.01);
                this->declare_parameter<double>("imuTimeout",   1.0);
                this->declare_parameter<double>("odomThreshold", 0.001);
                this->declare_parameter<double>("odomTimeout",   1.0);

                imu.threshold = this->get_parameter("imuThreshold").as_double();
                imu.timeout   = this->get_parameter("imuTimeout").as_double();
                odom.threshold = this->get_parameter("odomThreshold").as_double();
                odom.timeout   = this->get_parameter("odomTimeout").as_double();

                imu.errorPublisher  = this->create_publisher<std_msgs::msg::Bool>("imuError", 1);
                imu.outputPublisher = this->create_publisher<sensor_msgs::msg::Imu>("imuOutput", 1);
                imu.inputSubscriber = this->create_subscription<sensor_msgs::msg::Imu>(
                        "imuInput", 1,
                        std::bind(&rosNodeClass::imuCallback, this, std::placeholders::_1));
                imu.errorMsg.data = true;
                imu.init = false;

                odom.errorPublisher  = this->create_publisher<std_msgs::msg::Bool>("odomError", 1);
                odom.outputPublisher = this->create_publisher<nav_msgs::msg::Odometry>("odomOutput", 1);
                odom.inputSubscriber = this->create_subscription<nav_msgs::msg::Odometry>(
                        "odomInput", 1,
                        std::bind(&rosNodeClass::odomCallback, this, std::placeholders::_1));
                odom.errorMsg.data = true;
                odom.init = false;

                errorPublisher = this->create_publisher<std_msgs::msg::Bool>("error", 1);

                timeoutCheckerTimer = this->create_wall_timer(
                        std::chrono::milliseconds(20),
                        std::bind(&rosNodeClass::timeoutCheckerCallback, this));

                bias.orientation = tf2::toMsg(tf2::Quaternion(0,0,0,1));
        }

private:
        void imuCallback(const sensor_msgs::msg::Imu::SharedPtr _msg)
        {
                std::lock_guard<std::recursive_mutex> _lock(recursiveMutex);

                imu.time = this->now();
                imu.errorMsg.data = false;
                imu.msg = *_msg;

                if (!imu.init) {
                        imuTrack[1] = *_msg;
                        imuTrack[0] = *_msg;
                        bias = sensor_msgs::msg::Imu();
                        bias.orientation = tf2::toMsg(tf2::Quaternion(0,0,0,1));
                }

                if (std::abs(odom.msg.twist.twist.linear.x)  <= odom.threshold &&
                    std::abs(odom.msg.twist.twist.linear.y)  <= odom.threshold &&
                    std::abs(odom.msg.twist.twist.linear.z)  <= odom.threshold &&
                    std::abs(odom.msg.twist.twist.angular.x) <= odom.threshold &&
                    std::abs(odom.msg.twist.twist.angular.y) <= odom.threshold &&
                    std::abs(odom.msg.twist.twist.angular.z) <= odom.threshold &&
                    std::abs(imu.msg.angular_velocity.x) <= imu.threshold &&
                    std::abs(imu.msg.angular_velocity.y) <= imu.threshold &&
                    std::abs(imu.msg.angular_velocity.z) <= imu.threshold)
                {
                        imuTrack[0] = *_msg;
                        tf2::Quaternion qImuTrack0, qImuTrack1, qBias;
                        tf2::fromMsg(imuTrack[1].orientation, qImuTrack1);
                        tf2::fromMsg(imuTrack[0].orientation, qImuTrack0);
                        qBias = qImuTrack1.inverse() * qImuTrack0;
                        bias.orientation = tf2::toMsg(qBias);
                } else {
                        imuTrack[1] = *_msg;
                }

                tf2::Quaternion qImu, qBias;
                tf2::fromMsg(imu.msg.orientation, qImu);
                tf2::fromMsg(bias.orientation, qBias);
                qImu = qBias.inverse() * qImu;
                imu.msg.orientation = tf2::toMsg(qImu);

                imu.outputPublisher->publish(imu.msg);
                imu.init = true;
        }

        void odomCallback(const nav_msgs::msg::Odometry::SharedPtr _msg)
        {
                std::lock_guard<std::recursive_mutex> _lock(recursiveMutex);

                odom.time = this->now();
                odom.errorMsg.data = false;
                odom.msg = *_msg;
                odom.outputPublisher->publish(odom.msg);
                odom.init = true;
        }

        void timeoutCheckerCallback()
        {
                std::lock_guard<std::recursive_mutex> _lock(recursiveMutex);

                errorMsg.data = false;
                auto now = this->now();

                if (imu.init) {
                        if (imu.timeout > 0) {
                                if (!imu.errorMsg.data) {
                                        if ((now - imu.time).seconds() > imu.timeout) {
                                                imu.errorMsg.data = true;
                                                RCLCPP_WARN(this->get_logger(), "imu timeout");
                                        }
                                }
                        } else {
                                imu.time = now;
                                imu.errorMsg.data = false;
                        }
                        if (imu.errorMsg.data) {
                                imu.msg.angular_velocity.x = 0.0;
                                imu.msg.angular_velocity.y = 0.0;
                                imu.msg.angular_velocity.z = 0.0;
                                imu.outputPublisher->publish(imu.msg);
                                errorMsg.data = true;
                        }
                        imu.errorPublisher->publish(imu.errorMsg);
                }

                if (odom.init) {
                        if (odom.timeout > 0) {
                                if (!odom.errorMsg.data) {
                                        if ((now - odom.time).seconds() > odom.timeout) {
                                                odom.errorMsg.data = true;
                                                RCLCPP_WARN(this->get_logger(), "odom timeout");
                                        }
                                }
                        } else {
                                odom.time = now;
                                odom.errorMsg.data = false;
                        }
                        if (odom.errorMsg.data) {
                                odom.msg.twist.twist.linear.x  = 0.0;
                                odom.msg.twist.twist.linear.y  = 0.0;
                                odom.msg.twist.twist.linear.z  = 0.0;
                                odom.msg.twist.twist.angular.x = 0.0;
                                odom.msg.twist.twist.angular.y = 0.0;
                                odom.msg.twist.twist.angular.z = 0.0;
                                odom.outputPublisher->publish(odom.msg);
                                errorMsg.data = true;
                        }
                        odom.errorPublisher->publish(odom.errorMsg);
                }

                errorPublisher->publish(errorMsg);
        }

        std::recursive_mutex recursiveMutex;

        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr errorPublisher;
        std_msgs::msg::Bool errorMsg;
        rclcpp::TimerBase::SharedPtr timeoutCheckerTimer;

        template <typename T>
        struct dataStruct {
                rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr errorPublisher;
                typename rclcpp::Publisher<T>::SharedPtr outputPublisher;
                typename rclcpp::Subscription<T>::SharedPtr inputSubscriber;
                std_msgs::msg::Bool errorMsg;
                rclcpp::Time time;
                bool init;
                double threshold;
                double timeout;
                T msg;
        };

        dataStruct<sensor_msgs::msg::Imu> imu;
        dataStruct<nav_msgs::msg::Odometry> odom;
        sensor_msgs::msg::Imu imuTrack[2], bias;
};

int main(int argc, char** argv)
{
        rclcpp::init(argc, argv);
        rclcpp::spin(std::make_shared<rosNodeClass>());
        rclcpp::shutdown();
        return 0;
}
