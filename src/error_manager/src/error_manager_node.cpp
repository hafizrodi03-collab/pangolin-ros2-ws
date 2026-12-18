#include <rclcpp/rclcpp.hpp>
#include <mutex>
#include <std_msgs/msg/bool.hpp>

#include <map>
#include <string>

class ROS_NODE : public rclcpp::Node
{
        struct variable
        {
                rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr subscriber;
                rclcpp::Time time;
                bool init;
                std_msgs::msg::Bool msg;
                std::string whatComm;
        };

        public:
                ROS_NODE();
                ~ROS_NODE();
                int begin();
                void processCallback();
                void readyCallback(const std_msgs::msg::Bool::SharedPtr _msg, std::string _topic);

        private:
                std::recursive_mutex variableMutex;

                rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enablePublisher;
                rclcpp::TimerBase::SharedPtr processTimer;

                std_msgs::msg::Bool enableMsg;

                std::map<std::string, variable> vars;
                double timeout_;
};

ROS_NODE::ROS_NODE() : Node("error_manager")
{
        this->declare_parameter<double>("timeout", 1.0);
        this->declare_parameter<std::vector<std::string>>("source_list", {});
}

ROS_NODE::~ROS_NODE() {}

int ROS_NODE::begin()
{
        timeout_ = this->get_parameter("timeout").as_double();

        std::vector<std::string> sourceList =
                this->get_parameter("source_list").as_string_array();

        for (const auto& _topic : sourceList)
        {
                vars[_topic] = variable();
        }

        for (auto& _var : vars)
        {
                std::string _topic = _var.first;
                vars[_topic].time = this->now();
                vars[_topic].init = true;
                vars[_topic].msg.data = false;
                vars[_topic].whatComm = "";
        }

        enablePublisher = this->create_publisher<std_msgs::msg::Bool>("enable", 1);

        for (auto& _var : vars)
        {
                std::string _topic = _var.first;
                vars[_topic].subscriber = this->create_subscription<std_msgs::msg::Bool>(
                        _topic, 1,
                        [this, _topic](const std_msgs::msg::Bool::SharedPtr msg) {
                                readyCallback(msg, _topic);
                        });
        }

        processTimer = this->create_wall_timer(
                std::chrono::milliseconds(50),
                std::bind(&ROS_NODE::processCallback, this));

        RCLCPP_INFO(this->get_logger(), "%s running.", this->get_name());

        return 0;
}

void ROS_NODE::readyCallback(const std_msgs::msg::Bool::SharedPtr _msg, std::string _topic)
{
        std::lock_guard<std::recursive_mutex> _lock(variableMutex);

        vars[_topic].time = this->now();
        vars[_topic].msg = *_msg;

        if (vars[_topic].init)
        {
                vars[_topic].init = false;
                std::string _whatCommTemp = "receive";
                if (vars[_topic].whatComm != _whatCommTemp)
                {
                        vars[_topic].whatComm = _whatCommTemp;
                        RCLCPP_INFO(this->get_logger(), "%s %s", _topic.c_str(), vars[_topic].whatComm.c_str());
                }
        }
}

void ROS_NODE::processCallback()
{
        std::lock_guard<std::recursive_mutex> _lock(variableMutex);

        enableMsg.data = true;

        for (auto& _var : vars)
        {
                std::string _topic = _var.first;

                if (timeout_ > 0)
                {
                        double elapsed = (this->now() - vars[_topic].time).seconds();
                        if (elapsed >= timeout_)
                        {
                                if (!vars[_topic].init)
                                {
                                        vars[_topic].init = true;
                                        std::string _whatCommTemp = "timeout";
                                        if (vars[_topic].whatComm != _whatCommTemp)
                                        {
                                                vars[_topic].whatComm = _whatCommTemp;
                                                RCLCPP_WARN(this->get_logger(), "%s %s", _topic.c_str(), vars[_topic].whatComm.c_str());
                                        }
                                }
                        }
                }
                else
                {
                        vars[_topic].init = false;
                        vars[_topic].time = this->now();
                }

                if (vars[_topic].init || !vars[_topic].msg.data)
                {
                        enableMsg.data = false;
                }
        }
        enablePublisher->publish(enableMsg);
}

int main(int argc, char** argv)
{
        rclcpp::init(argc, argv);
        auto node = std::make_shared<ROS_NODE>();
        node->begin();
        rclcpp::spin(node);
        rclcpp::shutdown();
        return 0;
}
