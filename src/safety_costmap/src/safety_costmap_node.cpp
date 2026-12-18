#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/bool.hpp>
#include <pcl/common/io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_ros/transforms.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/surface/convex_hull.h>
#include <pcl/filters/crop_hull.h>
#include <pcl/filters/voxel_grid.h>

class PointCloudProcessor : public rclcpp::Node
{
public:
        PointCloudProcessor() : Node("pointcloud_processor"),
                tfBuffer_(this->get_clock()),
                tfListener_(tfBuffer_),
                vertices_(new pcl::PointCloud<pcl::PointXYZ>())
        {
                this->declare_parameter<int>("cloud_num", 1);
                this->declare_parameter<double>("voxel", 0.05);
                this->declare_parameter<std::string>("base_frame", "base_link");
                this->declare_parameter<std::vector<double>>("vertices", {});

                cloud_num_param = this->get_parameter("cloud_num").as_int();
                voxel_param = this->get_parameter("voxel").as_double();
                base_frame_param = this->get_parameter("base_frame").as_string();

                pub_cloud_vertice_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("vertice", 1);
                pub_cloud_obstacle_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("cloud_obstacle", 1);
                pub_cloud_exist_ = this->create_publisher<std_msgs::msg::Bool>("cloud_exist", 1);
                pub_cmd_vel_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);

                sub_cmd_vel_in_ = this->create_subscription<geometry_msgs::msg::Twist>(
                        "cmd_vel_in", 1,
                        std::bind(&PointCloudProcessor::cmdVelInCallback, this, std::placeholders::_1));

                sub_enable_ = this->create_subscription<std_msgs::msg::Bool>(
                        "enable", 1,
                        std::bind(&PointCloudProcessor::enableCallback, this, std::placeholders::_1));

                cloud_sub_.resize(cloud_num_param);
                cloud_buffer_.resize(cloud_num_param);
                cloud_status_.resize(cloud_num_param, false);

                for (int _i = 0; _i < cloud_num_param; ++_i)
                {
                        cloud_buffer_[_i] = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
                        cloud_sub_[_i] = this->create_subscription<sensor_msgs::msg::PointCloud2>(
                                "cloud" + std::to_string(_i), 1,
                                [this, _i](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                                        cloudInCallback(msg, _i);
                                });
                        cloud_status_[_i] = false;
                }

                cloud_concatenate_ = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
                enableMsg.data = true;
        }

        bool detectPointsInOctant(const pcl::PointCloud<pcl::PointXYZ>::Ptr& cloud, int octant)
        {
                for (const auto& point : cloud->points) {
                        switch (octant) {
                                case 1: if (point.x > 0 && point.y > 0 && point.z > 0) return true; break;
                                case 2: if (point.x < 0 && point.y > 0 && point.z > 0) return true; break;
                                case 3: if (point.x < 0 && point.y < 0 && point.z > 0) return true; break;
                                case 4: if (point.x > 0 && point.y < 0 && point.z > 0) return true; break;
                                case 5: if (point.x > 0 && point.y > 0 && point.z < 0) return true; break;
                                case 6: if (point.x < 0 && point.y > 0 && point.z < 0) return true; break;
                                case 7: if (point.x < 0 && point.y < 0 && point.z < 0) return true; break;
                                case 8: if (point.x > 0 && point.y < 0 && point.z < 0) return true; break;
                        }
                }
                return false;
        }

        void enableCallback(const std_msgs::msg::Bool::SharedPtr msg_)
        {
                enableMsg = *msg_;
        }

        void cloudInCallback(const sensor_msgs::msg::PointCloud2::SharedPtr cloud_msg, const int num)
        {
                if (!tfBuffer_.canTransform(base_frame_param, cloud_msg->header.frame_id,
                        tf2::TimePointZero)) {
                        RCLCPP_WARN(this->get_logger(), "Waiting for transform...");
                        return;
                }

                pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_temp(new pcl::PointCloud<pcl::PointXYZ>);
                pcl::fromROSMsg(*cloud_msg, *cloud_temp);

                pcl::VoxelGrid<pcl::PointXYZ> sor;
                sor.setInputCloud(cloud_temp);
                sor.setLeafSize(
                        static_cast<float>(voxel_param),
                        static_cast<float>(voxel_param),
                        static_cast<float>(voxel_param));
                sor.filter(*cloud_temp);

                try {
                        sensor_msgs::msg::PointCloud2 cloud_ros, cloud_transformed;
                        pcl::toROSMsg(*cloud_temp, cloud_ros);
                        cloud_ros.header = cloud_msg->header;
                        auto transform = tfBuffer_.lookupTransform(
                                base_frame_param, cloud_msg->header.frame_id, tf2::TimePointZero);
                        tf2::doTransform(cloud_ros, cloud_transformed, transform);
                        pcl::fromROSMsg(cloud_transformed, *cloud_buffer_[num]);
                } catch (tf2::TransformException& ex) {
                        RCLCPP_WARN(this->get_logger(), "Transform failed: %s", ex.what());
                        return;
                }

                cloud_status_[num] = true;

                for (int _i = 0; _i < cloud_num_param; ++_i)
                        if (!cloud_status_[_i]) return;

                for (int _i = 0; _i < cloud_num_param; ++_i) {
                        *cloud_concatenate_ += *cloud_buffer_[_i];
                        cloud_status_[_i] = false;
                }

                if (vertices_ && vertices_->size() >= 4) {
                        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_hull(new pcl::PointCloud<pcl::PointXYZ>);
                        std::vector<pcl::Vertices> hullPolygons;
                        pcl::ConvexHull<pcl::PointXYZ> hull;
                        hull.setInputCloud(vertices_);
                        hull.reconstruct(*cloud_hull, hullPolygons);
                        pcl::CropHull<pcl::PointXYZ> cropHull;
                        cropHull.setHullIndices(hullPolygons);
                        cropHull.setHullCloud(cloud_hull);
                        cropHull.setInputCloud(cloud_concatenate_);
                        cropHull.setCropOutside(true);
                        cropHull.filter(*cloud_concatenate_);
                }

                sensor_msgs::msg::PointCloud2 output;
                pcl::toROSMsg(*cloud_concatenate_, output);
                output.header.frame_id = base_frame_param;
                output.header.stamp = this->now();

                std_msgs::msg::Bool points_exist_msg;
                points_exist_msg.data = !cloud_concatenate_->points.empty();

                for (int i = 0; i < 8; i++)
                        octant_detect_[i] = detectPointsInOctant(cloud_concatenate_, i + 1);

                sensor_msgs::msg::PointCloud2 output_vertice;
                pcl::toROSMsg(*vertices_, output_vertice);
                output_vertice.header.frame_id = base_frame_param;
                output_vertice.header.stamp = this->now();

                pub_cloud_exist_->publish(points_exist_msg);
                pub_cloud_obstacle_->publish(output);
                pub_cloud_vertice_->publish(output_vertice);

                cloud_concatenate_->clear();
        }

        void cmdVelInCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
        {
                geometry_msgs::msg::Twist msg_ = *msg;

                if (octant_detect_[0] || octant_detect_[3] || octant_detect_[4] || octant_detect_[7])
                        msg_.linear.x = std::min(msg_.linear.x, 0.0);
                if (octant_detect_[1] || octant_detect_[2] || octant_detect_[5] || octant_detect_[6])
                        msg_.linear.x = std::max(msg_.linear.x, 0.0);
                if (octant_detect_[0] || octant_detect_[1] || octant_detect_[4] || octant_detect_[5])
                        msg_.linear.y = std::min(msg_.linear.y, 0.0);
                if (octant_detect_[2] || octant_detect_[3] || octant_detect_[6] || octant_detect_[7])
                        msg_.linear.y = std::max(msg_.linear.y, 0.0);
                if (octant_detect_[0] || octant_detect_[1] || octant_detect_[2] || octant_detect_[3])
                        msg_.linear.z = std::min(msg_.linear.z, 0.0);
                if (octant_detect_[4] || octant_detect_[5] || octant_detect_[6] || octant_detect_[7])
                        msg_.linear.z = std::max(msg_.linear.z, 0.0);

                if (enableMsg.data)
                        pub_cmd_vel_->publish(msg_);
                else
                        pub_cmd_vel_->publish(*msg);
        }

private:
        tf2_ros::Buffer tfBuffer_;
        tf2_ros::TransformListener tfListener_;

        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_static_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_obstacle_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_vertice_;
        rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr pub_cloud_exist_;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr pub_cmd_vel_;

        std::vector<rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr> cloud_sub_;
        rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_cmd_vel_in_;
        rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr sub_enable_;

        pcl::PointCloud<pcl::PointXYZ>::Ptr vertices_;
        bool octant_detect_[8] = {false,false,false,false,false,false,false,false};

        double voxel_param;
        std::string base_frame_param;
        int cloud_num_param;

        std::vector<bool> cloud_status_;
        std::vector<pcl::PointCloud<pcl::PointXYZ>::Ptr> cloud_buffer_;
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_concatenate_;

        std_msgs::msg::Bool enableMsg;
};

int main(int argc, char** argv)
{
        rclcpp::init(argc, argv);
        rclcpp::spin(std::make_shared<PointCloudProcessor>());
        rclcpp::shutdown();
        return 0;
}
