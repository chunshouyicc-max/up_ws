#include <mutex>
#include <vector>
#include <queue>
#include <memory>
#include <iostream>
#include <chrono>
// #include <filesystem>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <livox_ros_driver2/msg/custom_msg.hpp>

#include "utils.h"
#include "map_builder/commons.h"
#include "map_builder/map_builder.h"

#include <pcl_conversions/pcl_conversions.h>
#include "tf2_ros/transform_broadcaster.h"
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;
struct NodeConfig
{
    std::string imu_topic = "/livox/imu";
    std::string lidar_topic = "/livox/lidar";
    std::string body_frame = "body";
    std::string world_frame = "lidar";
    bool print_time_cost = false;
    double imu_acc_scale = 9.81;
};
struct LidarFrame
{
    double stamp;
    CloudType::Ptr mapping;
    CloudType::Ptr height;
    CloudType::Ptr navigation;
};
struct StateData
{
    bool lidar_pushed = false;
    std::mutex imu_mutex;
    std::mutex lidar_mutex;
    double last_lidar_time = -1.0;
    double last_imu_time = -1.0;
    std::deque<IMUData> imu_buffer;
    std::deque<LidarFrame> lidar_buffer;
    nav_msgs::msg::Path path;
};

class LIONode : public rclcpp::Node
{
public:
    LIONode() : Node("lio_node")
    {
        RCLCPP_INFO(this->get_logger(), "LIO Node Started");
        loadParameters();

        m_imu_sub = this->create_subscription<sensor_msgs::msg::Imu>(m_node_config.imu_topic, 10, std::bind(&LIONode::imuCB, this, std::placeholders::_1));
        m_lidar_sub = this->create_subscription<livox_ros_driver2::msg::CustomMsg>(m_node_config.lidar_topic, 10, std::bind(&LIONode::lidarCB, this, std::placeholders::_1));

        m_navigation_pub = create_publisher<sensor_msgs::msg::PointCloud2>("navigation_cloud", 2);
        m_body_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("body_cloud", 10000);
        m_world_cloud_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>("world_cloud", 10000);
        m_path_pub = this->create_publisher<nav_msgs::msg::Path>("lio_path", 10000);
        m_odom_pub = this->create_publisher<nav_msgs::msg::Odometry>("lio_odom", 10000);
        quality_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("quality", 5);
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);

        m_state_data.path.poses.clear();
        m_state_data.path.header.frame_id = m_node_config.world_frame;

        m_kf = std::make_shared<IESKF>();
        m_kf->setMaxIter(m_builder_config.ieskf_max_iter);
        m_builder = std::make_shared<MapBuilder>(m_builder_config, m_kf);
        // Independent 20 cm scan/map voxels and stride 3 for the vertical estimate.
        if (m_height_enabled)
        {
            Config height_config = m_builder_config;
            height_config.scan_resolution = height_config.map_resolution = 0.20;
            m_height_kf = std::make_shared<IESKF>();
            m_height_kf->setMaxIter(height_config.ieskf_max_iter);
            m_height_builder = std::make_shared<MapBuilder>(height_config, m_height_kf);
        }
        m_on_input = declare_parameter<bool>("process_on_input", false);
        if (!m_on_input)
            m_timer = this->create_wall_timer(20ms, std::bind(&LIONode::timerCB, this));
    }

    void loadParameters()
    {
        this->declare_parameter("config_path", "");
        std::string config_path;
        this->get_parameter<std::string>("config_path", config_path);

        YAML::Node config = YAML::LoadFile(config_path);
        if (!config)
        {
            RCLCPP_WARN(this->get_logger(), "FAIL TO LOAD YAML FILE!");
            return;
        }

        RCLCPP_INFO(this->get_logger(), "LOAD FROM YAML CONFIG PATH: %s", config_path.c_str());

        m_node_config.imu_acc_scale = config["imu_acc_scale"].as<double>(9.81);
        m_node_config.imu_topic = config["imu_topic"].as<std::string>();
        m_node_config.lidar_topic = config["lidar_topic"].as<std::string>();
        m_node_config.body_frame = config["body_frame"].as<std::string>();
        m_node_config.world_frame = config["world_frame"].as<std::string>();
        m_node_config.print_time_cost = config["print_time_cost"].as<bool>();

        m_builder_config.lidar_filter_num = config["lidar_filter_num"].as<int>();
        m_builder_config.lidar_min_range = config["lidar_min_range"].as<double>();
        m_builder_config.lidar_max_range = config["lidar_max_range"].as<double>();
        m_builder_config.scan_resolution = config["scan_resolution"].as<double>();
        m_builder_config.map_resolution = config["map_resolution"].as<double>();
        m_builder_config.cube_len = config["cube_len"].as<double>();
        m_builder_config.det_range = config["det_range"].as<double>();
        m_builder_config.move_thresh = config["move_thresh"].as<double>();
        m_builder_config.na = config["na"].as<double>();
        m_builder_config.ng = config["ng"].as<double>();
        m_builder_config.nba = config["nba"].as<double>();
        m_builder_config.nbg = config["nbg"].as<double>();

        m_builder_config.initial_map_duration = config["initial_map_duration"].as<double>(0.0);
        if (!(m_builder_config.initial_map_duration >= 0 && m_builder_config.initial_map_duration <= 0.2))
            throw std::invalid_argument("initial_map_duration must be between 0 and 0.2 seconds");
        m_builder_config.imu_init_num = config["imu_init_num"].as<int>();
        m_builder_config.near_search_num = config["near_search_num"].as<int>();
        m_builder_config.ieskf_max_iter = config["ieskf_max_iter"].as<int>();
        m_builder_config.gravity_align = config["gravity_align"].as<bool>();
        m_builder_config.esti_il = config["esti_il"].as<bool>();
        std::vector<double> t_il_vec = config["t_il"].as<std::vector<double>>();
        std::vector<double> r_il_vec = config["r_il"].as<std::vector<double>>();
        m_builder_config.t_il << t_il_vec[0], t_il_vec[1], t_il_vec[2];
        m_builder_config.r_il << r_il_vec[0], r_il_vec[1], r_il_vec[2], r_il_vec[3], r_il_vec[4], r_il_vec[5], r_il_vec[6], r_il_vec[7], r_il_vec[8];
        m_height_enabled = config["independent_height"].as<bool>(false);
        if (m_height_enabled && (!m_builder_config.gravity_align || m_builder_config.esti_il))
            throw std::runtime_error("Independent height requires gravity alignment and fixed extrinsics");
        m_builder_config.plane_fit_tolerance = config["plane_fit_tolerance"].as<double>(0.10);
        if (!std::isfinite(m_builder_config.plane_fit_tolerance) || m_builder_config.plane_fit_tolerance <= 0)
            throw std::invalid_argument("plane_fit_tolerance must be positive and finite");
        m_builder_config.lidar_cov_inv = config["lidar_cov_inv"].as<double>();
    }

    void imuCB(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        std::unique_lock<std::mutex> lock(m_state_data.imu_mutex);
        double timestamp = Utils::getSec(msg->header);
        if (timestamp < m_state_data.last_imu_time)
        {
            m_clock_fault = true;
            RCLCPP_WARN(this->get_logger(), "IMU Message is out of order");
            std::deque<IMUData>().swap(m_state_data.imu_buffer);
        }
        if (m_state_data.imu_buffer.size() >= 2000)
            m_state_data.imu_buffer.pop_front();
        m_state_data.imu_buffer.emplace_back(V3D(msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z) * m_node_config.imu_acc_scale,
                                             V3D(msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z),
                                             timestamp);
        m_state_data.last_imu_time = timestamp;
        lock.unlock();
        if (m_on_input) timerCB();
    }
    void lidarCB(const livox_ros_driver2::msg::CustomMsg::SharedPtr msg)
    {
        if (msg->point_num != msg->points.size()) return;
        CloudType::Ptr cloud = Utils::livox2PCL(msg, m_builder_config.lidar_filter_num, m_builder_config.lidar_min_range, m_builder_config.lidar_max_range);
        if (cloud->empty())
        {
            m_clock_fault = true;
            return;
        }
        CloudType::Ptr height;
        if (m_height_enabled)
        {
            height = Utils::livox2PCL(msg, 3, m_builder_config.lidar_min_range, m_builder_config.lidar_max_range);
            if (height->empty()) return;
        }
        CloudType::Ptr navigation;
        if (m_navigation_pub->get_subscription_count() > 0)
        {
            // Retain close, low returns independently of the LIO sampling stride.
            navigation = Utils::livox2PCL(msg, 1, 0.10, 5.0);
        }
        std::unique_lock<std::mutex> lock(m_state_data.lidar_mutex);
        double timestamp = Utils::getSec(msg->header);
        if (timestamp < m_state_data.last_lidar_time)
        {
            m_clock_fault = true;
            RCLCPP_WARN(this->get_logger(), "Lidar Message is out of order");
            m_state_data.lidar_pushed = false;
            std::deque<LidarFrame>().swap(m_state_data.lidar_buffer);
        }
        if (m_state_data.lidar_buffer.size() >= 10)
        {
            m_clock_fault = true;
            m_state_data.lidar_buffer.pop_front();
            m_state_data.lidar_pushed = false;
        }
        m_state_data.lidar_buffer.push_back({timestamp, cloud, height, navigation});
        m_state_data.last_lidar_time = timestamp;
        lock.unlock();
        if (m_on_input) timerCB();
    }

    static void trimToScanEnd(const CloudType::Ptr &cloud, float end)
    {
        auto &points = cloud->points;
        points.erase(std::remove_if(points.begin(), points.end(),
            [end](const PointType &p) { return p.curvature > end; }), points.end());
        std::sort(points.begin(), points.end(), [](const PointType &a, const PointType &b)
                  { return a.curvature < b.curvature; });
        cloud->width = points.size();
    }

    bool syncPackage()
    {
        if (m_state_data.imu_buffer.empty() || m_state_data.lidar_buffer.empty())
            return false;
        if (!m_state_data.lidar_pushed)
        {
            const auto &frame = m_state_data.lidar_buffer.front();
            m_package.cloud = frame.mapping;
            m_package.navigation = frame.navigation;
            std::sort(m_package.cloud->points.begin(), m_package.cloud->points.end(), [](PointType &p1, PointType &p2)
                      { return p1.curvature < p2.curvature; });
            m_package.cloud_start_time = frame.stamp;
            m_package.cloud_end_time = m_package.cloud_start_time + m_package.cloud->points.back().curvature / 1000.0;
            // Deskew all streams on the primary scan interval, with the same IMU samples.
            const float end = m_package.cloud->points.back().curvature;
            if (m_height_enabled)
            {
                m_height_cloud = frame.height;
                trimToScanEnd(m_height_cloud, end);
                if (m_height_cloud->empty())
                {
                    m_state_data.lidar_buffer.pop_front();
                    return false;
                }
            }
            if (m_package.navigation)
                trimToScanEnd(m_package.navigation, end);
            m_state_data.lidar_pushed = true;
        }
        if (m_state_data.last_imu_time < m_package.cloud_end_time)
            return false;

        Vec<IMUData>().swap(m_package.imus);
        while (!m_state_data.imu_buffer.empty() && m_state_data.imu_buffer.front().time < m_package.cloud_end_time)
        {
            m_package.imus.emplace_back(m_state_data.imu_buffer.front());
            m_state_data.imu_buffer.pop_front();
        }
        m_state_data.lidar_buffer.pop_front();
        m_state_data.lidar_pushed = false;
        return true;
    }

    void publishCloud(rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub, CloudType::Ptr cloud, std::string frame_id, const double &time)
    {
        if (pub->get_subscription_count() <= 0)
            return;
        sensor_msgs::msg::PointCloud2 cloud_msg;
        pcl::toROSMsg(*cloud, cloud_msg);
        cloud_msg.header.frame_id = frame_id;
        cloud_msg.header.stamp = Utils::getTime(time);
        pub->publish(cloud_msg);
    }

    void publishOdometry(rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub, std::string frame_id, std::string child_frame, const double &time)
    {
        if (odom_pub->get_subscription_count() <= 0)
            return;
        nav_msgs::msg::Odometry odom;
        odom.header.frame_id = frame_id;
        odom.header.stamp = Utils::getTime(time);
        odom.child_frame_id = child_frame;
        odom.pose.pose.position.x = m_kf->x().t_wi.x();
        odom.pose.pose.position.y = m_kf->x().t_wi.y();
        odom.pose.pose.position.z = outputPosition().z();
        Eigen::Quaterniond q(m_kf->x().r_wi);
        odom.pose.pose.orientation.x = q.x();
        odom.pose.pose.orientation.y = q.y();
        odom.pose.pose.orientation.z = q.z();
        odom.pose.pose.orientation.w = q.w();

        V3D velocity = m_kf->x().v;
        if (m_height_enabled) velocity.z() = m_height_kf->x().v.z();
        V3D vel = m_kf->x().r_wi.transpose() * velocity;
        odom.twist.twist.linear.x = vel.x();
        odom.twist.twist.linear.y = vel.y();
        odom.twist.twist.linear.z = vel.z();
        odom_pub->publish(odom);
    }

    void publishPath(rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub, std::string frame_id, const double &time)
    {
        if (path_pub->get_subscription_count() <= 0)
            return;
        geometry_msgs::msg::PoseStamped pose;
        pose.header.frame_id = frame_id;
        pose.header.stamp = Utils::getTime(time);
        pose.pose.position.x = m_kf->x().t_wi.x();
        pose.pose.position.y = m_kf->x().t_wi.y();
        pose.pose.position.z = outputPosition().z();
        Eigen::Quaterniond q(m_kf->x().r_wi);
        pose.pose.orientation.x = q.x();
        pose.pose.orientation.y = q.y();
        pose.pose.orientation.z = q.z();
        pose.pose.orientation.w = q.w();
        m_state_data.path.poses.push_back(pose);
        path_pub->publish(m_state_data.path);
    }

    void broadCastTF(std::shared_ptr<tf2_ros::TransformBroadcaster> broad_caster, std::string frame_id, std::string child_frame, const double &time)
    {
        geometry_msgs::msg::TransformStamped transformStamped;
        transformStamped.header.frame_id = frame_id;
        transformStamped.child_frame_id = child_frame;
        transformStamped.header.stamp = Utils::getTime(time);
        Eigen::Quaterniond q(m_kf->x().r_wi);
        V3D t = outputPosition();
        transformStamped.transform.translation.x = t.x();
        transformStamped.transform.translation.y = t.y();
        transformStamped.transform.translation.z = t.z();
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        broad_caster->sendTransform(transformStamped);
    }

    // Compose only at publication. Never feed one filter's state into the other map.
    V3D outputPosition() const
    {
        V3D position = m_kf->x().t_wi;
        if (m_height_enabled) position.z() = m_height_kf->x().t_wi.z();
        return position;
    }

    void publishQuality(bool valid)
    {
        if (!quality_pub_->get_subscription_count()) return;
        diagnostic_msgs::msg::DiagnosticArray report;
        report.header.frame_id = m_node_config.body_frame;
        report.header.stamp = Utils::getTime(m_package.cloud_end_time);
        const auto add = [&](const std::shared_ptr<MapBuilder> &builder,
                             const std::shared_ptr<IESKF> &filter, const char *name) {
            const auto &q = builder->lidar_processor()->quality();
            using Status = diagnostic_msgs::msg::DiagnosticStatus;
            Status s;
            s.name = name;
            s.hardware_id = m_node_config.body_frame;
            const auto value = [&](const char *key, double v) {
                diagnostic_msgs::msg::KeyValue item;
                item.key = key;
                item.value = std::to_string(v);
                s.values.push_back(item);
            };
            // Normalize the angular and translational blocks separately. A weak
            // direction stays visible even if an IMU prior masks it in the EKF.
            auto h = q.information;
            double weakest = 0;
            Eigen::Matrix<double,6,1> weak = Eigen::Matrix<double,6,1>::Zero();
            const double a = h.topLeftCorner<3,3>().trace();
            const double b = h.bottomRightCorner<3,3>().trace();
            if (a > 0 && b > 0 && h.allFinite())
            {
                h.topLeftCorner<3,3>() /= a;
                h.bottomRightCorner<3,3>() /= b;
                h.bottomLeftCorner<3,3>() /= std::sqrt(a*b);
                h.topRightCorner<3,3>() /= std::sqrt(a*b);
                Eigen::SelfAdjointEigenSolver<Eigen::Matrix<double,6,6>> solver(h);
                if (solver.info() == Eigen::Success)
                {
                    weakest = std::max(0., solver.eigenvalues().minCoeff());
                    weak = solver.eigenvectors().col(0);
                }
            }
            value("points", q.points);
            value("inliers", q.inliers);
            value("min_eigenvalue", weakest);
            value("rms_m", q.rms);
            value("correction_m", q.correction);
            value("correction_rad", q.rotation);
            value("weak_rx", weak(0)); // Rotation in body, translation in odom.
            value("weak_ry", weak(1));
            value("weak_rz", weak(2));
            value("weak_x", weak(3));
            value("weak_y", weak(4));
            value("weak_z", weak(5));
            const auto &x = filter->x();
            value("bg_x", x.bg.x());
            value("bg_y", x.bg.y());
            value("bg_z", x.bg.z());
            value("ba_x", x.ba.x());
            value("ba_y", x.ba.y());
            value("ba_z", x.ba.z());
            value("imu_count", m_package.imus.size());
            value("imu_gap_s", m_imu_gap);
            value("scan_dt_s", m_scan_dt);
            value("gyro_peak_rad_s", m_gyro_peak);
            const auto set = [&](uint8_t level, const char *reason) {
                s.level = level;
                s.message = reason;
            };
            if (builder->status() != BuilderStatus::MAPPING || (valid && !q.points))
                set(Status::WARN, "initializing");
            else if (m_clock_fault || m_imu_gap > .030 || m_package.imus.empty() ||
                     m_scan_dt <= 0 || m_scan_dt > .35)
                set(Status::ERROR, "sensor_clock_or_gap");
            else if (!valid || !h.allFinite() || !x.bg.allFinite() || !x.ba.allFinite() ||
                     !std::isfinite(q.rms) || !std::isfinite(q.correction) || !std::isfinite(q.rotation))
                set(Status::ERROR, "invalid_update");
            else if (q.inliers < 30 || q.inliers < 0.10*q.points)
                set(Status::ERROR, "low_support");
            else if (q.rms > 0.12 || q.correction > 0.10 || q.rotation > 0.0872665)
                set(Status::ERROR, "large_residual_or_correction");
            else if (weakest < 0.001)
                set(Status::WARN, "degenerate_geometry");
            else
                set(Status::OK, "ok");
            report.status.push_back(s);
        };
        add(m_builder, m_kf, "lio");
        if (m_height_enabled) add(m_height_builder, m_height_kf, "height");
        quality_pub_->publish(report);
    }

    void timerCB()
    {
        if (!syncPackage())
            return;
        auto t1 = std::chrono::high_resolution_clock::now();
        m_scan_dt = m_previous_end > 0 ? m_package.cloud_end_time - m_previous_end : 0.;
        m_previous_end = m_package.cloud_end_time;
        m_imu_gap = m_gyro_peak = 0.;
        bool usable = !m_package.imus.empty();
        for (const auto &sample : m_package.imus)
        {
            if (m_previous_imu > 0)
            {
                const double gap = sample.time - m_previous_imu;
                m_imu_gap = std::max(m_imu_gap, gap);
                m_clock_fault |= gap <= 0;
            }
            m_previous_imu = sample.time;
            usable &= sample.acc.allFinite() && sample.gyro.allFinite();
            m_gyro_peak = std::max(m_gyro_peak, sample.gyro.norm());
        }
        // With no new IMU, undistort() would extrapolate the last sample
        // again from its original timestamp. Skip that scan in both filters.
        if (!usable)
        {
            m_clock_fault = true;
            publishQuality(false);
            m_clock_fault = false;
            return;
        }
        m_imu_gap = std::max(m_imu_gap, m_package.cloud_end_time - m_previous_imu);
        bool valid = m_builder->process(m_package);
        if (m_height_enabled)
        {
            SyncPackage height = m_package;
            height.cloud = m_height_cloud;
            height.navigation.reset();
            // Both estimators must consume the packet, even if the primary update failed.
            const bool height_valid = m_height_builder->process(height);
            valid = valid && height_valid && std::isfinite(m_height_kf->x().t_wi.z()) &&
                    std::isfinite(m_height_kf->x().v.z());
        }
        publishQuality(valid);
        m_clock_fault = false;
        if (!valid)
        {
            if (m_builder->status() == BuilderStatus::MAPPING)
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                                     "No valid lidar update; withholding pose and clouds");
            return;
        }
        auto t2 = std::chrono::high_resolution_clock::now();

        if (m_node_config.print_time_cost)
        {
            auto time_used = std::chrono::duration_cast<std::chrono::duration<double>>(t2 - t1).count() * 1000;
            RCLCPP_WARN(this->get_logger(), "Time cost: %.2f ms", time_used);
        }

        broadCastTF(m_tf_broadcaster, m_node_config.world_frame, m_node_config.body_frame, m_package.cloud_end_time);

        publishOdometry(m_odom_pub, m_node_config.world_frame, m_node_config.body_frame, m_package.cloud_end_time);

        CloudType::Ptr body_cloud = m_builder->lidar_processor()->transformCloud(m_package.cloud, m_kf->x().r_il, m_kf->x().t_il);

        publishCloud(m_body_cloud_pub, body_cloud, m_node_config.body_frame, m_package.cloud_end_time);

        if (m_package.navigation && !m_package.navigation->empty())
        {
            auto near = m_builder->lidar_processor()->transformCloud(
                m_package.navigation, m_kf->x().r_il, m_kf->x().t_il);
            publishCloud(m_navigation_pub, near, m_node_config.body_frame, m_package.cloud_end_time);
        }

        CloudType::Ptr world_cloud = m_builder->lidar_processor()->transformCloud(m_package.cloud, m_builder->lidar_processor()->r_wl(), outputPosition() + m_kf->x().r_wi * m_kf->x().t_il);

        publishCloud(m_world_cloud_pub, world_cloud, m_node_config.world_frame, m_package.cloud_end_time);

        publishPath(m_path_pub, m_node_config.world_frame, m_package.cloud_end_time);
    }

private:
    rclcpp::Subscription<livox_ros_driver2::msg::CustomMsg>::SharedPtr m_lidar_sub;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr m_imu_sub;

    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_navigation_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_body_cloud_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_world_cloud_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_path_pub;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr m_odom_pub;

    rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr quality_pub_;
    rclcpp::TimerBase::SharedPtr m_timer;
    StateData m_state_data;
    double m_previous_imu = -1., m_previous_end = -1.;
    double m_scan_dt = 0., m_imu_gap = 0., m_gyro_peak = 0.;
    bool m_clock_fault = false;
    bool m_on_input = false;
    bool m_height_enabled = false;
    CloudType::Ptr m_height_cloud;
    std::shared_ptr<IESKF> m_height_kf;
    std::shared_ptr<MapBuilder> m_height_builder;
    SyncPackage m_package;
    NodeConfig m_node_config;
    Config m_builder_config;
    std::shared_ptr<IESKF> m_kf;
    std::shared_ptr<MapBuilder> m_builder;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<LIONode>());
    rclcpp::shutdown();
    return 0;
}