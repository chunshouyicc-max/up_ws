#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <pcl_conversions/pcl_conversions.h>
#include <visualization_msgs/msg/marker_array.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <queue>
#include <map>
#include <iomanip>
#include <std_msgs/msg/string.hpp>
#include <filesystem>
#include "pgos/commons.h"
#include "pgos/simple_pgo.h"
#include "interface/srv/save_maps.hpp"
#include "interface/srv/waypoint.hpp"
#include <pcl/io/io.h>
#include <fstream>
#include <yaml-cpp/yaml.h>

using namespace std::chrono_literals;

struct NodeConfig
{
    std::string cloud_topic = "/lio/body_cloud";
    std::string odom_topic = "/lio/odom";
    std::string map_frame = "map";
    std::string local_frame = "lidar";
};

struct NodeState
{
    std::mutex message_mutex;
    std::queue<CloudWithPose> cloud_buffer;
    double last_message_time = -1.0;
};

class PGONode : public rclcpp::Node
{
public:
    PGONode() : Node("pgo_node")
    {
        RCLCPP_INFO(this->get_logger(), "PGO node started");
        loadParameters();
        m_on_input = declare_parameter<bool>("process_on_input", false);
        m_pgo_config.loop_z_sigma_deg = declare_parameter<double>("loop_z_sigma_deg", 0.0);
        if (!std::isfinite(m_pgo_config.loop_z_sigma_deg) || m_pgo_config.loop_z_sigma_deg < 0)
            throw std::invalid_argument("Invalid loop rotation sigma");
        auto matrix = declare_parameter<std::vector<double>>("body_from_base", std::vector<double>{});
        if (!matrix.empty())
        {
            if (matrix.size() != 16) throw std::invalid_argument("Expected a 4x4 body_from_base");
            body_from_base_ = Eigen::Map<Eigen::Matrix<double,4,4,Eigen::RowMajor>>(matrix.data());
            waypoint_service_ = create_service<interface::srv::Waypoint>("/pgo/waypoint",
                [this](std::shared_ptr<interface::srv::Waypoint::Request> req,
                       std::shared_ptr<interface::srv::Waypoint::Response> res) {
                    if (req->action == "list" || req->action == "status" || req->action == "geometry") res->success = true;
                    else if (req->action == "delete") res->success = marks_.erase(req->name) == 1;
                    else if (req->action == "record" || req->action == "replace")
                    {
                        timerCB();
                        res->message = sample(req->name, req->action == "replace");
                        res->success = res->message.empty();
                    }
                    if (res->message.empty()) res->message = res->success ? "OK" : "Invalid request or unknown point";
                    snapshot(*res, req->action != "status", req->action == "geometry");
                });
            record_sub_ = create_subscription<std_msgs::msg::String>("/record_point", 10,
                [this](std_msgs::msg::String::SharedPtr msg) { record(msg->data); });
            delete_sub_ = create_subscription<std_msgs::msg::String>("/delete_point", 10,
                [this](std_msgs::msg::String::SharedPtr msg) {
                    RCLCPP_INFO(get_logger(), "Removed %zu pending point(s)", marks_.erase(msg->data));
                });
        }
        m_pgo = std::make_shared<SimplePGO>(m_pgo_config);
        rclcpp::QoS qos = rclcpp::QoS(10);
        m_cloud_sub.subscribe(this, m_node_config.cloud_topic, qos.get_rmw_qos_profile());
        m_odom_sub.subscribe(this, m_node_config.odom_topic, qos.get_rmw_qos_profile());
        m_loop_marker_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>("/pgo/loop_markers", 10000);
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
        m_sync = std::make_shared<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>>(message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>(10), m_cloud_sub, m_odom_sub);
        m_sync->setAgePenalty(0.1);
        m_sync->registerCallback(std::bind(&PGONode::syncCB, this, std::placeholders::_1, std::placeholders::_2));
        if (!m_on_input)
            m_timer = this->create_wall_timer(50ms, std::bind(&PGONode::timerCB, this));
        m_save_map_srv = this->create_service<interface::srv::SaveMaps>("/pgo/save_maps", std::bind(&PGONode::saveMapsCB, this, std::placeholders::_1, std::placeholders::_2));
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
        m_node_config.cloud_topic = config["cloud_topic"].as<std::string>();
        m_node_config.odom_topic = config["odom_topic"].as<std::string>();
        m_node_config.map_frame = config["map_frame"].as<std::string>();
        m_node_config.local_frame = config["local_frame"].as<std::string>();

        m_pgo_config.loop_max_correction_m = config["loop_max_correction_m"].as<double>(0.10);
        m_pgo_config.loop_max_correction_deg = config["loop_max_correction_deg"].as<double>(2.0);
        m_pgo_config.loop_min_overlap = config["loop_min_overlap"].as<double>(0.50);
        m_pgo_config.key_pose_delta_deg = config["key_pose_delta_deg"].as<double>();
        m_pgo_config.key_pose_delta_trans = config["key_pose_delta_trans"].as<double>();
        m_pgo_config.loop_search_radius = config["loop_search_radius"].as<double>();
        m_pgo_config.loop_time_tresh = config["loop_time_tresh"].as<double>();
        m_pgo_config.loop_score_tresh = config["loop_score_tresh"].as<double>();
        m_pgo_config.loop_submap_half_range = config["loop_submap_half_range"].as<int>();
        m_pgo_config.submap_resolution = config["submap_resolution"].as<double>();
        m_pgo_config.min_loop_detect_duration = config["min_loop_detect_duration"].as<double>();
    }
    void syncCB(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud_msg, const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg)
    {

        std::unique_lock<std::mutex> lock(m_state.message_mutex);
        if (cloud_msg->header.stamp != odom_msg->header.stamp || cloud_msg->data.empty()) return;
        CloudWithPose cp;
        cp.pose.setTime(cloud_msg->header.stamp.sec, cloud_msg->header.stamp.nanosec);
        if (cp.pose.second < m_state.last_message_time)
        {
            RCLCPP_WARN(this->get_logger(), "Received out of order message");
            return;
        }
        m_state.last_message_time = cp.pose.second;

        cp.pose.r = Eigen::Quaterniond(odom_msg->pose.pose.orientation.w,
                                       odom_msg->pose.pose.orientation.x,
                                       odom_msg->pose.pose.orientation.y,
                                       odom_msg->pose.pose.orientation.z)
                        .toRotationMatrix();
        cp.pose.t = V3D(odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y, odom_msg->pose.pose.position.z);
        if (!cp.pose.t.allFinite() || !cp.pose.r.allFinite()) return;
        cp.cloud = CloudType::Ptr(new CloudType);
        pcl::fromROSMsg(*cloud_msg, *cp.cloud);
        m_state.cloud_buffer.push(cp);
        lock.unlock();
        if (m_on_input) timerCB();
    }

    void sendBroadCastTF(builtin_interfaces::msg::Time &time)
    {
        geometry_msgs::msg::TransformStamped transformStamped;
        transformStamped.header.frame_id = m_node_config.map_frame;
        transformStamped.child_frame_id = m_node_config.local_frame;
        transformStamped.header.stamp = time;
        Eigen::Quaterniond q(m_pgo->offsetR());
        V3D t = m_pgo->offsetT();
        transformStamped.transform.translation.x = t.x();
        transformStamped.transform.translation.y = t.y();
        transformStamped.transform.translation.z = t.z();
        transformStamped.transform.rotation.x = q.x();
        transformStamped.transform.rotation.y = q.y();
        transformStamped.transform.rotation.z = q.z();
        transformStamped.transform.rotation.w = q.w();
        m_tf_broadcaster->sendTransform(transformStamped);
    }

    void publishLoopMarkers(builtin_interfaces::msg::Time &time)
    {
        if (m_loop_marker_pub->get_subscription_count() == 0)
            return;
        if (m_pgo->historyPairs().size() == 0)
            return;

        visualization_msgs::msg::MarkerArray marker_array;
        visualization_msgs::msg::Marker nodes_marker;
        visualization_msgs::msg::Marker edges_marker;
        nodes_marker.header.frame_id = m_node_config.map_frame;
        nodes_marker.header.stamp = time;
        nodes_marker.ns = "pgo_nodes";
        nodes_marker.id = 0;
        nodes_marker.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        nodes_marker.action = visualization_msgs::msg::Marker::ADD;
        nodes_marker.pose.orientation.w = 1.0;
        nodes_marker.scale.x = 0.3;
        nodes_marker.scale.y = 0.3;
        nodes_marker.scale.z = 0.3;
        nodes_marker.color.r = 1.0;
        nodes_marker.color.g = 0.8;
        nodes_marker.color.b = 0.0;
        nodes_marker.color.a = 1.0;

        edges_marker.header.frame_id = m_node_config.map_frame;
        edges_marker.header.stamp = time;
        edges_marker.ns = "pgo_edges";
        edges_marker.id = 1;
        edges_marker.type = visualization_msgs::msg::Marker::LINE_LIST;
        edges_marker.action = visualization_msgs::msg::Marker::ADD;
        edges_marker.pose.orientation.w = 1.0;
        edges_marker.scale.x = 0.1;
        edges_marker.color.r = 0.0;
        edges_marker.color.g = 0.8;
        edges_marker.color.b = 0.0;
        edges_marker.color.a = 1.0;

        std::vector<KeyPoseWithCloud> &poses = m_pgo->keyPoses();
        std::vector<std::pair<size_t, size_t>> &pairs = m_pgo->historyPairs();
        for (size_t i = 0; i < pairs.size(); i++)
        {
            size_t i1 = pairs[i].first;
            size_t i2 = pairs[i].second;
            geometry_msgs::msg::Point p1, p2;
            p1.x = poses[i1].t_global.x();
            p1.y = poses[i1].t_global.y();
            p1.z = poses[i1].t_global.z();

            p2.x = poses[i2].t_global.x();
            p2.y = poses[i2].t_global.y();
            p2.z = poses[i2].t_global.z();

            nodes_marker.points.push_back(p1);
            nodes_marker.points.push_back(p2);
            edges_marker.points.push_back(p1);
            edges_marker.points.push_back(p2);
        }

        marker_array.markers.push_back(nodes_marker);
        marker_array.markers.push_back(edges_marker);
        m_loop_marker_pub->publish(marker_array);
    }

    void timerCB()
    {
        // A burst can contain multiple valid scans. Preserve their timestamps
        // for TF and keyframe selection, including when recording or saving.
        std::queue<CloudWithPose> pending;
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            pending.swap(m_state.cloud_buffer);
        }
        while (!pending.empty())
        {
            processScan(pending.front());
            pending.pop();
        }
    }

    void processScan(CloudWithPose &cp)
    {
        builtin_interfaces::msg::Time cur_time;
        cur_time.sec = cp.pose.sec;
        cur_time.nanosec = cp.pose.nsec;
        latest_ = cp.pose;
        if (history_.empty() || latest_.second > history_.back().second)
            history_.push_back(latest_);
        while (history_.size() > 32 || latest_.second - history_.front().second > 0.60)
            history_.pop_front();
        if (!m_pgo->addKeyPose(cp))
        {

            sendBroadCastTF(cur_time);
            return;
        }

        m_pgo->searchForLoopPairs();

        m_pgo->smoothAndUpdate();

        sendBroadCastTF(cur_time);

        publishLoopMarkers(cur_time);
    }

    static Eigen::Matrix4d transform(const M3D &r, const V3D &t)
    {
        Eigen::Matrix4d m = Eigen::Matrix4d::Identity();
        m.block<3,3>(0,0) = r;
        m.block<3,1>(0,3) = t;
        return m;
    }

    // Use the same stationary gate for the dashboard and for recording.
    std::string stationary(Eigen::Matrix4d &rel)
    {
        if (history_.size() < 4 || latest_.second - history_.front().second < 0.28)
            return "Wait for a stationary scan window";
        double age = now().seconds() - latest_.second;
        if (age < -0.05 || age > 0.35) return "Stale scan";
        V3D mean = V3D::Zero();
        Eigen::Vector4d sum = Eigen::Vector4d::Zero();
        Eigen::Quaterniond ref(latest_.r);
        double prev = history_.front().second;
        for (const auto &p : history_)
        {
            Eigen::Quaterniond q(p.r);
            if (!p.t.allFinite() || !p.r.allFinite() || p.second-prev > 0.22 ||
                (p.t-latest_.t).norm() > 0.025 || q.angularDistance(ref) > 0.035)
                return "Motion or scan gap: hold still and retry";
            prev = p.second;
            mean += p.t;
            sum += q.coeffs() * (q.dot(ref)<0 ? -1.0 : 1.0);
        }
        const auto &keys = m_pgo->keyPoses();
        if (keys.empty()) return "No keyframe";
        const auto &k = keys.back();
        const auto avg = transform(Eigen::Quaterniond(sum.normalized()).toRotationMatrix(), mean/history_.size());
        rel = transform(k.r_local,k.t_local).inverse()*avg*body_from_base_;
        if (!rel.allFinite()) return "Invalid pose";
        return {};
    }

    void snapshot(interface::srv::Waypoint::Response &out, bool details, bool geometry)
    {
        const auto &keys = m_pgo->keyPoses();
        out.frame = m_node_config.map_frame;
        out.key_count = keys.size();
        out.loop_count = m_pgo->historyPairs().size();
        out.window_scans = history_.size();
        Eigen::Matrix4d unused;
        out.stationary_error = stationary(unused);
        auto append = [](auto &dest, const Eigen::Matrix4d &m) {
            for (int i=0; i<4; ++i)
                for (int j=0; j<4; ++j) dest.push_back(m(i,j));
        };
        if (!keys.empty() && !history_.empty())
        {
            out.latest_stamp = latest_.second;
            append(out.current_pose, transform(m_pgo->offsetR(),m_pgo->offsetT()) *
                   transform(latest_.r,latest_.t) * body_from_base_);
        }
        // Same single-threaded snapshot as the marks. Reproject old scans after
        // graph corrections; never export a mixture of old and new map poses.
        if (geometry && !keys.empty())
        {
            constexpr size_t budget = 60000;
            const size_t quota = std::max<size_t>(1, budget / keys.size());
            out.map_xyz.reserve(3 * budget);
            for (const auto &k : keys)
            {
                append(out.trajectory, transform(k.r_global,k.t_global) * body_from_base_);
                const auto &cloud = *k.body_cloud;
                const size_t take = std::min(quota, cloud.size());
                for (size_t j = 0; j < take && out.map_xyz.size() < 3 * budget; ++j)
                {
                    const auto &p = cloud[j * cloud.size() / take];
                    const V3D v = k.r_global * V3D(p.x,p.y,p.z) + k.t_global;
                    if (v.allFinite())
                        for (int axis=0; axis<3; ++axis) out.map_xyz.push_back(v[axis]);
                }
            }
        }
        for (const auto &[name, mark] : marks_)
        {
            out.names.push_back(name);
            if (!details) continue;
            const auto &k = keys.at(mark.index);
            out.keys.push_back(mark.index);
            out.scans.push_back(mark.scans);
            out.stamps.push_back(mark.time);
            append(out.poses, transform(k.r_global,k.t_global)*mark.relative);
        }
    }

    std::string sample(const std::string &name, bool replace)
    {
        if (name.empty() || name.size() > 96 || name.find_first_not_of(" \t\n\r") == std::string::npos)
            return "Invalid name";
        if (replace && !marks_.count(name)) return "Unknown point";
        if (!replace && marks_.count(name)) return "Duplicate name";
        Eigen::Matrix4d rel;
        auto error = stationary(rel);
        if (!error.empty()) return error;
        const auto &keys = m_pgo->keyPoses();
        // Keep the original anchor intact until every validation has passed.
        marks_.insert_or_assign(name, Mark{keys.size()-1,latest_.second,rel,history_.size()});
        RCLCPP_INFO(get_logger(),"Recorded %s with %zu scans",name.c_str(),history_.size());
        return {};
    }

    void record(const std::string &name)
    {
        // Single-threaded executor: finish any queued update before choosing the anchor.
        timerCB();
        auto &keys = m_pgo->keyPoses();
        if (keys.empty() || name.empty() || marks_.count(name) ||
            name.find_first_not_of(" \t\n\r") == std::string::npos)
        {
            RCLCPP_WARN(get_logger(), "Point rejected: no keyframe, empty or duplicate name");
            return;
        }
        const double age = now().seconds() - latest_.second;
        if (age < -0.05 || age > 0.35)
        {
            RCLCPP_WARN(get_logger(), "Point rejected: stale synchronized scan");
            return;
        }
        const auto &k = keys.back();
        Eigen::Matrix4d relative = transform(k.r_local,k.t_local).inverse()
                       * transform(latest_.r,latest_.t) * body_from_base_;
        if (!relative.allFinite()) return;
        marks_.emplace(name, Mark{keys.size()-1, latest_.second, relative});
        RCLCPP_INFO(get_logger(), "Recorded %s at keyframe %zu", name.c_str(), keys.size()-1);
    }

    static YAML::Node matrixRows(const Eigen::Matrix4d &m)
    {
        YAML::Node rows;
        for (int i=0; i<4; ++i)
        {
            YAML::Node row;
            for (int j=0; j<4; ++j) row.push_back(m(i,j));
            rows.push_back(row);
        }
        return rows;
    }

    void saveMapsCB(const std::shared_ptr<interface::srv::SaveMaps::Request> request,
                    std::shared_ptr<interface::srv::SaveMaps::Response> response)
    {
        namespace fs = std::filesystem;
        try
        {
            timerCB();
            const auto &keys = m_pgo->keyPoses();
            fs::path dir(request->file_path);
            if (!fs::is_directory(dir) || !fs::is_empty(dir))
                throw std::runtime_error("Choose an existing empty directory");
            if (keys.empty()) throw std::runtime_error("No keyframes");
            CloudType map;
            std::ofstream poses;
            if (request->save_patches)
            {
                fs::create_directory(dir/"patches");
                poses.exceptions(std::ios::failbit | std::ios::badbit);
                poses.open(dir/"poses.txt");
                poses << std::setprecision(17);
            }
            for (size_t i=0; i<keys.size(); ++i)
            {
                const auto &k = keys[i];
                Eigen::Quaterniond q(k.r_global);
                if (request->save_patches)
                {
                    auto name = std::to_string(i) + ".pcd";
                    if (pcl::io::savePCDFileBinary((dir/"patches"/name).string(), *k.body_cloud) != 0)
                        throw std::runtime_error("Patch write failed");
                    poses << name << " " << k.t_global.transpose() << " " << q.w() << " "
                          << q.x() << " " << q.y() << " " << q.z() << std::endl;
                }
                CloudType world;
                pcl::transformPointCloud(*k.body_cloud, world, k.t_global, q);
                map += world;
            }
            if (request->save_patches) poses.close();
            YAML::Emitter encoded;
            encoded << YAML::BeginMap << YAML::Key << "frame" << YAML::Value << m_node_config.map_frame
                    << YAML::Key << "loop_count" << YAML::Value << m_pgo->historyPairs().size()
                    << YAML::Key << "points" << YAML::Value << YAML::BeginMap;
            for (const auto &[name, mark] : marks_)
            {
                const auto &k = keys.at(mark.index);
                YAML::Node item;
                item["keyframe"] = mark.index;
                item["keyframe_time"] = k.time;
                item["stamp"] = mark.time;
                item["scans"] = mark.scans;
                item["key_from_base"] = matrixRows(mark.relative);
                item["map_from_base"] = matrixRows(transform(k.r_global,k.t_global)*mark.relative);
                encoded << YAML::Key << YAML::DoubleQuoted << name << YAML::Value << item;
            }
            std::ofstream marks;
            marks.exceptions(std::ios::badbit | std::ios::failbit);
            marks.open(dir/"waypoints.yaml");
            encoded << YAML::EndMap << YAML::EndMap;
            if (!encoded.good()) throw std::runtime_error("Point serialization failed");
            marks << encoded.c_str() << std::endl;
            marks.close();
            if (map.empty() || pcl::io::savePCDFileBinary((dir/"map.pcd").string(), map) != 0)
                throw std::runtime_error("Map write failed");
            response->success = true;
            response->message = "Saved map and optimized waypoints";
        }
        catch (const std::exception &e)
        {
            response->success = false;
            response->message = e.what();
        }
    }

private:
    struct Mark { size_t index; double time; Eigen::Matrix4d relative; size_t scans = 1; };
    std::map<std::string,Mark> marks_;
    PoseWithTime latest_{};
    std::deque<PoseWithTime> history_;
    rclcpp::Service<interface::srv::Waypoint>::SharedPtr waypoint_service_;
    Eigen::Matrix4d body_from_base_ = Eigen::Matrix4d::Identity();
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr record_sub_, delete_sub_;

    NodeConfig m_node_config;
    Config m_pgo_config;
    NodeState m_state;
    std::shared_ptr<SimplePGO> m_pgo;
    bool m_on_input = false;
    rclcpp::TimerBase::SharedPtr m_timer;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_loop_marker_pub;
    rclcpp::Service<interface::srv::SaveMaps>::SharedPtr m_save_map_srv;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> m_cloud_sub;
    message_filters::Subscriber<nav_msgs::msg::Odometry> m_odom_sub;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
    std::shared_ptr<message_filters::Synchronizer<message_filters::sync_policies::ApproximateTime<sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>>> m_sync;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<PGONode>());
    rclcpp::shutdown();
    return 0;
}