#include "simple_pgo.h"
#include <algorithm>
#include <cmath>
#include <iostream>
#include <stdexcept>

namespace
{
constexpr double degrees = 180.0 / 3.14159265358979323846;
constexpr size_t minSupport = 30;
}

bool SimplePGO::withinLimits(double displacement, double angle) const
{
    return displacement <= m_config.loop_max_correction_m &&
           angle * degrees <= m_config.loop_max_correction_deg;
}

SimplePGO::SimplePGO(const Config &config) : m_config(config)
{
    if (!std::isfinite(config.loop_max_correction_m) || config.loop_max_correction_m <= 0 ||
        !(config.loop_max_correction_deg > 0 && config.loop_max_correction_deg <= 180) ||
        !(config.loop_min_overlap > 0 && config.loop_min_overlap <= 1))
        throw std::invalid_argument("Invalid local loop correction limits or overlap");

    gtsam::ISAM2Params isam2_params;
    isam2_params.relinearizeThreshold = 0.01;
    isam2_params.relinearizeSkip = 1;
    m_isam2 = std::make_shared<gtsam::ISAM2>(isam2_params);
    m_initial_values.clear();
    m_graph.resize(0);
    m_r_offset.setIdentity();
    m_t_offset.setZero();

    m_icp.setMaximumIterations(50);
    m_icp.setMaxCorrespondenceDistance(10);
    m_icp.setTransformationEpsilon(1e-6);
    m_icp.setEuclideanFitnessEpsilon(1e-6);
    m_icp.setRANSACIterations(0);
}

bool SimplePGO::isKeyPose(const PoseWithTime &pose)
{
    if (m_key_poses.size() == 0)
        return true;
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    double delta_trans = (pose.t - last_item.t_local).norm();
    double delta_deg = Eigen::Quaterniond(pose.r).angularDistance(Eigen::Quaterniond(last_item.r_local)) * 57.324;
    if (delta_trans > m_config.key_pose_delta_trans || delta_deg > m_config.key_pose_delta_deg)
        return true;
    return false;
}
bool SimplePGO::addKeyPose(const CloudWithPose &cloud_with_pose)
{
    bool is_key_pose = isKeyPose(cloud_with_pose.pose);
    if (!is_key_pose)
        return false;
    size_t idx = m_key_poses.size();
    M3D init_r = m_r_offset * cloud_with_pose.pose.r;
    V3D init_t = m_r_offset * cloud_with_pose.pose.t + m_t_offset;
    // 添加初始值
    m_initial_values.insert(idx, gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)));
    if (idx == 0)
    {
        // 添加先验约束
        gtsam::noiseModel::Diagonal::shared_ptr noise = gtsam::noiseModel::Diagonal::Variances(gtsam::Vector6::Ones() * 1e-12);
        m_graph.add(gtsam::PriorFactor<gtsam::Pose3>(idx, gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)), noise));
    }
    else
    {
        // 添加里程计约束
        const KeyPoseWithCloud &last_item = m_key_poses.back();
        M3D r_between = last_item.r_local.transpose() * cloud_with_pose.pose.r;
        V3D t_between = last_item.r_local.transpose() * (cloud_with_pose.pose.t - last_item.t_local);
        gtsam::noiseModel::Diagonal::shared_ptr noise = gtsam::noiseModel::Diagonal::Variances((gtsam::Vector(6) << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-6).finished());
        m_graph.add(gtsam::BetweenFactor<gtsam::Pose3>(idx - 1, idx, gtsam::Pose3(gtsam::Rot3(r_between), gtsam::Point3(t_between)), noise));
    }
    KeyPoseWithCloud item;
    item.time = cloud_with_pose.pose.second;
    item.r_local = cloud_with_pose.pose.r;
    item.t_local = cloud_with_pose.pose.t;
    item.body_cloud = cloud_with_pose.cloud;
    item.r_global = init_r;
    item.t_global = init_t;
    m_key_poses.push_back(item);
    return true;
}

CloudType::Ptr SimplePGO::getSubMap(int idx, int half_range, double resolution)
{
    assert(idx >= 0 && idx < static_cast<int>(m_key_poses.size()));
    int min_idx = std::max(0, idx - half_range);
    int max_idx = std::min(static_cast<int>(m_key_poses.size()) - 1, idx + half_range);

    CloudType::Ptr ret(new CloudType);
    for (int i = min_idx; i <= max_idx; i++)
    {

        CloudType::Ptr body_cloud = m_key_poses[i].body_cloud;
        CloudType::Ptr global_cloud(new CloudType);
        pcl::transformPointCloud(*body_cloud, *global_cloud, m_key_poses[i].t_global, Eigen::Quaterniond(m_key_poses[i].r_global));
        *ret += *global_cloud;
    }
    if (resolution > 0)
    {
        pcl::VoxelGrid<PointType> voxel_grid;
        voxel_grid.setLeafSize(resolution, resolution, resolution);
        voxel_grid.setInputCloud(ret);
        voxel_grid.filter(*ret);
    }
    return ret;
}

void SimplePGO::searchForLoopPairs()
{
    if (m_key_poses.size() < 10)
        return;
    if (m_config.min_loop_detect_duration > 0.0)
    {
        if (m_history_pairs.size() > 0)
        {
            double current_time = m_key_poses.back().time;
            double last_time = m_key_poses[m_history_pairs.back().second].time;
            if (current_time - last_time < m_config.min_loop_detect_duration)
                return;
        }
    }

    size_t cur_idx = m_key_poses.size() - 1;
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    pcl::PointXYZ last_pose_pt;
    last_pose_pt.x = last_item.t_global(0);
    last_pose_pt.y = last_item.t_global(1);
    last_pose_pt.z = last_item.t_global(2);

    pcl::PointCloud<pcl::PointXYZ>::Ptr key_poses_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    for (size_t i = 0; i < m_key_poses.size() - 1; i++)
    {
        pcl::PointXYZ pt;
        pt.x = m_key_poses[i].t_global(0);
        pt.y = m_key_poses[i].t_global(1);
        pt.z = m_key_poses[i].t_global(2);
        key_poses_cloud->push_back(pt);
    }
    pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
    kdtree.setInputCloud(key_poses_cloud);
    std::vector<int> ids;
    std::vector<float> sqdists;
    int neighbors = kdtree.radiusSearch(last_pose_pt, m_config.loop_search_radius, ids, sqdists);
    if (neighbors == 0)
        return;

    int loop_idx = -1;
    for (size_t i = 0; i < ids.size(); i++)
    {
        int idx = ids[i];
        if (cur_idx > static_cast<size_t>(idx + m_config.loop_submap_half_range) &&
            std::abs(last_item.time - m_key_poses[idx].time) > m_config.loop_time_tresh)
        {
            loop_idx = idx;
            break;
        }
    }

    if (loop_idx == -1)
        return;

    CloudType::Ptr target_cloud = getSubMap(loop_idx, m_config.loop_submap_half_range, m_config.submap_resolution);
    CloudType::Ptr source_cloud = getSubMap(m_key_poses.size() - 1, 0, m_config.submap_resolution);
    CloudType::Ptr align_cloud(new CloudType);

    if (source_cloud->size() < minSupport || target_cloud->size() < minSupport)
        return;
    m_icp.setInputSource(source_cloud);
    m_icp.setInputTarget(target_cloud);
    m_icp.align(*align_cloud);

    if (!m_icp.hasConverged() || !m_icp.getFinalTransformation().allFinite())
        return;
    const double score = m_icp.getFitnessScore();
    if (!std::isfinite(score) || score > m_config.loop_score_tresh)
        return;

    if (align_cloud->size() != source_cloud->size())
        return;

    // ICP operates on world-frame clouds. Evaluate motion at the sensor, not
    // at the map origin, so a rotation far from the origin is treated correctly.
    const auto transform = m_icp.getFinalTransformation().cast<double>().eval();
    const M3D rotation = Eigen::Quaterniond(transform.block<3, 3>(0, 0)).normalized().toRotationMatrix();
    const M3D r_refined = rotation * last_item.r_global;
    const V3D t_refined = rotation * last_item.t_global + transform.block<3, 1>(0, 3);
    const double shift = (t_refined - last_item.t_global).norm();
    const double angle = Eigen::AngleAxisd(rotation).angle();
    if (!withinLimits(shift, angle))
    {
        std::cerr << "PGO reject ICP " << cur_idx << " -> " << loop_idx
                  << " shift_m=" << shift << " angle_deg=" << angle * degrees
                  << " score=" << score << std::endl;
        return;
    }

    // A low global MSE alone does not imply that most source points match.
    // Compare capped residuals on the same points, using ICP's existing tree.
    const auto tree = m_icp.getSearchMethodTarget();
    const double radius = std::max(0.10, 2.0 * m_config.submap_resolution);
    const double cap2 = 2.25 * radius * radius;
    std::vector<int> indices(1);
    std::vector<float> dist(1);
    size_t supported = 0;
    double before = 0, after = 0;
    for (size_t i = 0; i < source_cloud->size(); ++i)
    {
        if (tree->nearestKSearch(source_cloud->at(i), 1, indices, dist) != 1)
            return;
        before += std::min(cap2, double(dist[0]));
        if (tree->nearestKSearch(align_cloud->at(i), 1, indices, dist) != 1)
            return;
        after += std::min(cap2, double(dist[0]));
        if (dist[0] <= radius * radius)
            ++supported;
    }
    const double overlap = double(supported) / source_cloud->size();
    if (supported < minSupport || overlap < m_config.loop_min_overlap ||
        after > 1.05 * 1.05 * before + 1e-10 * source_cloud->size())
    {
        std::cerr << "PGO reject support " << cur_idx << " -> " << loop_idx
                  << " overlap=" << overlap << " capped_error=" << before << " -> " << after << std::endl;
        return;
    }

    LoopPair one_pair;
    one_pair.source_id = cur_idx;
    one_pair.target_id = loop_idx;
    one_pair.score = std::max(score, 1e-10);
    one_pair.r_offset = m_key_poses[loop_idx].r_global.transpose() * r_refined;
    one_pair.t_offset = m_key_poses[loop_idx].r_global.transpose() * (t_refined - m_key_poses[loop_idx].t_global);
    m_cache_pairs.push_back(one_pair);
}

// Try the loop on a private solver. Never clip only the published TF while
// leaving an unsafe constraint in the graph or in saved waypoint anchors.
bool SimplePGO::tryLoopUpdate(gtsam::Values &estimate)
{
    auto trial = std::make_shared<gtsam::ISAM2>(*m_isam2);
    auto graph = m_graph;
    for (const auto &pair : m_cache_pairs)
    {
        gtsam::Vector6 variances = gtsam::Vector6::Constant(pair.score);
        // Pose3 tangent order is rotation then translation. Local Z approximates
        // heading only for upright scans. Keep the legacy model on steep slopes.
        const auto &source = m_key_poses[pair.source_id];
        const auto &target = m_key_poses[pair.target_id];
        if (m_config.loop_z_sigma_deg > 0 && source.r_global(2, 2) > 0.95 &&
            target.r_global(2, 2) > 0.95 &&
            Eigen::AngleAxisd(source.r_global.transpose() * target.r_global * pair.r_offset).angle() < 0.035)
        {
            const double sigma = m_config.loop_z_sigma_deg * std::acos(-1.0) / 180.0;
            variances(2) = std::min(pair.score, sigma * sigma);
        }
        graph.add(gtsam::BetweenFactor<gtsam::Pose3>(pair.target_id, pair.source_id,
                                                   gtsam::Pose3(gtsam::Rot3(pair.r_offset),
                                                                gtsam::Point3(pair.t_offset)),
                                                   gtsam::noiseModel::Diagonal::Variances(variances)));
    }
    trial->update(graph, m_initial_values);
    for (int i = 0; i < 5; ++i)
        trial->update();
    estimate = trial->calculateBestEstimate();
    for (size_t i = 0; i < m_key_poses.size(); ++i)
    {
        const auto pose = estimate.at<gtsam::Pose3>(i);
        const auto &prior = m_key_poses[i];
        const double shift = (pose.translation() - prior.t_global).norm();
        const double angle = Eigen::AngleAxisd(prior.r_global.transpose() * pose.rotation().matrix()).angle();
        if (!withinLimits(shift, angle))
        {
            std::cerr << "PGO reject graph at key " << i << " shift_m=" << shift
                      << " angle_deg=" << angle * degrees << std::endl;
            return false;
        }
    }
    m_isam2.swap(trial);
    for (const auto &pair : m_cache_pairs)
        m_history_pairs.emplace_back(pair.target_id, pair.source_id);
    return true;
}

void SimplePGO::smoothAndUpdate()
{
    gtsam::Values estimate_values;
    bool accepted = false;
    if (!m_cache_pairs.empty())
    {
        try
        {
            accepted = tryLoopUpdate(estimate_values);
        }
        catch (const std::runtime_error &error)
        {
            std::cerr << "PGO rejected trial optimization: " << error.what() << std::endl;
        }
    }
    if (!accepted)
    {
        m_isam2->update(m_graph, m_initial_values);
        m_isam2->update();
        estimate_values = m_isam2->calculateBestEstimate();
    }
    m_cache_pairs.clear();
    m_graph.resize(0);
    m_initial_values.clear();

    for (size_t i = 0; i < m_key_poses.size(); i++)
    {
        gtsam::Pose3 pose = estimate_values.at<gtsam::Pose3>(i);
        m_key_poses[i].r_global = pose.rotation().matrix().cast<double>();
        m_key_poses[i].t_global = pose.translation().matrix().cast<double>();
    }
    // update offset
    const KeyPoseWithCloud &last_item = m_key_poses.back();
    m_r_offset = last_item.r_global * last_item.r_local.transpose();
    m_t_offset = last_item.t_global - m_r_offset * last_item.t_local;
}