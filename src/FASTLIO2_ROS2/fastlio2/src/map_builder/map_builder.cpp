#include "map_builder.h"
MapBuilder::MapBuilder(Config &config, std::shared_ptr<IESKF> kf) : m_config(config), m_kf(kf)
{
    m_imu_processor = std::make_shared<IMUProcessor>(config, kf);
    m_lidar_processor = std::make_shared<LidarProcessor>(config, kf);
    m_status = BuilderStatus::IMU_INIT;
}

bool MapBuilder::process(SyncPackage &package)
{
    if (m_status == BuilderStatus::IMU_INIT)
    {
        if (m_imu_processor->initialize(package))
            m_status = BuilderStatus::MAP_INIT;
        return false;
    }

    m_imu_processor->undistort(package);

    if (m_status == BuilderStatus::MAP_INIT)
    {
        CloudType::Ptr cloud_world = LidarProcessor::transformCloud(package.cloud, m_lidar_processor->r_wl(), m_lidar_processor->t_wl());
        // A single short packet may not cover enough geometry to constrain translation.
        // Each packet has already been deskewed and propagated to its own end time.
        // Do not join packets across clock resets or long gaps.
        if (m_seed_scans && (package.cloud_end_time <= m_seed_end ||
                             package.cloud_start_time - m_seed_end > m_config.initial_map_duration))
        {
            m_seed_points.clear();
            m_seed_scans = 0;
        }
        if (!m_seed_scans)
            m_seed_start = package.cloud_start_time;
        m_seed_end = package.cloud_end_time;
        ++m_seed_scans;
        // Bound memory even for a malformed sequence of almost identical timestamps.
        if (m_seed_scans < 6 && m_seed_end - m_seed_start < m_config.initial_map_duration)
        {
            m_seed_points.insert(m_seed_points.end(), cloud_world->points.begin(), cloud_world->points.end());
            return false;
        }
        if (m_seed_points.empty())
            m_lidar_processor->initCloudMap(cloud_world->points);
        else
        {
            m_seed_points.insert(m_seed_points.end(), cloud_world->points.begin(), cloud_world->points.end());
            m_lidar_processor->initCloudMap(m_seed_points);
            PointVec().swap(m_seed_points);
        }
        m_status = BuilderStatus::MAPPING;
        return true;
    }
    
    return m_lidar_processor->process(package);
}