#pragma once
#include "commons.h"
#include <filesystem>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/icp.h>
#include <pcl/search/kdtree.h>
#include <pcl/filters/voxel_grid.h>

struct ICPConfig
{
    bool require_support = false;
    double refine_scan_resolution = 0.1;
    double refine_map_resolution = 0.1;
    double refine_score_thresh = 0.1;
    int refine_max_iteration = 10;

    double rough_scan_resolution = 0.25;
    double rough_map_resolution = 0.25;
    double rough_score_thresh = 0.2;
    int rough_max_iteration = 5;
};

class ICPLocalizer
{
public:
    ICPLocalizer(const ICPConfig &config);
    
    bool loadMap(const std::string &path);
    
    void setInput(const CloudType::Ptr &cloud);

    bool align(M4F &guess);
    bool acquire(M4F &guess);
    bool acquireWide(M4F &guess, const M4F &body_from_base, const CloudType &scan);
    const char *rejection() const { return m_rejection; }
    ICPConfig &config() { return m_config; }
    CloudType::Ptr roughMap() { return m_rough_tgt; }
    CloudType::Ptr refineMap() { return m_refine_tgt; }


private:
    struct Plane {
        V3D center = V3D::Zero();
        V3D normal = V3D::Zero();
        bool checked = false;
    };
    bool alignPlanes(M4F &guess);
    const Plane &plane(int index);
    pcl::search::KdTree<PointType> m_tree;
    std::vector<Plane> m_planes;
    const char *m_rejection = "ICP alignment failed";
    ICPConfig m_config;
    pcl::VoxelGrid<PointType> m_voxel_filter;
    pcl::IterativeClosestPoint<PointType, PointType> m_refine_icp;
    pcl::IterativeClosestPoint<PointType, PointType> m_rough_icp;
    CloudType::Ptr m_refine_inp;
    CloudType::Ptr m_rough_inp;
    CloudType::Ptr m_refine_tgt;
    CloudType::Ptr m_rough_tgt;
    std::string m_pcd_path;
};