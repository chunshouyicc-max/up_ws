#pragma once
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include <yaml-cpp/yaml.h>
#include <optional>
#include <chrono>

using Vec = cv::Vec3d;
using Mat3 = cv::Matx33d;
struct Frame {
    std::string serial;
    cv::Mat color, depth; // aligned BGR8 and optical Z in meters
    Mat3 K;
    cv::Vec<double, 5> distortion{};
    uint64_t id = 0;
    double color_ms = 0, depth_ms = 0;
    std::string color_domain, depth_domain;
    std::chrono::steady_clock::time_point received{};
    double host_unix_ms = 0;
};
struct Observation {
    bool clipped = false;
    size_t edge_background = 0;
    cv::Mat mask;
    std::vector<cv::Point> hull;
    std::vector<cv::Point> image_outline;
    double rgb_support = 0; // zero for mask-only fallback
    std::vector<Vec> points;
    std::vector<double> depth_weights;
    std::vector<uchar> near_boundary;
    std::vector<int> colors; // +1 red, -1 blue, 0 unknown
};
struct Pose {
    Mat3 r = Mat3::eye();
    Vec t{};
};
struct Quality {
    double iou = 0, rmse = 0, support = 0;
    // Optical Z remains the reported sensor residual. Only a verified
    // grazing face may use the additional surface-distance check.
    double surface_rmse = 0;
    int limited_edge_points = 0;
    double gateRmse() const { return surface_rmse > 0 ? surface_rmse : rmse; }
    double score() const { return iou - 5 * gateRmse(); }
};
struct Estimate {
    Pose pose;
    Quality quality;
    struct Input {
        Pose pose;
        Quality quality;
    };
    std::optional<Input> before_rgb = std::nullopt;
};
struct Detection {
    cv::Mat mask;
    float score;
};

inline Vec column(const Mat3 &m, int i) { return {m(0, i), m(1, i), m(2, i)}; }
inline Mat3 axes(Vec x, Vec y, Vec z) { return Mat3(x[0], y[0], z[0], x[1], y[1], z[1], x[2], y[2], z[2]); }
std::vector<cv::Point3d> vertices(double side);
std::vector<cv::Point2d> project(const Frame &, const Pose &, double side);
std::optional<Observation> observe(const Frame &, const cv::Mat &, const YAML::Node &);
double rayDepth(Vec origin, Vec ray, double half);
std::optional<Quality> validate(const Frame &, const Observation &, const Pose &, const YAML::Node &);
std::optional<Estimate> selectGeometry(const std::vector<Estimate> &, const YAML::Node &);
std::optional<Estimate> estimate(const Frame &, const Observation &,
                                 const YAML::Node &); // route implementation
bool orient(Pose &, const Observation &, const YAML::Node &, const Pose *previous, double iou);
