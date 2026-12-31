#include "pose.hpp"
#include <algorithm>
#include <cmath>

std::vector<cv::Point3d> vertices(double side) {
    std::vector<cv::Point3d> v;
    // Binary index bits correspond to x, y, z. Connected vertices differ by one bit.
    for (int i = 0; i < 8; ++i)
        v.emplace_back((i & 1 ? .5 : -.5) * side, (i & 2 ? .5 : -.5) * side, (i & 4 ? .5 : -.5) * side);
    return v;
}
std::vector<cv::Point2d> project(const Frame &f, const Pose &p, double side) {
    std::vector<cv::Point2d> uv;
    cv::projectPoints(vertices(side), p.r, p.t, f.K, f.distortion, uv);
    return uv;
}
std::optional<Observation> observe(const Frame &f, const cv::Mat &mask, const YAML::Node &cfg) {
    Observation o;
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    if (contours.empty())
        return {};
    auto largest = std::max_element(contours.begin(), contours.end(), [](const auto &a, const auto &b) {
        return cv::contourArea(a) < cv::contourArea(b);
    });
    o.mask = cv::Mat::zeros(mask.size(), CV_8U);
    cv::drawContours(o.mask, contours, int(largest - contours.begin()), 255, cv::FILLED);
    o.mask &= mask;
    cv::convexHull(*largest, o.hull);
    int border = cfg["max_border_contact_px"].as<int>();
    o.clipped = std::max({cv::countNonZero(o.mask.row(0)), cv::countNonZero(o.mask.row(mask.rows - 1)),
                  cv::countNonZero(o.mask.col(0)), cv::countNonZero(o.mask.col(mask.cols - 1))}) > border;
    if (o.clipped && !cfg["recover_clipped_planes"].as<bool>(false))
        return {};
    cv::Mat inner, hsv;
    int erosion = 2 * cfg["erode_px"].as<int>() + 1;
    cv::erode(o.mask, inner, cv::Mat::ones(erosion, erosion, CV_8U));
    cv::cvtColor(f.color, hsv, cv::COLOR_BGR2HSV);
    auto range = cfg["depth_range_m"].as<std::vector<double>>();
    std::vector<cv::Point2f> pixels;
    for (int y = 0; y < inner.rows; ++y)
        for (int x = 0; x < inner.cols; ++x) {
            float z = f.depth.at<float>(y, x);
            if (inner.at<uchar>(y, x) && z > range.at(0) && z < range.at(1))
                pixels.emplace_back(x, y);
        }
    if (pixels.size() < cfg["min_points"].as<unsigned>())
        return {};
    size_t n = std::min(pixels.size(), cfg["max_points"].as<size_t>());
    std::vector<cv::Point2f> sampled, rays;
    for (size_t i = 0; i < n; ++i)
        sampled.push_back(pixels[i * pixels.size() / n]);
    cv::undistortPoints(sampled, rays, f.K, f.distortion);
    std::vector<float> depths;
    for (cv::Point pt : sampled)
        depths.push_back(f.depth.at<float>(pt));
    auto middle = depths.begin() + depths.size() / 2;
    std::nth_element(depths.begin(), middle, depths.end());
    const double band = 1.8 * cfg["side_length_m"].as<double>();
    const bool weighted = cfg["weighted_icp"].as<bool>(false);
    cv::Mat coreMask;
    if (weighted) {
        const auto bounds = cv::boundingRect(o.hull);
        int radius = std::clamp(std::min(bounds.width, bounds.height) / 20, 1, 8);
        cv::erode(o.mask, coreMask, cv::Mat::ones(2*radius+1, 2*radius+1, CV_8U));
    }
    // Check planarity in 3D rather than assuming that off-axis faces have
    // constant optical depth. Do not use the candidate pose to trim residuals.
    const double side = cfg["side_length_m"].as<double>();
    int margin = 0;
    Vec center, normal;
    if (weighted && !o.clipped && cfg["single_face"]["enabled"].as<bool>()) {
        std::vector<Vec> core;
        core.reserve(n);
        for (size_t i = 0; i < n; ++i) {
            double z = f.depth.at<float>(cv::Point(sampled[i]));
            if (std::abs(z - *middle) < .4 * side)
                core.emplace_back(rays[i].x * z, rays[i].y * z, z);
        }
        if (core.size() >= .98 * n) {
            cv::PCA fit(cv::Mat(core).reshape(1), cv::Mat(), cv::PCA::DATA_AS_ROW);
            center = fit.mean.at<Vec>(0);
            normal = fit.eigenvectors.row(2).at<Vec>(0);
            if (normal.dot(center) < 0)
                normal = -normal;
            const double limit = cfg["single_face"]["plane_threshold_m"].as<double>();
            if (std::count_if(core.begin(), core.end(), [&](Vec p) {
                    return std::abs(normal.dot(p - center)) < limit;
                }) >= .97 * n) {
                auto bounds = cv::boundingRect(o.hull);
                margin = std::min(16, std::min(bounds.width, bounds.height) / 20);
            }
        }
    }
    for (size_t i = 0; i < n; ++i) {
        cv::Point pt = sampled[i];
        if (std::abs(f.depth.at<float>(pt) - *middle) >= band)
            continue;
        Vec point = Vec(rays[i].x, rays[i].y, 1) * f.depth.at<float>(pt);
        if (margin && normal.dot(point - center) > .5 * side) {
            bool edge = false;
            for (cv::Point d : {cv::Point(margin,0), cv::Point(-margin,0),
                                cv::Point(0,margin), cv::Point(0,-margin)}) {
                auto q = pt + d;
                if (cv::Rect(cv::Point(), mask.size()).contains(q) && !o.mask.at<uchar>(q))
                    edge = true;
            }
            if (edge) {
                ++o.edge_background;
                continue;
            }
        }
        auto c = hsv.at<cv::Vec3b>(pt);
        int color = 0;
        if (c[1] > 70 && c[2] > 45 && (c[0] < 12 || c[0] > 168))
            color = 1;
        if (c[1] > 70 && c[2] > 40 && c[0] > 90 && c[0] < 135)
            color = -1;
        o.colors.push_back(color);
        if (weighted) {
            // Spatial support only: a red/blue seam is not a depth edge.
            const double z = f.depth.at<float>(pt);
            double support = 0;
            for (cv::Point d : {cv::Point(2,0), cv::Point(-2,0), cv::Point(0,2), cv::Point(0,-2)}) {
                cv::Point q = pt + d;
                if (!cv::Rect(cv::Point(), mask.size()).contains(q) || !inner.at<uchar>(q))
                    continue;
                double dz = std::abs(f.depth.at<float>(q) - z);
                if (std::isfinite(dz) && f.depth.at<float>(q) > 0)
                    support += 1. / (1. + dz * dz / (.01 * .01));
            }
            o.near_boundary.push_back(!coreMask.at<uchar>(pt));
            o.depth_weights.push_back(.2 + .2 * support);
        }
        o.points.push_back(point);
    }
    if (o.points.size() < cfg["min_points"].as<size_t>())
        return {};
    return o;
}
double rayDepth(Vec origin, Vec ray, double half) {
    double near = 0, far = 1e9;
    for (int j = 0; j < 3; ++j) {
        if (std::abs(ray[j]) < 1e-10) {
            if (std::abs(origin[j]) > half)
                far = -1;
            continue;
        }
        double a = (-half - origin[j]) / ray[j], b = (half - origin[j]) / ray[j];
        near = std::max(near, std::min(a, b));
        far = std::min(far, std::max(a, b));
    }
    return near > 0 && near <= far ? near : 0.;
}
std::optional<Quality> validate(const Frame &f, const Observation &o, const Pose &p, const YAML::Node &cfg) {
    double side = cfg["side_length_m"].as<double>(), half = side / 2;
    if (!cv::checkRange(cv::Mat(p.r)) || !cv::checkRange(cv::Mat(p.t)))
        return {};
    for (auto v : vertices(side))
        if ((p.r * Vec(v) + p.t)[2] <= .05)
            return {};
    std::vector<cv::Point> pixels, hull;
    for (auto uv : project(f, p, side))
        pixels.emplace_back(cvRound(uv.x), cvRound(uv.y));
    cv::convexHull(pixels, hull);
    cv::Mat silhouette = cv::Mat::zeros(o.mask.size(), CV_8U);
    cv::fillConvexPoly(silhouette, hull, 255);
    Quality q;
    q.iou = double(cv::countNonZero(silhouette & o.mask)) / cv::countNonZero(silhouette | o.mask);
    if (q.iou < cfg["min_mask_iou"].as<double>())
        return {};
    Vec origin = -(p.r.t() * p.t);
    const double limit = cfg["max_depth_rmse_m"].as<double>();
    const bool checkFaces = !o.clipped && q.iou >= .87 &&
                            o.near_boundary.size() == o.points.size();
    const int faceMin = cfg["plane_min_points"].as<int>();
    int limited = 0;
    double sum = 0, surfaceSum = 0;
    int hits = 0, grazing = 0;
    int count[3]{}, agreed[3]{};
    double squared[3]{};
    for (size_t i = 0; i < o.points.size(); ++i) {
        Vec point = o.points[i];
        Vec ray = p.r.t() * (point / point[2]);
        double near = rayDepth(origin, ray, half);
        if (near <= 0)
            continue;
        ++hits;
        const double dz = near - point[2];
        sum += dz * dz;
        if (!checkFaces)
            continue;
        // The first intersection determines the visible face. Project the
        // optical-Z error onto that face normal; do not pick the nearest
        // plane to the measured point, which could hide a wrong pose.
        Vec hit = origin + near * ray;
        int axis = 0;
        for (int j = 1; j < 3; ++j)
            if (std::abs(hit[j]) > std::abs(hit[axis])) axis = j;
        double incidence = std::abs(ray[axis]);
        grazing += incidence < .30;
        double residual = std::abs(dz) * std::clamp(incidence, .10, 1.);
        ++count[axis];
        agreed[axis] += residual <= limit;
        // Only cap sparse background returns behind the silhouette rim.
        // They still count against face agreement and the raw optical RMSE.
        if (o.near_boundary[i] && dz < 0 && residual > .2 * side) {
            residual = limit;
            ++limited;
        }
        squared[axis] += residual * residual;
        surfaceSum += residual * residual;
    }
    q.support = double(hits) / o.points.size();
    if (!hits || q.support < cfg["min_depth_support"].as<double>())
        return {};
    q.rmse = std::sqrt(sum / hits);
    // Never rescue a missing face, a front-only depth failure, or a large
    // depth mismatch. Every substantial face needs independent agreement.
    if (checkFaces && q.support >= .9 && q.rmse <= 2 * limit &&
        grazing >= faceMin && grazing <= .30 * hits && limited <= .02 * hits) {
        bool consistent = agreed[0] + agreed[1] + agreed[2] >= .95 * hits;
        for (int j = 0; j < 3; ++j)
            if (count[j] >= faceMin &&
                (agreed[j] < .80 * count[j] || squared[j] > count[j] * limit * limit))
                consistent = false;
        if (consistent && surfaceSum <= hits * std::pow(cfg["tracking"]["max_depth_rmse_m"].as<double>(), 2)) {
            q.surface_rmse = std::sqrt(surfaceSum / hits);
            q.limited_edge_points = limited;
        }
    }
    if (q.gateRmse() > limit)
        return {};
    return q;
}

// Distinct physical boxes with nearly equal support cannot justify a unique
// pose. Compare the unordered vertices so relabeling symmetric axes is harmless.
std::optional<Estimate> selectGeometry(const std::vector<Estimate> &candidates, const YAML::Node &cfg) {
    if (candidates.empty())
        return {};
    auto best =
        std::max_element(candidates.begin(), candidates.end(), [](const Estimate &a, const Estimate &b) {
            return a.quality.score() < b.quality.score();
        });
    auto model = vertices(cfg["side_length_m"].as<double>());
    std::vector<Vec> target;
    for (auto v : model)
        target.push_back(best->pose.r * Vec(v) + best->pose.t);
    double gap = cfg["ambiguity_score_gap"].as<double>(),
           tolerance = cfg["ambiguity_distance_m"].as<double>();
    for (const auto &other : candidates) {
        if (&other == &*best || best->quality.score() - other.quality.score() > gap)
            continue;
        double sum = 0;
        for (auto v : model) {
            Vec pt = other.pose.r * Vec(v) + other.pose.t;
            double nearest = std::numeric_limits<double>::infinity();
            for (Vec ref : target)
                nearest = std::min(nearest, cv::norm(ref - pt));
            sum += nearest;
        }
        if (sum / model.size() > tolerance)
            return {};
    }
    return *best;
}

// Choose a signed red axis from this frame, then resolve equivalent side axes.
bool orient(Pose &p, const Observation &o, const YAML::Node &cfg, const Pose *prev, double iou) {
    int minCount = cfg["color_min_points"].as<int>();
    int red = std::count(o.colors.begin(), o.colors.end(), 1);
    int blue = std::count(o.colors.begin(), o.colors.end(), -1);
    bool mono = std::min(red, blue) < minCount;
    bool endFace =
        mono && std::max(red, blue) >= minCount && std::max(red, blue) > .75 * o.points.size() && iou >= .85;
    double half = cfg["side_length_m"].as<double>() / 2;
    std::vector<std::pair<double, Vec>> directions;
    for (int axis = 0; axis < 3; ++axis)
        for (int sign : {-1, 1}) {
            Vec z = sign * column(p.r, axis);
            int counts[2]{}, matches[2]{}, faceSupport = 0;
            for (size_t i = 0; i < o.points.size(); ++i) {
                double coord = z.dot(o.points[i] - p.t);
                if (endFace && std::abs(coord - (red > blue ? half : -half)) < .006)
                    ++faceSupport;
                if (!o.colors[i] || std::abs(coord) < .008)
                    continue;
                int bin = o.colors[i] > 0;
                counts[bin]++;
                matches[bin] += coord * o.colors[i] > 0;
            }
            double score = 0;
            if (std::min(counts[0], counts[1]) >= minCount)
                score = std::min(double(matches[0]) / counts[0], double(matches[1]) / counts[1]);
            if (endFace)
                score = double(faceSupport) / o.points.size();
            directions.emplace_back(score, z);
        }
    std::sort(directions.begin(), directions.end(), [](auto &a, auto &b) { return a.first > b.first; });
    bool known = directions[0].first >= (mono ? .96 : cfg["color_agreement"].as<double>()) &&
                 directions[0].first - directions[1].first >= .03;
    if (!known && !prev)
        return false;
    double best = -1e9;
    Mat3 chosen;
    for (auto [score, z] : directions) {
        if (known && score != directions[0].first)
            continue;
        for (int i = 0; i < 3; ++i)
            for (int sign : {-1, 1}) {
                Vec x = sign * column(p.r, i);
                if (std::abs(x.dot(z)) > .1)
                    continue;
                Mat3 r = axes(x, z.cross(x), z);
                double affinity =
                    prev ? cv::trace(prev->r.t() * r) : -x.dot(cv::normalize(p.t)) + 1e-5 * x[0];
                if (affinity > best) {
                    best = affinity;
                    chosen = r;
                }
            }
    }
    if (prev && best <= 1 + 2 * std::cos(CV_PI / 4))
        return false;
    p.r = chosen;
    return true;
}
