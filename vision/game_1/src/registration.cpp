#include "pose.hpp"
#include <random>

// Recover visible planes in metric camera coordinates. Normals point out of the cube.
struct Plane {
    Vec normal, center;
    std::vector<Vec> points;
};
static std::vector<Plane> planes(std::vector<Vec> points, const YAML::Node &cfg) {
    std::mt19937 rng(42);
    std::vector<Plane> result;
    const double limit = cfg["plane_threshold_m"].as<double>();
    const size_t minimum = cfg["plane_min_points"].as<size_t>();
    while (points.size() >= minimum && result.size() < cfg["max_planes"].as<unsigned>()) {
        Vec best{};
        double offset = 0;
        size_t support = 0;
        std::uniform_int_distribution<size_t> pick(0, points.size() - 1);
        for (int i = 0; i < 100; ++i) {
            Vec a = points[pick(rng)], b = points[pick(rng)], c = points[pick(rng)];
            Vec cross = (b - a).cross(c - a);
            if (cv::norm(cross) < 1e-7)
                continue;
            Vec n = cv::normalize(cross);
            size_t count = 0;
            for (auto v : points)
                count += std::abs(n.dot(v - a)) < limit;
            if (count > support) {
                support = count;
                best = n;
                offset = n.dot(a);
            }
        }
        if (support < minimum)
            break;
        Plane plane;
        std::vector<Vec> rest;
        for (Vec v : points)
            (std::abs(best.dot(v) - offset) < limit ? plane.points : rest).push_back(v);
        cv::Mat samples = cv::Mat(plane.points).reshape(1);
        cv::PCA fit(samples, cv::noArray(), cv::PCA::DATA_AS_ROW);
        plane.center = fit.mean.at<Vec>(0);
        plane.normal = fit.eigenvectors.row(2).at<Vec>(0);
        if (plane.normal.dot(plane.center) > 0)
            plane.normal = -plane.normal;
        result.push_back(std::move(plane));
        points = std::move(rest);
    }
    return result;
}

// A narrow side contributes very few depth samples. Constrain the projected
// silhouette as well, using the same metric twist as point-to-plane ICP.
using System6 = cv::Matx<double, 6, 6>;
using Row6 = cv::Vec<double, 6>;
static bool addSilhouette(const Pose &pose, double side, const std::vector<cv::Point2f> &rays,
                          double weight, System6 &normal, Row6 &rhs) {
    std::vector<Vec> corners;
    std::vector<cv::Point2f> uv;
    for (auto v : vertices(side)) {
        Vec p = pose.r * Vec(v) + pose.t;
        if (p[2] <= .05)
            return false;
        corners.push_back(p);
        uv.emplace_back(p[0] / p[2], p[1] / p[2]);
    }
    std::vector<int> hull;
    cv::convexHull(uv, hull);
    if (hull.size() != 4 && hull.size() != 6)
        return false;
    // Associate each observation with ONE closest projected edge. Near
    // a narrow face the old distance window could vote for two edges.
    for (auto ray : rays) {
        int a = -1, b = -1;
        double t = 0, nearest = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < hull.size(); ++i) {
            int u = hull[i], v = hull[(i+1) % hull.size()];
            cv::Point2f edge = uv[v] - uv[u];
            if (edge.dot(edge) < 1e-12)
                continue;
            double fraction = std::clamp((ray-uv[u]).dot(edge) / double(edge.dot(edge)), 0., 1.);
            auto diff = ray - (uv[u] + fraction * edge);
            if (diff.dot(diff) < nearest) {
                nearest = diff.dot(diff);
                a = u;
                b = v;
                t = fraction;
            }
        }
        if (a < 0 || t < .05 || t > .95)
            continue;
        Vec n = cv::normalize(corners[a].cross(corners[b]));
        // Perspective-correct interpolation along the 3D edge.
        double z = 1. / ((1-t)/corners[a][2] + t/corners[b][2]);
        double distance = n.dot(z * Vec(ray.x, ray.y, 1));
        if (std::abs(distance) > .025)
            continue;
        Vec point = z * ((1-t)*corners[a]/corners[a][2] + t*corners[b]/corners[b][2]);
        Vec spin = (point - pose.t).cross(n);
        Row6 row(spin[0], spin[1], spin[2], n[0], n[1], n[2]);
        double w = weight * .005 / std::max(.005, std::abs(distance));
        normal += row * row.t() * w;
        rhs += row * (w * distance);
    }
    return true;
}

// Point-to-plane ICP with analytic correspondences on the six known cube faces.
// A minimum-norm increment leaves unobserved tangential components at their contour seed.
static Pose refine(Pose p, const Observation &obs, const YAML::Node &cfg, bool robust = false,
                   const std::vector<cv::Point2f> &outline = {}, double edgeWeight = .6) {
    const double h = cfg["side_length_m"].as<double>() / 2;
    const double huber = cfg["plane_threshold_m"].as<double>();
    auto settings = cfg["registration"];
    auto limits = settings["distances_m"].as<std::vector<double>>();
    auto iterations = settings["iterations"].as<std::vector<int>>();
    // Once the unweighted solve establishes a basin, polish only at the fine scale.
    if (robust)
        iterations.back() = std::min(iterations.back(), 3);
    for (size_t level = robust ? limits.size() - 1 : 0; level < limits.size(); ++level)
        for (int iter = 0; iter < iterations.at(level); ++iter) {
            cv::Matx<double, 6, 6> normal = cv::Matx<double, 6, 6>::zeros();
            cv::Vec<double, 6> rhs{};
            int count = 0;
            for (size_t i = 0; i < obs.points.size(); ++i) {
                Vec point = obs.points[i];
                Vec local = p.r.t() * (point - p.t);
                int j = 0;
                for (int k = 1; k < 3; ++k)
                    if (std::abs(local[k]) > std::abs(local[j]))
                        j = k;
                Vec n = (local[j] > 0 ? 1. : -1.) * column(p.r, j);
                double residual = std::abs(local[j]) - h;
                if (std::abs(residual) > limits[level] || n.dot(point) >= 0)
                    continue;
                Vec spin = (point - p.t).cross(n);
                cv::Vec<double, 6> row(spin[0], spin[1], spin[2], n[0], n[1], n[2]);
                double w = 1.;
                if (robust) {
                    double incidence = -n.dot(point) / cv::norm(point);
                    w = obs.depth_weights[i] * std::clamp(incidence, .25, 1.);
                    if (std::abs(residual) > huber)
                        w *= huber / std::abs(residual);
                }
                normal += row * row.t() * w;
                rhs += row * (residual * w);
                ++count;
            }
            if (count < 40)
                break;
            if (!outline.empty() && !addSilhouette(p, 2*h, outline, edgeWeight * count / outline.size(), normal, rhs))
                break;
            cv::Vec<double, 6> step;
            if (!cv::solve(normal, rhs, step, cv::DECOMP_SVD) || cv::norm(step) > .15)
                break;
            Mat3 dr;
            cv::Rodrigues(Vec(step[0], step[1], step[2]), dr);
            p.r = dr * p.r;
            p.t += Vec(step[3], step[4], step[5]);
            if (cv::norm(step) < 1e-5)
                break;
        }
    return p;
}

// Point-to-plane ICP cannot constrain translation in a single plane or spin
// about its normal. Fit all four mask edges in metric plane coordinates.
static std::optional<Estimate> squareFace(const Frame &f, const Observation &o,
                                          const Plane &face, const YAML::Node &cfg) {
    const double side = cfg["side_length_m"].as<double>();
    const Vec n = face.normal;
    const Vec u = cv::normalize(n.cross(Vec(0, 1, 0))), v = n.cross(u);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(o.mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    if (contours.size() != 1 || contours.front().size() < 80)
        return {};
    std::vector<cv::Point2f> pixels, flat;
    for (auto pt : contours.front())
        pixels.emplace_back(pt);
    cv::undistortPoints(pixels, flat, f.K, f.distortion);
    for (auto &pt : flat) {
        Vec ray(pt.x, pt.y, 1);
        if (n.dot(ray) >= -.5)
            return {};
        Vec onPlane = ray * (n.dot(face.center) / n.dot(ray));
        pt = cv::Point2f(u.dot(onPlane), v.dot(onPlane));
    }
    auto rect = cv::minAreaRect(flat);
    const double tolerance = cfg["single_face"]["side_tolerance_m"].as<double>();
    if (std::abs(rect.size.width - side) > tolerance || std::abs(rect.size.height - side) > tolerance ||
        cv::contourArea(flat) < cfg["single_face"]["min_rectangle_fill"].as<double>() * rect.size.area())
        return {};
    // Optimize the two offsets and common angle, fixing the known edge length.
    // Exclude corner arcs and bound the influence of ragged mask boundaries.
    cv::Point2d center = rect.center;
    double angle = rect.angle * CV_PI / 180.;
    for (int iter = 0; iter < 4; ++iter) {
        cv::Point2d x(std::cos(angle), std::sin(angle)), y(-x.y, x.x);
        Mat3 normal = Mat3::zeros();
        Vec rhs{};
        int support[4]{};
        for (cv::Point2d pt : flat) {
            auto delta = pt - center;
            double a = delta.dot(x), b = delta.dot(y);
            if (std::min(std::abs(a), std::abs(b)) > .40 * side)
                continue;
            bool vertical = std::abs(a) >= std::abs(b);
            double gap = vertical ? a : b;
            double residual = gap - std::copysign(side / 2, gap);
            if (std::abs(residual) > tolerance)
                continue;
            ++support[2 * vertical + (gap > 0)];
            Vec row = vertical ? Vec(-x.x, -x.y, b) : Vec(-y.x, -y.y, -a);
            double w = .002 / std::max(.002, std::abs(residual));
            normal += row * row.t() * w;
            rhs -= row * (w * residual);
        }
        Vec step;
        if (*std::min_element(support, support + 4) < .1 * flat.size() ||
            !cv::solve(normal, rhs, step, cv::DECOMP_CHOLESKY))
            return {};
        center += cv::Point2d(step[0], step[1]);
        angle += step[2];
    }
    Vec x = std::cos(angle) * u + std::sin(angle) * v;
    Pose pose{axes(x, n.cross(x), n),
              center.x * u + center.y * v + (n.dot(face.center) - side / 2) * n};
    // Reject if the camera can see a second face of the proposed cube.
    if (std::max(std::abs(x.dot(pose.t)), std::abs(n.cross(x).dot(pose.t))) > side / 2)
        return {};
    auto q = validate(f, o, pose, cfg);
    if (!q || q->iou < .92 || q->support < .95 || q->rmse > cfg["single_face"]["plane_threshold_m"].as<double>())
        return {};
    return Estimate{pose, *q};
}

static std::optional<Estimate> baseEstimate(const Frame &f, const Observation &o, const YAML::Node &cfg) {
    auto faces = planes(o.points, cfg);
    if (faces.empty())
        return {};
    if (!o.depth_weights.empty() && !o.clipped && cfg["single_face"]["enabled"].as<bool>() &&
        faces.front().points.size() >= .97 * o.points.size() &&
        faces.front().normal.dot(cv::normalize(faces.front().center)) < -.94) {
        if (auto face = squareFace(f, o, faces.front(), cfg))
            return face;
    }
    // Seed the metric fit with the mask even before the depth-only
    // hypotheses pass validation. RGB edges remain independent of this fit.
    std::vector<cv::Point2f> outline;
    if (!o.clipped && !o.depth_weights.empty()) {
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(o.mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
        if (contours.size() == 1 && contours.front().size() >= 80) {
            std::vector<cv::Point2f> pixels;
            for (auto pt : contours.front())
                pixels.emplace_back(pt);
            cv::undistortPoints(pixels, outline, f.K, f.distortion);
        }
    }
    std::vector<Estimate> candidates;
    auto addCandidate = [&](const Pose &p) {
        auto q = validate(f, o, p, cfg);
        if (q && (!o.clipped || (q->iou >= .85 && q->rmse <= .012 && q->support >= .9)))
            candidates.push_back({p, *q});
    };
    auto consider = [&](const Pose &seed) {
        addCandidate(seed);
        const Pose depth = refine(seed, o, cfg);
        addCandidate(depth);
        if (outline.empty())
            return;
        // A depth-only step can slide tangentially along a dominant plane.
        // In that case start the joint solve from the original plane fit.
        const Pose &anchor = cv::norm(depth.t-seed.t) > .01 ? seed : depth;
        Pose joint = refine(anchor, o, cfg, true, outline, 1.);
        Vec delta;
        cv::Rodrigues(anchor.r.t() * joint.r, delta);
        if (cv::norm(delta) <= .09 && cv::norm(joint.t-anchor.t) <= .01)
            addCandidate(joint);
    };
    const double h = cfg["side_length_m"].as<double>() / 2;
    for (size_t i = 0; i < faces.size(); ++i) {
        auto &face = faces[i];
        Vec n = face.normal;
        Vec u = cv::normalize(n.cross(std::abs(n[0]) < .8 ? Vec(1, 0, 0) : Vec(0, 1, 0))), v = n.cross(u);
        std::vector<cv::Point2f> flat;
        for (Vec p : face.points)
            flat.emplace_back(p.dot(u), p.dot(v));
        auto rect = cv::minAreaRect(flat);
        double angle = rect.angle * CV_PI / 180.;
        Vec x = u * std::cos(angle) + v * std::sin(angle);
        Vec center = rect.center.x * u + rect.center.y * v + (n.dot(face.center) - h) * n;
        if (!o.clipped)
            consider({axes(x, n.cross(x), n), center});
        for (size_t j = i + 1; j < faces.size(); ++j) {
            Vec m = faces[j].normal;
            if (std::abs(n.dot(m)) > std::sin(cfg["orthogonality_tolerance_deg"].as<double>() * CV_PI / 180.))
                continue;
            m = cv::normalize(m - m.dot(n) * n);
            Vec k = n.cross(m);
            std::vector<double> heights;
            for (auto *which : {&face, &faces[j]})
                for (Vec p : which->points)
                    heights.push_back(k.dot(p));
            std::sort(heights.begin(), heights.end());
            size_t trim = heights.size() / 100;
            double mid = .5 * (heights[trim] + heights[heights.size() - 1 - trim]);
            bool thirdFace = false;
            for (const auto &third : faces)
                if (std::abs(k.dot(third.normal)) > .95) {
                    mid = k.dot(third.center) - std::copysign(h, k.dot(third.normal));
                    thirdFace = true;
                }
            // Without a third plane, require the visible span to constrain the last axis.
            if (o.clipped && !thirdFace &&
                std::abs(heights[heights.size()-1-trim] - heights[trim] - 2*h) > .010)
                continue;
            consider(
                {axes(n, m, k), (n.dot(face.center) - h) * n + (m.dot(faces[j].center) - h) * m + mid * k});
        }
    }
    auto best = selectGeometry(candidates, cfg);
    if (!best || o.depth_weights.empty())
        return best;
    auto improve = [&](Pose candidate, const Estimate *anchor) {
        auto q = validate(f, o, candidate, cfg);
        if (!q || q->score() <= best->quality.score() ||
            (o.clipped && (q->iou < .85 || q->rmse > .012 || q->support < .9)))
            return;
        if (anchor) {
            Vec delta;
            cv::Rodrigues(anchor->pose.r.t() * candidate.r, delta);
            // Do not trade a stationary-eligible depth fit for a larger IoU.
            double stationary = cfg["tracking"]["stationary"]["max_depth_change_m"].as<double>();
            if (q->iou <= best->quality.iou || q->rmse > anchor->quality.rmse + .0005 ||
                (anchor->quality.rmse <= stationary && q->rmse > stationary) ||
                cv::norm(delta) > .09 || cv::norm(candidate.t - anchor->pose.t) > .01)
                return;
        } else if (q->rmse >= best->quality.rmse)
            return;
        Pose original = best->pose, check = candidate;
        if (orient(original, o, cfg, nullptr, best->quality.iou) &&
            (!orient(check, o, cfg, nullptr, q->iou) || column(original.r, 2).dot(column(check.r, 2)) < .99))
            return;
        best = Estimate{candidate, *q};
    };
    improve(refine(best->pose, o, cfg, true), nullptr);
    Vec eye = -(best->pose.r.t() * best->pose.t);
    int visible = 0;
    for (double coord : eye.val)
        visible += std::abs(coord) > h;
    if (!outline.empty() && visible >= 2 && best->quality.iou < .98) {
        // Test smaller steps against the same original depth budget.
        const Estimate anchor = *best;
        const Pose target = refine(anchor.pose, o, cfg, true, outline);
        Vec delta;
        cv::Rodrigues(anchor.pose.r.t() * target.r, delta);
        for (double fraction : {1., .5, .25}) {
            Mat3 dr;
            cv::Rodrigues(fraction * delta, dr);
            improve({anchor.pose.r * dr, anchor.pose.t + fraction * (target.t - anchor.pose.t)}, &anchor);
        }
    }
    return best;
}

// Measure the fitted RGB lines against the projected silhouette in pixels.
// The pose update itself works in undistorted rays and metric camera coordinates.
static double edgeError(const Frame &f, const Pose &p, double side, const std::vector<cv::Point2f> &pixels) {
    std::vector<cv::Point2f> corners, hull;
    for (auto pt : project(f, p, side))
        corners.emplace_back(pt);
    cv::convexHull(corners, hull);
    double sum = 0;
    for (auto pt : pixels)
        sum += std::abs(cv::pointPolygonTest(hull, pt, true));
    return sum / pixels.size();
}

std::optional<Estimate> estimate(const Frame &f, const Observation &o, const YAML::Node &cfg) {
    auto base = baseEstimate(f, o, cfg);
    if (!base || o.clipped || o.rgb_support <= 0 || o.depth_weights.empty())
        return base;
    const double side = cfg["side_length_m"].as<double>();
    std::vector<cv::Point2f> pixels, rays;
    for (size_t i = 0; i < o.image_outline.size(); ++i) {
        cv::Point2f a = o.image_outline[i], b = o.image_outline[(i+1) % o.image_outline.size()];
        const int samples = std::max(3, int(cv::norm(b-a) / 4));
        for (int j = 0; j < samples; ++j)
            pixels.push_back(a + (b-a)*((j+.5)/samples));
    }
    const Pose &seed = base->pose;
    double bestError = edgeError(f, seed, side, pixels);
    if (bestError < .6)
        return base;
    cv::undistortPoints(pixels, rays, f.K, f.distortion);
    const double weight = o.rgb_support * (o.image_outline.size() == 4 ? .85 : .55) *
                          std::clamp(base->quality.rmse / .006, .7, 1.5);
    const Pose target = refine(seed, o, cfg, true, rays, weight);
    Vec delta;
    cv::Rodrigues(target.r * seed.r.t(), delta);
    const double stationary = cfg["tracking"]["stationary"]["max_depth_change_m"].as<double>();
    const double tracking = cfg["tracking"]["max_depth_rmse_m"].as<double>();
    auto best = base;
    for (double fraction : {1., .5, .25}) {
        if (fraction * cv::norm(delta) > .055 || fraction * cv::norm(target.t - seed.t) > .008)
            continue;
        Mat3 step;
        cv::Rodrigues(delta * fraction, step);
        Pose candidate{step * seed.r, seed.t + fraction * (target.t - seed.t)};
        auto q = validate(f, o, candidate, cfg);
        if (!q || q->iou < base->quality.iou - .003 || q->rmse > base->quality.rmse + .0005 ||
            (base->quality.rmse <= stationary && q->rmse > stationary) ||
            (base->quality.rmse <= tracking && q->rmse > tracking))
            continue;
        double error = edgeError(f, candidate, side, pixels);
        if (error + .1 >= bestError)
            continue;
        Pose original = seed, check = candidate;
        if (orient(original, o, cfg, nullptr, base->quality.iou) &&
            (!orient(check, o, cfg, nullptr, q->iou) || column(original.r, 2).dot(column(check.r, 2)) < .99))
            continue;
        best = Estimate{candidate, *q, Estimate::Input{seed, base->quality}};
        bestError = error;
    }
    return best;
}
