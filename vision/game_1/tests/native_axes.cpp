#include "pose.hpp"
#include "turn_prediction.hpp"
#include <iostream>

int main(int argc, char **argv) {
    if (argc != 2)
        return 2;
    auto cfg = YAML::LoadFile(argv[1]);
    Pose previous;
    Mat3 initial = axes(Vec(0, 0, -1), Vec(1, 0, 0), Vec(0, -1, 0));
    for (int degrees = 0; degrees <= 90; degrees += 10) {
        Mat3 spin, relabel;
        cv::Rodrigues(Vec(0, 0, degrees * CV_PI / 180), spin);
        cv::Rodrigues(Vec(0, 0, (degrees / 10 % 4) * CV_PI / 2), relabel);
        Mat3 truth = initial * spin;
        Pose current{truth * relabel, Vec(0, 0, 1)};
        Observation obs;
        for (int x = -5; x <= 5; ++x)
            for (int y = -5; y <= 5; ++y)
                for (int color : {-1, 1}) {
                    obs.points.push_back(current.t + truth * Vec(x * .02, y * .02, color * .08));
                    obs.colors.push_back(color);
                }
        if (!orient(current, obs, cfg, degrees ? &previous : nullptr, 1.) ||
            cv::norm(current.r - truth) > 1e-7) {
            std::cerr << "Axis discontinuity at " << degrees << " degrees\n";
            return 1;
        }
        previous = current;
    }
    // Two 20 degree steps at 40 ms, followed by a 100 ms frame interval.
    // Nearest-side alone aliases the true +50 degree step to -40.
    for (int sign : {-1, 1}) {
        TurnHistory a{0, "camera"}, b{40, "camera"}, c{80, "camera"}, d{180, "camera"};
        double step = sign * 20 * CV_PI / 180;
        b.update(a, step);
        c.update(b, step);
        auto anchor = c.predict(previous, d);
        if (!anchor || b.predict(previous, c) || c.predict(previous, {180, "other"}) ||
            c.predict(previous, {80, "camera"}) || c.predict(previous, {300, "camera"}))
            return 3;
        Mat3 spin;
        cv::Rodrigues(Vec(0, 0, 2.5 * step), spin);
        Pose truth{previous.r * spin, previous.t}, current = truth;
        Observation obs;
        for (int i = -5; i <= 5; ++i)
            for (int j = -5; j <= 5; ++j)
                for (int color : {-1, 1}) {
                    obs.points.push_back(truth.t + truth.r * Vec(.02*i, .02*j, color*.08));
                    obs.colors.push_back(color);
                }
        Pose nearest = truth;
        if (!orient(nearest, obs, cfg, &previous, 1) || cv::norm(nearest.r - truth.r) < 1 ||
            !orient(current, obs, cfg, &*anchor, 1) || cv::norm(current.r - truth.r) > 1e-7)
            return 4;
        Pose stopped = previous;
        if (!orient(stopped, obs, cfg, &*anchor, 1) || cv::norm(stopped.r - previous.r) > 1e-7)
            return 5;
    }
    // A pure color seam must not lose weight. A depth jump at that pixel must.
    Frame f;
    f.K = Mat3(100,0,16, 0,100,16, 0,0,1);
    f.color = cv::Mat(32,32,CV_8UC3,cv::Scalar(0,0,255));
    f.color.colRange(16,32).setTo(cv::Scalar(255,0,0));
    f.depth = cv::Mat(32,32,CV_32F,cv::Scalar(1));
    cv::Mat mask = cv::Mat::zeros(32,32,CV_8U);
    mask(cv::Rect(2,2,28,28)).setTo(255);
    cfg["weighted_icp"] = true;
    for (bool jump : {false, true}) {
        if (jump)
            f.depth.at<float>(16,16) = 1.05f;
        auto o = observe(f, mask, cfg);
        if (!o || o->depth_weights.size() != o->points.size())
            return 6;
        bool found = false;
        for (size_t i = 0; i < o->points.size(); ++i)
            if (std::hypot(o->points[i][0], o->points[i][1]) < 1e-7) {
                found = true;
                if (jump ? o->depth_weights[i] > .3 : o->depth_weights[i] < .99)
                    return 7;
            }
        if (!found)
            return 8;
    }
    // The top plane is seen nearly edge-on. A large optical-Z error there
    // can still mean a small point-to-plane error. A front-face error cannot.
    f.K = Mat3(420,0,160, 0,420,70, 0,0,1);
    Pose cube{Mat3::eye(), Vec(0,.18,.85)};
    std::vector<cv::Point> uv, hull;
    for (auto pt : project(f,cube,.2)) uv.push_back(pt);
    cv::convexHull(uv,hull);
    Observation view;
    view.mask = cv::Mat::zeros(240,320,CV_8U);
    cv::fillConvexPoly(view.mask,hull,255);
    for (int y = 0; y < 240; y += 2)
        for (int x = 0; x < 320; x += 2) {
            Vec ray((x-160)/420., (y-70)/420., 1);
            double z = rayDepth(-cube.t, ray, .1);
            if (z <= 0) continue;
            view.points.push_back(ray * (z + (z > .751 ? .085 : 0)));
            view.near_boundary.push_back(false);
        }
    auto checked = validate(f,view,cube,cfg);
    if (!checked || checked->rmse <= .018 || checked->gateRmse() > .008 ||
        checked->limited_edge_points != 0)
        return 9;
    // A wrong center, an incomplete mask or a non-YOLO solve cannot use this exception.
    if (validate(f,view,{cube.r,cube.t+Vec(0,0,.025)},cfg))
        return 10;
    view.clipped = true;
    if (validate(f,view,cube,cfg)) return 11;
    view.clipped = false;
    view.near_boundary.clear();
    if (validate(f,view,cube,cfg)) return 12;
    return 0;
}
