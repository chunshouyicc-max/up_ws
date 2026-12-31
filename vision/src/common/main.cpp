#include "detector.hpp"
#include "latest_capture.hpp"
#include "turn_prediction.hpp"
#include <nlohmann/json.hpp>
#include <librealsense2/rs.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgcodecs.hpp>
#include <fstream>
#include <chrono>
#include <iostream>
#include <numeric>
#include <ctime>

namespace fs = std::filesystem;
using Json = nlohmann::json;
using Clock = std::chrono::steady_clock;

static double rotationDifferenceDegrees(const Mat3 &a, const Mat3 &b) {
    double cosine = (cv::trace(a.t() * b) - 1.) / 2.;
    return std::acos(std::clamp(cosine, -1., 1.)) * 180. / CV_PI;
}

// Compare cube geometry across all 24 equivalent axis assignments.
static double cubeRotationDifference(const Mat3 &a, const Mat3 &b) {
    double best = 180.;
    for (int i = 0; i < 3; ++i)
        for (int j = 0; j < 3; ++j) {
            if (i == j) continue;
            for (int sx : {-1, 1})
                for (int sz : {-1, 1}) {
                    Vec x = sx * column(a, i), z = sz * column(a, j);
                    best = std::min(best, rotationDifferenceDegrees(axes(x, z.cross(x), z), b));
                }
        }
    return best;
}

static Json cpuTelemetry() {
    static Json cached = {{"process_percent", nullptr}};
    static Clock::time_point previousWall;
    static Clock::time_point next;
    static double previousCpu = 0.;
    const auto now = Clock::now();
    if (now < next) return cached;
    next = now + std::chrono::seconds(1);
    timespec cpuTime{};
    if (clock_gettime(CLOCK_PROCESS_CPUTIME_ID, &cpuTime) != 0) {
        cached["process_percent"] = nullptr;
        previousWall = {};
        return cached;
    }
    // Process CPU time sums user and kernel execution across all process threads.
    const double cpuSeconds = cpuTime.tv_sec + cpuTime.tv_nsec * 1e-9;
    if (previousWall != Clock::time_point{}) {
        const double elapsed = std::chrono::duration<double>(now - previousWall).count();
        cached["process_percent"] = 100. * (cpuSeconds - previousCpu) / elapsed;
    }
    previousWall = now;
    previousCpu = cpuSeconds;
    return cached;
}

struct Options {
    std::string source = "camera", model = "yolo";
    fs::path root = GAME_ROOT, input, mask;
    bool headless = false;
    int view = 2;
    double duration = 0;
};

static Json lastDiagnosticResult;
static std::vector<Detection> lastDiagnosticMasks;
static cv::Mat lastDiagnosticDisplay;

static Json sensorTimes(const Frame &f) {
    if (f.color_domain.empty() || f.depth_domain.empty())
        return nullptr;
    Json times = {{"color_ms", f.color_ms}, {"depth_ms", f.depth_ms},
                  {"color_domain", f.color_domain}, {"depth_domain", f.depth_domain},
                  {"color_minus_depth_ms", nullptr}};
    if (f.color_domain == f.depth_domain)
        times["color_minus_depth_ms"] = f.color_ms - f.depth_ms;
    return times;
}

static void saveDiagnosticFrame(const Frame &frame, const Options &options) {
    auto stamp = std::chrono::system_clock::now().time_since_epoch().count();
    auto folder = options.root / "outputs" / ("diagnostic_" + std::to_string(stamp));
    fs::create_directories(folder);
    cv::Mat depth;
    frame.depth.convertTo(depth, CV_16U, 1000.);
    if (!cv::imwrite((folder / "rgb.png").string(), frame.color) ||
        !cv::imwrite((folder / "depth.png").string(), depth) ||
        !cv::imwrite((folder / "depth_m.tiff").string(), frame.depth) ||
        !cv::imwrite((folder / "overlay.png").string(), lastDiagnosticDisplay))
        throw std::runtime_error("failed to save diagnostic image");
    for (size_t i = 0; i < lastDiagnosticMasks.size(); ++i)
        if (!cv::imwrite((folder / ("mask_" + std::to_string(i) + ".png")).string(),
                         lastDiagnosticMasks[i].mask))
            throw std::runtime_error("failed to save diagnostic mask");
    Json metadata = {{"frame_id", frame.id}, {"depth_aligned_to", "color"},
        {"depth_unit", "meters"}, {"depth_file", "depth_m.tiff"},
        {"color_intrinsics", {{"width", frame.color.cols}, {"height", frame.color.rows},
            {"fx", frame.K(0,0)}, {"fy", frame.K(1,1)}, {"cx", frame.K(0,2)}, {"cy", frame.K(1,2)},
            {"coefficients", std::vector<double>(frame.distortion.val, frame.distortion.val+5)},
            {"distortion_model", "brown_conrady"}}}};
    metadata["camera_serial"] = frame.serial;
    if (!frame.color_domain.empty())
        metadata["sensor_times"] = sensorTimes(frame);
    std::ofstream metaFile(folder / "result.json"), poseFile(folder / "poses.json");
    metaFile << metadata.dump(2); poseFile << lastDiagnosticResult.dump(2);
    metaFile.flush(); poseFile.flush();
    if (!metaFile || !poseFile) throw std::runtime_error("failed to save diagnostic metadata");
    std::cerr << "Saved diagnostic RGB-D and masks to " << folder << std::endl;
}

static void calibration(Frame &f, const Json &intr) {
    if (f.color.cols != intr.at("width") || f.color.rows != intr.at("height"))
        throw std::runtime_error("color calibration size mismatch");
    f.K = Mat3(intr.at("fx"), 0, intr.at("cx"), 0, intr.at("fy"), intr.at("cy"), 0, 0, 1);
    if (!cv::checkRange(cv::Mat(f.K)) || f.K(0, 0) <= 0 || f.K(1, 1) <= 0)
        throw std::runtime_error("invalid camera intrinsics");
    auto d = intr.value("coefficients", std::vector<double>(5, 0));
    if (d.size() != 5)
        throw std::runtime_error("expected five Brown coefficients");
    std::copy(d.begin(), d.end(), f.distortion.val);
    auto model = intr.value("distortion_model", std::string("none"));
    if (model.find("none") == std::string::npos && model.find("brown_conrady") == std::string::npos)
        throw std::runtime_error("unsupported camera distortion model");
    if ((model.find("inverse") != std::string::npos || model.find("modified") != std::string::npos) &&
        cv::norm(f.distortion) > 1e-12)
        throw std::runtime_error("nonzero inverse/modified Brown requires rectification");
}
static Frame replay(const fs::path &folder, bool timed) {
    Frame f;
    auto m = Json::parse(std::ifstream(folder / "result.json"));
    f.color = cv::imread((folder / "rgb.png").string());
    auto depth = cv::imread((folder / m.value("depth_file", std::string("depth.png"))).string(), cv::IMREAD_UNCHANGED);
    if (f.color.empty() || f.color.size() != depth.size() || depth.channels() != 1 ||
        m.at("depth_aligned_to") != "color")
        throw std::runtime_error("expected aligned RGB-D images of identical size");
    f.serial = m.value("camera_serial", "");
    calibration(f, m.at("color_intrinsics"));
    double scale = 1;
    if (m.at("depth_unit") == "raw")
        scale = m.at("depth_scale_m_per_unit");
    else if (m.at("depth_unit") != "meters")
        throw std::runtime_error("unknown depth unit");
    if (!std::isfinite(scale) || scale <= 0)
        throw std::runtime_error("invalid depth scale");
    depth.convertTo(f.depth, CV_32F, scale);
    if (timed && m.contains("sensor_times") && m["sensor_times"].is_object()) {
        auto &t = m["sensor_times"];
        f.color_ms = t.at("color_ms");
        f.depth_ms = t.at("depth_ms");
        f.color_domain = t.at("color_domain");
        f.depth_domain = t.at("depth_domain");
    }
    f.id = m.value("frame_id", uint64_t(0));
    return f;
}
class Camera {
    rs2::context context;
    rs2::pipeline pipe{context};
    rs2::align align{RS2_STREAM_COLOR};
    std::string serial;
    int fps;
    void start() {
        rs2::config config;
        config.enable_device(serial);
        config.enable_stream(RS2_STREAM_COLOR, 640, 480, RS2_FORMAT_BGR8, fps);
        config.enable_stream(RS2_STREAM_DEPTH, 640, 480, RS2_FORMAT_Z16, fps);
        pipe.start(config);
    }

  public:
    explicit Camera(int requested) : fps(requested) {
        for (auto device : context.query_devices()) {
            if (std::string(device.get_info(RS2_CAMERA_INFO_NAME)).find("D435") == std::string::npos)
                continue;
            serial = device.get_info(RS2_CAMERA_INFO_SERIAL_NUMBER);
            if (std::string(device.get_info(RS2_CAMERA_INFO_USB_TYPE_DESCRIPTOR)).front() == '2')
                fps = 15;
            start();
            return;
        }
        throw std::runtime_error("D435/D435i not detected");
    }
    Frame read(bool timed = false) {
        rs2::frameset frames;
        if (!pipe.try_wait_for_frames(&frames, 3000)) {
            pipe.stop();
            start();
            if (!pipe.try_wait_for_frames(&frames, 3000))
                throw std::runtime_error("no RGB-D frames after camera restart");
        }
        Frame f;
        f.serial = serial;
        if (timed) {
            f.received = Clock::now();
            f.host_unix_ms = std::chrono::duration<double, std::milli>(
                std::chrono::system_clock::now().time_since_epoch()).count();
            auto rgb = frames.get_color_frame();
            auto z = frames.get_depth_frame();
            if (!rgb || !z)
                throw std::runtime_error("incomplete raw RGB-D frame");
            f.color_ms = rgb.get_timestamp();
            f.depth_ms = z.get_timestamp();
            f.color_domain = rs2_timestamp_domain_to_string(rgb.get_frame_timestamp_domain());
            f.depth_domain = rs2_timestamp_domain_to_string(z.get_frame_timestamp_domain());
        }
        auto pair = align.process(frames).as<rs2::frameset>();
        auto color = pair.get_color_frame();
        auto depth = pair.get_depth_frame();
        if (!color || !depth)
            throw std::runtime_error("incomplete aligned RGB-D frame");
        auto intr = color.get_profile().as<rs2::video_stream_profile>().get_intrinsics();
        f.color = cv::Mat(color.get_height(), color.get_width(), CV_8UC3,
                          const_cast<void *>(color.get_data()), color.get_stride_in_bytes())
                      .clone();
        cv::Mat raw(depth.get_height(), depth.get_width(), CV_16U, const_cast<void *>(depth.get_data()),
                    depth.get_stride_in_bytes());
        raw.convertTo(f.depth, CV_32F, depth.get_units());
        if (intr.model != RS2_DISTORTION_NONE && intr.model != RS2_DISTORTION_BROWN_CONRADY &&
            intr.model != RS2_DISTORTION_INVERSE_BROWN_CONRADY &&
            intr.model != RS2_DISTORTION_MODIFIED_BROWN_CONRADY)
            throw std::runtime_error("unsupported D435 distortion");
        calibration(f, {{"width", intr.width},
                        {"height", intr.height},
                        {"fx", intr.fx},
                        {"fy", intr.fy},
                        {"cx", intr.ppx},
                        {"cy", intr.ppy},
                        {"coefficients", std::vector<float>(intr.coeffs, intr.coeffs + 5)},
                        {"distortion_model", intr.model == RS2_DISTORTION_BROWN_CONRADY ? "brown_conrady"
                                             : intr.model == RS2_DISTORTION_NONE ? "none"
                                                                                 : "inverse_brown_conrady"}});
        f.id = color.get_frame_number();
        return f;
    }
};

// RGB-D recovery for frames where the neural model misses a bicolored cube.
// These proposals still need a current-frame geometry and color check.
static std::vector<Detection> colorProposals(const Frame &f, const YAML::Node &cfg, int limit) {
    cv::Mat hsv, redLow, redHigh, blue, mask;
    cv::cvtColor(f.color, hsv, cv::COLOR_BGR2HSV);
    cv::inRange(hsv, cv::Scalar(0, 71, 46), cv::Scalar(11, 255, 255), redLow);
    cv::inRange(hsv, cv::Scalar(169, 71, 46), cv::Scalar(179, 255, 255), redHigh);
    cv::inRange(hsv, cv::Scalar(91, 71, 41), cv::Scalar(134, 255, 255), blue);
    mask = redLow | redHigh | blue;
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, cv::Mat::ones(3, 3, CV_8U));
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, cv::Mat::ones(5, 5, CV_8U));
    cv::Mat labels, stats, centers;
    int count = cv::connectedComponentsWithStats(mask, labels, stats, centers);
    std::vector<int> ids(count - 1);
    std::iota(ids.begin(), ids.end(), 1);
    std::sort(ids.begin(), ids.end(), [&](int a, int b) {
        return stats.at<int>(a, cv::CC_STAT_AREA) > stats.at<int>(b, cv::CC_STAT_AREA);
    });
    std::vector<Detection> results;
    double side = cfg["side_length_m"].as<double>();
    auto range = cfg["depth_range_m"].as<std::vector<double>>();
    for (int id : ids) {
        int area = stats.at<int>(id, cv::CC_STAT_AREA);
        if (area < cfg["min_points"].as<int>())
            break;
        cv::Rect box(stats.at<int>(id, 0), stats.at<int>(id, 1), stats.at<int>(id, 2), stats.at<int>(id, 3));
        if (area < .48 * box.area())
            continue;
        std::vector<float> depths;
        for (int y = box.y; y < box.br().y; y += 2)
            for (int x = box.x; x < box.br().x; x += 2) {
                float z = f.depth.at<float>(y, x);
                if (labels.at<int>(y, x) == id && z > range[0] && z < range[1])
                    depths.push_back(z);
            }
        if (depths.size() < cfg["min_points"].as<size_t>() / 4)
            continue;
        auto mid = depths.begin() + depths.size() / 2;
        std::nth_element(depths.begin(), mid, depths.end());
        double w = box.width * (*mid) / f.K(0, 0), h = box.height * (*mid) / f.K(1, 1);
        if (std::min(w, h) < .65 * side || std::max(w, h) > 2.1 * side)
            continue;
        results.push_back({labels == id, 0});
        if (int(results.size()) >= limit)
            break;
    }
    return results;
}

// Display only. Fit straight silhouette edges near the current mask. Reject
// unsupported lines instead of extrapolating through occluders or the image edge.
static std::vector<cv::Point> imageOutline(const cv::Mat &bgr, Observation &o) {
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(o.mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
    if (contours.empty())
        return {};
    auto &boundary = *std::max_element(contours.begin(), contours.end(), [](const auto &a, const auto &b) {
        return cv::contourArea(a) < cv::contourArea(b);
    });
    std::vector<cv::Point> coarse, fitted;
    double perimeter = cv::arcLength(boundary, true);
    cv::approxPolyDP(boundary, coarse, std::clamp(.010 * perimeter, 1.5, 11.), true);
    // A lightly simplified mask preserves visible notches when a straight
    // edge is not measurable. Never use the projected cube as a fallback.
    std::vector<cv::Point> fallback;
    cv::approxPolyDP(boundary, fallback, 1.5, true);
    // Prefer straight mask edges to a stair-step outline when RGB line
    // intersections are ill-conditioned on a very narrow visible side.
    if (!o.clipped && coarse.size() >= 4 && coarse.size() <= 6 && cv::isContourConvex(coarse)) {
        cv::Mat polygon = cv::Mat::zeros(o.mask.size(), CV_8U);
        cv::fillConvexPoly(polygon, coarse, 255);
        if (cv::countNonZero(polygon & o.mask) >= .97 * cv::countNonZero(polygon | o.mask))
            fallback = coarse;
    }
    if (o.clipped || coarse.size() < 4 || coarse.size() > 6 || !cv::isContourConvex(coarse))
        return fallback;
    double support = 1.;
    std::vector<cv::Vec4f> lines;
    const cv::Rect image(cv::Point(), bgr.size());
    for (size_t i = 0; i < coarse.size(); ++i) {
        cv::Point2f a = coarse[i], b = coarse[(i + 1) % coarse.size()];
        float length = cv::norm(b - a);
        if (length < 12)
            return fallback;
        cv::Point2f tangent = (b - a) / length, normal(-tangent.y, tangent.x);
        std::vector<cv::Point2f> samples;
        for (float along = .1f * length; along < .9f * length; along += 2) {
            auto point = a + tangent * along;
            double best = 24;
            int offset = 0;
            for (int k = -5; k <= 5; ++k) {
                cv::Point lo = point + normal * (k - 1), hi = point + normal * (k + 1);
                if (!image.contains(lo) || !image.contains(hi))
                    continue;
                cv::Vec3f left = bgr.at<cv::Vec3b>(lo), right = bgr.at<cv::Vec3b>(hi);
                double score = cv::norm(left - right) / (1 + .06 * k * k);
                if (score > best) {
                    best = score;
                    offset = k;
                }
            }
            if (best > 24)
                samples.push_back(point + normal * offset);
        }
        if (samples.size() < .20 * length)
            return fallback;
        cv::Vec4f line;
        cv::fitLine(samples, line, cv::DIST_HUBER, 1.5, .01, .01);
        // Only count gradients lying on the fitted edge. Background texture
        // and a few isolated samples must not drive the pose.
        int inliers = 0;
        for (auto pt : samples)
            inliers += std::abs((pt.x-line[2])*line[1] - (pt.y-line[3])*line[0]) < 1.75;
        support = std::min(support, inliers / (.4 * length));
        lines.push_back(line);
    }
    for (size_t i = 0; i < lines.size(); ++i) {
        auto a = lines[(i + lines.size() - 1) % lines.size()], b = lines[i];
        cv::Point2f v(a[0], a[1]), w(b[0], b[1]), x(a[2], a[3]), y(b[2], b[3]);
        if (std::abs(v.cross(w)) < .12)
            return fallback;
        cv::Point corner = x + v * ((y - x).cross(w) / v.cross(w));
        if (!image.contains(corner) || cv::norm(corner - coarse[i]) > 10.)
            return fallback;
        fitted.push_back(corner);
    }
    if (!cv::isContourConvex(fitted))
        return fallback;
    cv::Mat polygon = cv::Mat::zeros(o.mask.size(), CV_8U);
    cv::fillConvexPoly(polygon, fitted, 255);
    if (cv::countNonZero(polygon & o.mask) < .95 * cv::countNonZero(polygon | o.mask))
        return fallback;
    if (support >= .45)
        o.rgb_support = support;
    return fitted;
}

// OpenCV accepts only integer stroke widths. Blend the two neighbouring
// display widths once per outline, keeping the 1 px hidden edges unchanged.
static void drawWhiteEdges(cv::Mat &canvas, const std::vector<std::vector<cv::Point>> &edges) {
    cv::Rect roi;
    for (const auto &edge : edges)
        roi |= cv::boundingRect(edge);
    roi = (roi + cv::Size(6, 6) - cv::Point(3, 3)) & cv::Rect({}, canvas.size());
    if (edges.empty() || roi.empty())
        return;
    cv::Mat thin = canvas(roi), thick = thin.clone();
    for (const auto &edge : edges) {
        cv::line(thin, edge[0]-roi.tl(), edge[1]-roi.tl(), cv::Scalar::all(255), 1, cv::LINE_AA);
        cv::line(thick, edge[0]-roi.tl(), edge[1]-roi.tl(), cv::Scalar::all(255), 2, cv::LINE_AA);
    }
    cv::addWeighted(thin, .25, thick, .75, 0., thin);
}

struct Reference {
    Pose pose;
    cv::Mat mask;
    Clock::time_point time;
    Clock::time_point last_full;
    Clock::time_point stable_since;
    Pose stable_pose;
    cv::Mat stable_mask;
    cv::Mat stable_depth;
    double turn;
    bool locked;
    TurnHistory motion;
    bool moving = false;
};
// Compare against the fixed anchor, not just the preceding frame. This
// catches cumulative motion even if a grazing face has weak optical depth.
static bool stationaryDepth(const Frame &f, const Observation &observation,
                            const Reference &ref, double limit, bool checkDrift) {
    std::vector<float> changes;
    int sampled = 0;
    for (int y = 0; y < f.depth.rows; y += 4)
        for (int x = 0; x < f.depth.cols; x += 4) {
            if (!ref.stable_mask.at<uchar>(y,x)) continue;
            ++sampled;
            float before = ref.stable_depth.at<float>(y,x);
            float now = f.depth.at<float>(y,x);
            if (observation.mask.at<uchar>(y,x) && before > .15f && now > .15f &&
                std::isfinite(before) && std::isfinite(now))
                changes.push_back(before - now);
        }
    bool depth_stable = changes.size() >= .8 * sampled && !changes.empty();
    if (depth_stable) {
        if (checkDrift) {
            auto mid = changes.begin() + changes.size()/2;
            std::nth_element(changes.begin(), mid, changes.end());
            if (std::abs(*mid) > .5 * limit)
                return false;
        }
        for (float &value : changes) value = std::abs(value);
        auto percentile = changes.begin() + (changes.size() * 8 / 10);
        std::nth_element(changes.begin(), percentile, changes.end());
        depth_stable = *percentile <= limit;
    }
    return depth_stable;
}

static void process(const Frame &f, const Options &opt, const YAML::Node &cfg, Detector *detector,
                    std::vector<Reference> &previous,
                    cv::Mat *replayComparison = nullptr) {
    auto start = Clock::now();
    const bool yolo = opt.model == "yolo" && std::string(ROUTE) == "registration";
    std::vector<Detection> masks;
    // Keep the comparison anchored at the last inference to detect slow drift.
    static std::vector<Detection> cachedMasks;
    static cv::Mat inferenceColor, inferenceDepth;
    static Clock::time_point lastInference;
    const bool hasRecentLock = std::any_of(previous.begin(), previous.end(), [&](const Reference &r) {
        return r.locked && std::chrono::duration<double>(start - r.time).count() <= .5;
    });
    const double lockedHz = cfg["locked_inference_hz"].as<double>(0.);
    bool reuse = detector && hasRecentLock && lockedHz > 0 && !previous.empty() && !cachedMasks.empty() &&
                 std::all_of(previous.begin(), previous.end(), [&](const Reference &r) {
                     return r.locked || std::chrono::duration<double>(start - r.time).count() > .5;
                 }) &&
                 std::chrono::duration<double>(start - lastInference).count() < 1. / lockedHz &&
                 inferenceColor.size() == f.color.size();
    if (reuse) {
        for (const auto &detection : cachedMasks) {
            cv::Rect roi = cv::boundingRect(detection.mask);
            cv::Mat difference;
            cv::absdiff(f.color(roi), inferenceColor(roi), difference);
            auto mean = cv::mean(difference);
            if (std::max({mean[0], mean[1], mean[2]}) > 8.) {
                reuse = false;
                break;
            }
            cv::Mat interior;
            cv::erode(detection.mask, interior, cv::Mat::ones(3, 3, CV_8U));
            int samples = 0, changed = 0;
            for (int y = roi.y; y < roi.br().y; y += 4)
                for (int x = roi.x; x < roi.br().x; x += 4) {
                    if (!interior.at<uchar>(y,x)) continue;
                    float before = inferenceDepth.at<float>(y,x), now = f.depth.at<float>(y,x);
                    bool validBefore = std::isfinite(before) && before > .15f;
                    bool validNow = std::isfinite(now) && now > .15f;
                    changed += validBefore != validNow ||
                               (validBefore && validNow && std::abs(before-now) > .008f);
                    ++samples;
                }
            if (!samples || changed > .1 * samples) {
                reuse = false;
                break;
            }
        }
    }
    if (detector) {
        if (reuse)
            masks = cachedMasks;
        else {
            masks = detector->predict(f.color);
            if (lockedHz > 0) {
                cachedMasks = masks;
                inferenceColor = f.color.clone();
                inferenceDepth = f.depth.clone();
                lastInference = start;
            }
        }
    } else {
        auto mask = cv::imread(opt.mask.string(), cv::IMREAD_GRAYSCALE);
        if (mask.empty() || mask.size() != f.color.size())
            throw std::runtime_error("invalid replay mask");
        masks.push_back({mask > 0, 1});
    }
    auto segmented = Clock::now();
    Json poses = Json::array();
    cv::Mat display;
    if (!opt.headless)
        display = f.color.clone();
    if (!display.empty() && opt.model == "yolo" && std::string(ROUTE) == "registration") {
        cv::Mat combined = cv::Mat::zeros(display.size(), CV_8U);
        for (const auto &detection : masks)
            combined |= detection.mask;
        cv::Mat tint(display.size(), display.type(), cv::Scalar(180, 230, 30)), blended;
        cv::addWeighted(display, .80, tint, .20, 0., blended);
        blended.copyTo(display, combined);
        std::vector<std::vector<cv::Point>> contours;
        cv::findContours(combined.clone(), contours, cv::RETR_LIST, cv::CHAIN_APPROX_SIMPLE);
        cv::drawContours(display, contours, -1, cv::Scalar(180, 230, 30), 1);
    }
    if (replayComparison)
        *replayComparison = display.clone();
    double side = cfg["side_length_m"].as<double>();
    std::vector<Reference> current;
    std::vector<bool> used(previous.size(), false);
    std::vector<cv::Mat> solvedMasks;
    auto evaluate = [&](const Detection &detection, bool recovered) {
        auto observation = observe(f, detection.mask, cfg);
        if (!observation)
            return;
        if (yolo)
            observation->image_outline = imageOutline(f.color, *observation);
        std::optional<Estimate> solution;
        Clock::time_point last_full = start;
        std::optional<Estimate> checkedPrior;
        Clock::time_point priorFull;
        // A stationary seed is only reused after validating current mask and depth.
        // A full solve is periodically required even when the target is stationary.
        if (opt.source == "camera" && !observation->clipped) {
            const auto tracking = cfg["tracking"];
            const auto stationary = tracking["stationary"];
            if (tracking["enabled"].as<bool>() && stationary["enabled"].as<bool>()) {
                for (size_t i = 0; i < previous.size(); ++i) {
                    const auto &old = previous[i];
                    const double age = std::chrono::duration<double>(start - old.time).count();
                    const double fullAge = std::chrono::duration<double>(start - old.last_full).count();
                    const double refresh = stationary["full_refresh_s"].as<double>();
                    const double maxAge = tracking["max_age_s"].as<double>();
                    const bool due = fullAge >= refresh;
                    const bool retry = yolo && old.locked && age <= maxAge && fullAge < refresh + maxAge;
                    if (used[i] || age > stationary["max_age_s"].as<double>() || (due && !retry))
                        continue;
                    double iou = double(cv::countNonZero(old.mask & observation->mask)) /
                                 cv::countNonZero(old.mask | observation->mask);
                    if (iou < stationary["min_mask_iou"].as<double>())
                        continue;
                    // Compare against a fixed mask while locked so sub-pixel
                    // motion cannot accumulate across successive fast checks.
                    auto oldMoments = cv::moments(yolo ? old.stable_mask : old.mask, true);
                    auto newMoments = cv::moments(observation->mask, true);
                    if (!oldMoments.m00 || !newMoments.m00 ||
                        cv::norm(cv::Point2d(oldMoments.m10 / oldMoments.m00, oldMoments.m01 / oldMoments.m00) -
                                 cv::Point2d(newMoments.m10 / newMoments.m00, newMoments.m01 / newMoments.m00)) >
                            stationary["max_mask_center_shift_px"].as<double>())
                        continue;
                    if (yolo && !stationaryDepth(f, *observation, old,
                                                stationary["max_depth_change_m"].as<double>(), true))
                        continue;
                    auto quality = validate(f, *observation, old.pose, cfg);
                    if (quality && quality->iou >= tracking["min_validation_iou"].as<double>() &&
                        quality->gateRmse() <= std::min(tracking["max_depth_rmse_m"].as<double>(),
                                                  stationary["max_depth_change_m"].as<double>())) {
                        if (due || (yolo && old.moving)) {
                            // Solve first. On failure only use a verified prior
                            // briefly, without resetting the full-solve timer.
                            if ((due || fullAge < maxAge) && quality->iou >= .90) {
                                checkedPrior = Estimate{old.pose, *quality};
                                priorFull = old.last_full;
                            }
                            break;
                        }
                        solution = Estimate{old.pose, *quality};
                        last_full = old.last_full;
                        break;
                    }
                }
            }
        }
        if (!solution)
            solution = estimate(f, *observation, cfg);
        if (!solution && checkedPrior) {
            solution = checkedPrior;
            last_full = priorFull;
        }
        if (!solution)
            return;
        Pose p = solution->pose;
        const Reference *ref = nullptr;
        double overlap = 0;
        int index = -1;
        auto tracking = cfg["tracking"];
        for (size_t i = 0; i < previous.size(); ++i) {
            auto &old = previous[i];
            if (used[i] ||
                std::chrono::duration<double>(start - old.time).count() >
                    tracking["stationary"]["max_age_s"].as<double>() ||
                cv::norm(p.t - old.pose.t) > .12)
                continue;
            double iou = double(cv::countNonZero(old.mask & observation->mask)) /
                         cv::countNonZero(old.mask | observation->mask);
            if (iou >= tracking["min_mask_iou"].as<double>() && iou > overlap) {
                overlap = iou;
                ref = &old;
                index = i;
            }
        }
        bool reacquired = false;
        if (!ref) {
            int nearby = -1;
            for (size_t i = 0; i < previous.size(); ++i)
                if (!used[i] && cv::norm(previous[i].pose.t - p.t) < .04) {
                    if (nearby >= 0) {
                        nearby = -1;
                        break;
                    }
                    nearby = int(i);
                }
            if (nearby >= 0) {
                index = nearby;
                ref = &previous[index];
                reacquired = true;
            }
        }
        if (observation->clipped) {
            Pose independent = p;
            if (!orient(independent, *observation, cfg, nullptr, solution->quality.iou))
                return;
        }
        TurnHistory motion{f.color_ms, f.color_domain};
        std::optional<Pose> predicted;
        bool continuous = yolo && ref && !reacquired && !ref->locked && !reuse &&
                          last_full == start && !recovered && overlap >= .6 &&
                          std::chrono::duration<double>(start - ref->time).count() <= .25;
        if (continuous)
            predicted = ref->motion.predict(ref->pose, motion);
        const Pose *anchor = ref ? &ref->pose : nullptr;
        if (predicted) {
            // Only change the side label when color independently confirms +Z.
            Pose check = p;
            if (orient(check, *observation, cfg, nullptr, solution->quality.iou) &&
                column(check.r, 2).dot(column(predicted->r, 2)) > .98)
                anchor = &*predicted;
            else
                predicted.reset();
        }
        bool oriented = orient(p, *observation, cfg, anchor, solution->quality.iou);
        if (recovered) {
            int red = std::count(observation->colors.begin(), observation->colors.end(), 1);
            int blue = std::count(observation->colors.begin(), observation->colors.end(), -1);
            bool mono = std::min(red, blue) < cfg["color_min_points"].as<int>();
            Pose independent = p;
            if (solution->quality.iou < (mono ? .90 : .78) ||
                !orient(independent, *observation, cfg, nullptr, solution->quality.iou))
                return;
        }
        if (ref)
            used[index] = true;
        // Reinitialize when the current red axis rules out continuity with the old pose.
        if (!oriented && reacquired && orient(p, *observation, cfg, nullptr, solution->quality.iou)) {
            oriented = true;
            ref = nullptr;
            reacquired = false;
        }
        const bool diagnosticDisplay = !display.empty() && opt.model == "yolo" &&
                                       std::string(ROUTE) == "registration";
        std::optional<Estimate> rawGeometry = *solution;
        rawGeometry->pose = p;
        // A stationary check reuses a pose. Obtain a separate current-frame
        // geometry estimate for the diagnostic display only.
        if (diagnosticDisplay && last_full != start)
            rawGeometry = estimate(f, *observation, cfg);
        if (diagnosticDisplay && rawGeometry && rawGeometry->before_rgb) {
            // Purple and the raw diagnostics refer to the same pre-RGB estimate.
            rawGeometry->pose = rawGeometry->before_rgb->pose;
            rawGeometry->quality = rawGeometry->before_rgb->quality;
        }
        const Pose beforeStabilization = p;
        bool smoothed = false;
        auto stable_since = start;
        Pose stable_pose = p;
        cv::Mat stable_mask = observation->mask;
        cv::Mat stable_depth = f.depth;
        bool locked = false;
        if (oriented && ref && !reacquired &&
            std::chrono::duration<double>(start - ref->time).count() <= tracking["stationary"]["max_age_s"].as<double>()) {
            double stable_iou = double(cv::countNonZero(ref->stable_mask & observation->mask)) /
                                cv::countNonZero(ref->stable_mask | observation->mask);
            auto ref_moments = cv::moments(ref->stable_mask, true);
            auto obs_moments = cv::moments(observation->mask, true);
            Vec delta; cv::Rodrigues(ref->stable_pose.r.t() * p.r, delta);
            // Use the same pixel limit for the quick check and a re-solve.
            // Otherwise a small real displacement can trigger a full solve
            // and then be overwritten by the more permissive old anchor.
            const double anchorShiftM = tracking["stationary"]["anchor_shift_m"].as<double>(0.);
            const double anchorShiftPx = tracking["stationary"]["max_mask_center_shift_px"].as<double>();
            if (stable_iou >= tracking["stationary"]["min_mask_iou"].as<double>() &&
                ref_moments.m00 && obs_moments.m00 &&
                cv::norm(cv::Point2d(ref_moments.m10 / ref_moments.m00, ref_moments.m01 / ref_moments.m00) -
                         cv::Point2d(obs_moments.m10 / obs_moments.m00, obs_moments.m01 / obs_moments.m00)) <=
                    anchorShiftPx &&
                cv::norm(ref->stable_pose.t - p.t) < (anchorShiftM > 0 ? anchorShiftM : .015) && cv::norm(delta) < 5 * CV_PI / 180.) {
                auto q = validate(f, *observation, ref->stable_pose, cfg);
                const bool depth_stable = stationaryDepth(f, *observation, *ref,
                    tracking["stationary"]["max_depth_change_m"].as<double>(), yolo);
                if (depth_stable && q && (anchorShiftM <= 0 || q->gateRmse() <= tracking["max_depth_rmse_m"].as<double>()) &&
                    q->iou >= tracking["min_validation_iou"].as<double>()) {
                    stable_since = ref->stable_since;
                    stable_pose = ref->stable_pose;
                    stable_mask = ref->stable_mask;
                    stable_depth = ref->stable_depth;
                    if (std::chrono::duration<double>(start - stable_since).count() >= tracking["stationary"]["lock_delay_s"].as<double>(1.5)) {
                        if (anchorShiftM > 0 && !ref->locked) {
                            // Freeze the verified pose at lock acquisition, after the dwell interval.
                            if (tracking["smoothing_enabled"].as<bool>()) {
                                const double alpha = tracking["smoothing_alpha"].as<double>();
                                Pose smooth{p.r, ref->pose.t + alpha * (p.t - ref->pose.t)};
                                auto quality = validate(f, *observation, smooth, cfg);
                                if (quality && quality->iou >= tracking["min_validation_iou"].as<double>() &&
                                    quality->gateRmse() <= tracking["max_depth_rmse_m"].as<double>()) {
                                    smoothed = true;
                                    p = smooth;
                                    solution->quality = *quality;
                                }
                            }
                            stable_pose = p;
                            stable_mask = observation->mask;
                            stable_depth = f.depth;
                        } else {
                            p = stable_pose;
                            solution->quality = *q;
                        }
                        locked = true;
                    }
                }
            }
        }
        if (!locked && oriented && ref && tracking["smoothing_enabled"].as<bool>() &&
            cv::norm(p.t - ref->pose.t) < .02) {
            Vec delta;
            cv::Rodrigues(ref->pose.r.t() * p.r, delta);
            if (cv::norm(delta) < .15) {
                double a = tracking["smoothing_alpha"].as<double>();
                if (yolo) {
                    double motion = std::max(cv::norm(p.t - ref->pose.t) / .015, cv::norm(delta) / .09);
                    a += (1. - a) * std::min(1., motion);
                }
                Mat3 rotation;
                cv::Rodrigues(delta * a, rotation);
                Pose smooth{ref->pose.r * rotation, (1 - a) * ref->pose.t + a * p.t};
                if (auto q = validate(f, *observation, smooth, cfg)) {
                    smoothed = true;
                    p = smooth;
                    solution->quality = *q;
                }
            }
        }
        double turn = 0;
        if (oriented && ref) {
            Mat3 step = ref->pose.r.t() * p.r;
            // The 45 degree gate is relative to the chosen reference, not necessarily the last pose.
            turn = ref->turn + 2 * std::atan2(step(1, 0) - step(0, 1), 1 + cv::trace(step)) * 180 / CV_PI;
        }
        if (continuous && oriented && !locked &&
            column(ref->pose.r, 2).dot(column(p.r, 2)) > .98)
            motion.update(ref->motion, (turn - ref->turn) * CV_PI / 180.);
        // Once the anchor moves, keep measuring until a new lock is
        // established. A stationary first observation can be verified directly.
        const bool moving = yolo && ref && !locked && (ref->moving || stable_since == start);
        if (oriented)
            current.push_back({p, observation->mask, start, last_full, stable_since, stable_pose, stable_mask, stable_depth, turn, locked, motion, moving});
        else if (ref) {
            current.push_back(*ref);
            current.back().motion = {};
        }
        Json item = {{"translation_vector_m", {p.t[0], p.t[1], p.t[2]}},
                     {"center_y_up_m", {p.t[0], -p.t[1], p.t[2]}},
                     {"orientation_valid", oriented},
                     {"stationary_locked", locked},
                     {"pose_smoothed", smoothed},
                     {"pose_update_mode", last_full == start ? "full_solve" : "current_frame_stationary_check"},
                     {"mask_iou", solution->quality.iou},
                     {"depth_rmse_m", solution->quality.rmse},
                     {"mask_source", recovered  ? "rgbd_color"
                                     : detector ? opt.model
                                                : "manual"},
                     {"confidence", detector && !recovered && !reuse ? Json(detection.score) : Json(nullptr)}};
        if (oriented) {
            item["transform_matrix"] = {{p.r(0, 0), p.r(0, 1), p.r(0, 2), p.t[0]},
                                        {p.r(1, 0), p.r(1, 1), p.r(1, 2), p.t[1]},
                                        {p.r(2, 0), p.r(2, 1), p.r(2, 2), p.t[2]},
                                        {0, 0, 0, 1}};
            double horizontal = std::hypot(p.r(0, 0), p.r(1, 0));
            double roll =
                horizontal > 1e-8 ? std::atan2(p.r(2, 1), p.r(2, 2)) : std::atan2(-p.r(1, 2), p.r(1, 1));
            double yaw = horizontal > 1e-8 ? std::atan2(p.r(1, 0), p.r(0, 0)) : 0;
            item["rpy_deg"] = {roll * 180 / CV_PI, std::atan2(-p.r(2, 0), horizontal) * 180 / CV_PI,
                               yaw * 180 / CV_PI};
            item["turn_z_deg"] = turn;
            item["xy_reference"] = reacquired ? "reacquired_at_same_center"
                                   : ref      ? "continued"
                                              : "initialized";
        }
        if (diagnosticDisplay) {
            item["output_rotation_adjustment_deg"] = rotationDifferenceDegrees(beforeStabilization.r, p.r);
            item["raw_geometry_available"] = bool(rawGeometry);
            if (rawGeometry) {
                const auto &raw = rawGeometry->pose;
                item["raw_to_output_cube_rotation_deg"] = cubeRotationDifference(raw.r, p.r);
                item["raw_center_m"] = {raw.t[0], raw.t[1], raw.t[2]};
                item["raw_mask_iou"] = rawGeometry->quality.iou;
                item["raw_depth_rmse_m"] = rawGeometry->quality.rmse;
                item["raw_to_output_center_mm"] = 1000. * cv::norm(raw.t - p.t);
            }
        }
        solvedMasks.push_back(observation->mask);
        if (yolo) {
            item["rgb_fit"] = last_full != start ? "held" :
                solution->before_rgb ? "accepted" : observation->rgb_support > 0 ? "baseline" : "no_edge";
            item["gate_rmse_m"] = solution->quality.gateRmse();
            item["limited_edge_points"] = solution->quality.limited_edge_points;
            item["grazing_check"] = solution->quality.surface_rmse > 0;
            item["edge_background_points"] = observation->edge_background;
            item["turn_prediction_used"] = oriented && predicted.has_value();
            item["turn_rate_deg_s"] = motion.consistent ? Json(motion.rate * 180 / CV_PI) : Json(nullptr);
        }
        poses.push_back(item);
        auto renderPose = [&](cv::Mat &canvas, int view) {
            int line = 50 + (diagnosticDisplay ? 104 : 44) * (int(poses.size()) - 1);
            std::string label = cv::format("%d: center(Y up) %.3f, %.3f, %.3fm",
                                           int(poses.size()) - 1, p.t[0], -p.t[1], p.t[2]);
            if (!recovered && detector)
                label += cv::format(reuse ? " cached conf=%.2f" : " conf=%.2f", detection.score);
            cv::putText(canvas, label, {8, line}, cv::FONT_HERSHEY_SIMPLEX, .45, {0, 180, 255}, 1);
            if (oriented) {
                auto angles = item["rpy_deg"];
                auto detail = cv::format("RPY(deg) %.1f, %.1f, %.1f | Turn Z %+.1f deg",
                                         angles[0].get<double>(), angles[1].get<double>(),
                                         angles[2].get<double>(), turn);
                cv::putText(canvas, detail, {8, line + 20}, cv::FONT_HERSHEY_SIMPLEX, .45, {0, 180, 255}, 1);
            } else {
                cv::putText(canvas, "Orientation unresolved", {8, line + 20},
                            cv::FONT_HERSHEY_SIMPLEX, .45, {0, 180, 255}, 1);
            }
            if (diagnosticDisplay) {
                auto state = cv::format("%s | smooth=%s lock=%s",
                    last_full == start ? "full_solve" : "stationary_check",
                    smoothed ? "yes" : "no", locked ? "yes" : "no");
                state += " | RGB: " + item["rgb_fit"].get<std::string>();
                cv::putText(canvas, state, {8, line + 38}, cv::FONT_HERSHEY_SIMPLEX,
                            .4, {255, 255, 255}, 1);
                auto quality = cv::format("Mask IoU %.3f depth %.1fmm", solution->quality.iou,
                                         1000. * solution->quality.rmse);
                if (solution->quality.surface_rmse > 0)
                    quality += cv::format(" gate %.1fmm", 1000. * solution->quality.gateRmse());
                if (rawGeometry) {
                    quality += cv::format(" | raw %.3f %.1fmm shift %.1fmm",
                        rawGeometry->quality.iou, 1000. * rawGeometry->quality.rmse,
                        1000. * cv::norm(rawGeometry->pose.t - p.t));
                } else {
                    quality += " | raw unavailable";
                }
                cv::putText(canvas, quality, {8, line + 55}, cv::FONT_HERSHEY_SIMPLEX,
                            .36, {255, 255, 255}, 1);
                auto rotationLabel = cv::format("rotation adjustment %.2f deg",
                    rotationDifferenceDegrees(beforeStabilization.r, p.r));
                if (rawGeometry)
                    rotationLabel += cv::format(" | raw/output cube %.2f deg",
                        cubeRotationDifference(rawGeometry->pose.r, p.r));
                cv::putText(canvas, rotationLabel, {8, line + 71},
                            cv::FONT_HERSHEY_SIMPLEX, .4, {255, 255, 255}, 1);
            }
            const bool compare = diagnosticDisplay && view == 1;
            // In comparison mode a failed measurement has no purple edges.
            // Keep the image outline and the final axes visible independently.
            std::vector<std::vector<cv::Point>> whiteEdges;
            if (!compare || rawGeometry) {
                const Pose &box = compare ? rawGeometry->pose : p;
                const auto points = project(f, box, side);
                const cv::Scalar solid = compare ? cv::Scalar(255, 0, 255) : cv::Scalar::all(255);
                const cv::Scalar hidden = compare ? cv::Scalar(180, 40, 180) : cv::Scalar::all(240);
                for (int i = 0; i < 8; ++i)
                    for (int bit : {1, 2, 4})
                        if (!(i & bit)) {
                            Vec cameraLocal = -(box.r.t() * box.t);
                            bool visible = false;
                            for (int axis = 0; axis < 3; ++axis)
                                if ((1 << axis) != bit)
                                    visible |= (i & (1 << axis) ? 1. : -1.) * cameraLocal[axis] > side / 2;
                            if (visible || std::string(ROUTE) != "registration") {
                                if (diagnosticDisplay && !compare)
                                    whiteEdges.push_back({points[i], points[i ^ bit]});
                                else if (diagnosticDisplay)
                                    cv::line(canvas, points[i], points[i ^ bit], solid, 1, cv::LINE_AA);
                                else
                                    cv::line(canvas, points[i], points[i ^ bit], {0, 255, 255}, 2);
                            } else {
                                auto a = points[i], b = points[i ^ bit];
                                double length = cv::norm(b-a);
                                for (double offset = 0; offset < length; offset += 10.)
                                    cv::line(canvas, a + (b-a)*(offset/length),
                                        a + (b-a)*(std::min(offset+4.,length)/length),
                                        diagnosticDisplay ? hidden : cv::Scalar(0, 150, 150), 1);
                            }
                        }
            }
            if (!whiteEdges.empty())
                drawWhiteEdges(canvas, whiteEdges);
            if (compare && !observation->image_outline.empty())
                cv::polylines(canvas, observation->image_outline, true, {0, 255, 255}, 1, cv::LINE_AA);
            if (oriented)
                cv::drawFrameAxes(canvas, f.K, f.distortion, p.r, p.t, side * .35, 2);
        };
        if (!display.empty())
            renderPose(display, opt.view);
        if (replayComparison)
            renderPose(*replayComparison, 1);
    };
    for (auto &detection : masks)
        evaluate(detection, false);
    if (detector && (masks.empty() || solvedMasks.size() < masks.size())) {
        for (const auto &candidate : colorProposals(f, cfg, cfg["max_instances"].as<int>())) {
            if (solvedMasks.size() >= cfg["max_instances"].as<size_t>())
                break;
            bool covered = std::any_of(solvedMasks.begin(), solvedMasks.end(), [&](const cv::Mat &m) {
                return cv::countNonZero(m & candidate.mask) > .2 * cv::countNonZero(m | candidate.mask);
            });
            if (!covered)
                evaluate(candidate, true);
        }
    }
    for (size_t i = 0; i < previous.size() && current.size() < cfg["max_instances"].as<size_t>(); ++i)
        if (!used[i]) {
            current.push_back(previous[i]);
            current.back().motion = {};
        }
    previous = std::move(current);
    auto ms = [](auto duration) { return std::chrono::duration<double, std::milli>(duration).count(); };
    const auto finished = Clock::now();
    Json result = {{"frame_id", f.id},
                   {"algorithm", ROUTE},
                   {"frame", "color_optical"},
                   {"instances", masks.size()},
                   {"segmentation_reused", reuse},
                   {"poses", poses},
                   {"seg_ms", ms(segmented - start)},
                   {"pose_ms", ms(finished - segmented)}};
    if (yolo) {
        result["camera_serial"] = f.serial;
        result["color_profile"] = {f.color.cols, f.color.rows, f.K(0,0), f.K(1,1),
                                   f.K(0,2), f.K(1,2), f.distortion[0], f.distortion[1],
                                   f.distortion[2], f.distortion[3], f.distortion[4]};
        result["sensor_times"] = sensorTimes(f);
        result["process_ms"] = ms(finished - start);
        if (f.received != Clock::time_point{}) {
            result["host_rx_unix_ms"] = f.host_unix_ms;
            result["rx_to_seg_ms"] = ms(segmented - f.received);
            result["rx_to_pose_ms"] = ms(finished - f.received);
        }
    }
    if (!display.empty() && std::string(ROUTE) == "registration")
        result["cpu"] = cpuTelemetry();
    std::cout << result.dump() << std::endl;
    if (!display.empty()) {
        static Clock::time_point last;
        auto now = Clock::now();
        double elapsed = std::chrono::duration<double>(now - last).count();
        double fps = last == Clock::time_point{} || elapsed <= 0 ? 0 : 1.0 / elapsed;
        last = now;
        auto header = cv::format("%s | %.1f result FPS | Seg %.0f / Pose %.0f ms",
                                 detector ? opt.model.c_str() : "mask", fps,
                                 result["seg_ms"].get<double>(), result["pose_ms"].get<double>());
        auto renderLegend = [&](cv::Mat &canvas, int view) {
            cv::putText(canvas, header, {8, 22}, cv::FONT_HERSHEY_SIMPLEX, .5, {0, 255, 255}, 1);
            if (yolo) {
                // Keep the legend and CPU telemetry outside the camera image.
                const int y = canvas.rows;
                cv::copyMakeBorder(canvas, canvas, 0, 48, 0, 0, cv::BORDER_CONSTANT, {25, 25, 25});
                auto caption = [&](const std::string &text, int x, int dy, cv::Scalar color) {
                    cv::putText(canvas, text, {x, y + dy}, cv::FONT_HERSHEY_SIMPLEX, .43, color, 1, cv::LINE_AA);
                };
                if (view == 1) {
                    caption("[1] Image outline", 8, 17, {0, 255, 255});
                    caption("3D input   2: final", 155, 17, {255, 80, 255});
                } else {
                    caption("[2] Final pose    1: compare", 8, 17, {255, 255, 255});
                }
                caption(!detector ? "Replay mask" : reuse ? "YOLO mask: reused" : "YOLO mask: current",
                        365, 17, {180, 230, 30});
                const auto &cpu = result["cpu"];
                std::string label = cpu["process_percent"].is_null() ?
                    "CPU: sampling..." :
                    cv::format("CPU: %.1f%%", cpu["process_percent"].get<double>());
                caption(label + " | 100%=1 core | ~1s", 8, 39, {220, 220, 220});
                caption(opt.source == "camera" ? "S: save  |  dashed: hidden edges" : "Dashed: hidden edges",
                        365, 39, {220, 220, 220});
            } else {
                if (result.contains("cpu")) {
                    const auto &cpu = result["cpu"];
                    std::string label = cpu["process_percent"].is_null() ?
                        "Process CPU: sampling..." :
                        cv::format("Process CPU: %.1f%%", cpu["process_percent"].get<double>());
                    label += " | 100%=1 logical CPU | ~1s";
                    cv::putText(canvas, label, {8, canvas.rows - 52},
                                cv::FONT_HERSHEY_SIMPLEX, .43, {255, 255, 255}, 1);
                }
                cv::putText(canvas, "S: save RGB-D + masks | dashed: hidden edges",
                            {8, canvas.rows - 70}, cv::FONT_HERSHEY_SIMPLEX, .4, {255,255,255}, 1);
            }
        };
        renderLegend(display, opt.view);
        if (replayComparison)
            renderLegend(*replayComparison, 1);
        lastDiagnosticResult = result;
        lastDiagnosticMasks = masks;
        lastDiagnosticDisplay = display;
        cv::imshow("Cube pose", display);
    }
}

int main(int argc, char **argv) try {
    Options options;
    bool model_selected = false;
    for (int i = 1; i < argc; ++i) {
        std::string key = argv[i];
        if (key == "--help") {
            std::cout << "--yolo (default: --yolo, camera input)\n";
            return 0;
        }
        if (key == "--yolo") {
            if (model_selected)
                throw std::runtime_error("duplicate --yolo");
            options.model = key.substr(2);
            model_selected = true;
            continue;
        }
        if (key == "--headless") {
            options.headless = true;
            continue;
        }
        if (++i == argc)
            throw std::runtime_error("missing value for " + key);
        std::string value = argv[i];
        if (key == "--source")
            options.source = value;
        else if (key == "--model")
            options.model = value;
        else if (key == "--input")
            options.input = value;
        else if (key == "--mask")
            options.mask = value;
        else if (key == "--duration")
            options.duration = std::stod(value);
        else if (key == "--root")
            options.root = value;
        else
            throw std::runtime_error("unknown option " + key);
    }
    if (options.source != "camera" && options.source != "rgbd")
        throw std::runtime_error("unsupported source");
    if (options.source == "camera" && (!options.mask.empty() || !options.input.empty()))
        throw std::runtime_error("file inputs require --source rgbd");
    if (options.source == "rgbd" && options.input.empty())
        throw std::runtime_error("missing --input");
    if (options.model != "yolo")
        throw std::runtime_error("unsupported model");
    auto load = [&](std::string file) { return YAML::LoadFile((options.root / "config" / file).string()); };
    auto cfg = load("pose.yaml"), rt = load("runtime.yaml");
    const bool game1Yolo = options.model == "yolo" && std::string(ROUTE) == "registration";
    cfg["weighted_icp"] = game1Yolo;
    cfg["max_instances"] = load("model.yaml")["max_instances"].as<int>();
    cfg["side_length_m"] = load("object.yaml")["side_length_m"].as<double>();
    cv::setNumThreads(rt["threads"]["opencv"].as<int>());
    std::unique_ptr<Detector> detector;
    if (options.mask.empty())
        detector = std::make_unique<Detector>(options.root, load("model.yaml"), options.model,
                                              rt["threads"]["onnx_intra_op"].as<int>());
    if (!options.headless) {
        cv::namedWindow("Cube pose", cv::WINDOW_NORMAL);
        cv::resizeWindow("Cube pose", 960, 720);
    }
    std::vector<Reference> history;
    auto selectView = [&](int key) {
        if (!game1Yolo || (key != '1' && key != '2')) return false;
        options.view = key - '0';
        return true;
    };
    if (options.source == "rgbd") {
        const auto frame = replay(options.input, game1Yolo);
        cv::Mat comparison;
        process(frame, options, cfg, detector.get(), history,
                game1Yolo && !options.headless ? &comparison : nullptr);
        if (!options.headless)
            while (selectView(cv::waitKey()))
                cv::imshow("Cube pose", options.view == 1 ? comparison : lastDiagnosticDisplay);
    } else {
        Camera camera(rt["camera"]["fps"].as<int>());
        auto start = Clock::now();
        auto running = [&] {
            return options.duration <= 0 ||
                   std::chrono::duration<double>(Clock::now() - start).count() < options.duration;
        };
        auto handleKeys = [&](const Frame *displayed) {
            if (options.headless) return true;
            const int key = cv::waitKey(1);
            selectView(key);
            if (displayed && (key == 's' || key == 'S'))
                saveDiagnosticFrame(*displayed, options);
            return key != 27 && key != 'q' && key != 'Q';
        };
        {
            LatestCapture<Frame> capture([&camera] { return camera.read(true); });
            std::optional<Frame> displayed;
            while (running()) {
                auto frame = capture.takeFor(std::chrono::milliseconds(10));
                if (frame) {
                    process(*frame, options, cfg, detector.get(), history);
                    displayed = std::move(frame);
                }
                if (!handleKeys(displayed ? &*displayed : nullptr)) break;
            }
        }
    }
    return 0;
} catch (const std::exception &e) {
    std::cerr << "Cube pose: " << e.what() << '\n';
    return 1;
}
