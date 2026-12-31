#include "detector.hpp"
#include <opencv2/dnn.hpp>
#include <numeric>

Detector::Detector(const std::filesystem::path &root, const YAML::Node &cfg, const std::string &model,
                   int threads)
    : size(cfg["models"][model]["size"].as<int>()), limit(cfg["max_instances"].as<int>()),
      threshold(cfg["temporal"]["continue_confidence"].as<float>()),
      startThreshold(cfg["confidence_threshold"].as<float>()), nms(cfg["nms_iou_threshold"].as<float>()),
      minOverlap(cfg["temporal"]["min_mask_iou"].as<float>()),
      maxAge(cfg["temporal"]["max_age_s"].as<float>()) {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(threads);
    options.SetInterOpNumThreads(1);
    options.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
    auto file = root / cfg["models"][model]["weights"].as<std::string>();
    session = Ort::Session(env, file.c_str(), options);
    Ort::AllocatorWithDefaultOptions alloc;
    input = session.GetInputNameAllocated(0, alloc).get();
    auto shape = session.GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();
    if (shape != std::vector<int64_t>{1, 3, size, size})
        throw std::runtime_error("unexpected model input shape");
    {
        if (session.GetOutputCount() != 2)
            throw std::runtime_error("expected YOLO predictions and mask prototypes");
        for (int i = 0; i < 2; ++i)
            outputs.emplace_back(session.GetOutputNameAllocated(i, alloc).get());
    }
}
std::vector<Detection> Detector::predict(const cv::Mat &color) {
    cv::Mat image;
    double scale = std::min(double(size) / color.cols, double(size) / color.rows);
    cv::Size scaled(cvRound(scale * color.cols), cvRound(scale * color.rows));
    cv::Rect roi((size - scaled.width) / 2, (size - scaled.height) / 2, scaled.width, scaled.height);
    image = cv::Mat(size, size, CV_8UC3, cv::Scalar::all(114));
    cv::resize(color, image(roi), scaled);
    cv::Mat blob = cv::dnn::blobFromImage(image, 1. / 255., {}, {}, true);
    std::array<int64_t, 4> dims{1, 3, size, size};
    auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    auto tensor =
        Ort::Value::CreateTensor<float>(memory, blob.ptr<float>(), blob.total(), dims.data(), dims.size());
    auto in = input.c_str();
    std::vector<const char *> out;
    for (const auto &name : outputs)
        out.push_back(name.c_str());
    auto tensors = session.Run(Ort::RunOptions{nullptr}, &in, &tensor, 1, out.data(), out.size());
    std::vector<Detection> detections;
    {
        auto dims0 = tensors[0].GetTensorTypeAndShapeInfo().GetShape();
        auto dims1 = tensors[1].GetTensorTypeAndShapeInfo().GetShape();
        if (dims0.size() != 3 || dims0[0] != 1 || dims0[1] != 37 || dims1.size() != 4 || dims1[0] != 1 ||
            dims1[1] != 32)
            throw std::runtime_error("unexpected YOLO output dimensions");
        cv::Mat pred(37, dims0[2], CV_32F, tensors[0].GetTensorMutableData<float>());
        cv::Mat proto(32, dims1[2] * dims1[3], CV_32F, tensors[1].GetTensorMutableData<float>());
        std::vector<cv::Rect2d> boxes;
        std::vector<float> scores;
        std::vector<int> rows, keep;
        for (int i = 0; i < pred.cols; ++i) {
            float score = pred.at<float>(4, i);
            if (score < threshold)
                continue;
            double w = pred.at<float>(2, i), h = pred.at<float>(3, i);
            boxes.emplace_back(pred.at<float>(0, i) - w / 2, pred.at<float>(1, i) - h / 2, w, h);
            rows.push_back(i);
            scores.push_back(score);
        }
        cv::dnn::NMSBoxes(boxes, scores, threshold, nms, keep);
        for (int j : keep) {
            cv::Mat weights = pred.col(rows[j]).rowRange(5, 37).t();
            cv::Mat logits = weights * proto, full, original;
            cv::resize(logits.reshape(1, dims1[2]), full, {size, size});
            cv::resize(full(roi), original, color.size());
            auto b = boxes[j];
            cv::Rect box(cv::Point(cvCeil((b.x - roi.x) / scale), cvCeil((b.y - roi.y) / scale)),
                         cv::Point(cvCeil((b.br().x - roi.x) / scale), cvCeil((b.br().y - roi.y) / scale)));
            box &= cv::Rect({}, color.size());
            if (box.empty())
                continue;
            cv::Mat mask = cv::Mat::zeros(color.size(), CV_8U);
            cv::compare(original(box), 0, mask(box), cv::CMP_GT);
            detections.push_back({mask, scores[j]});
            if (int(detections.size()) == limit)
                break;
        }
    }
    auto now = cv::getTickCount();
    if ((now - previousTick) / cv::getTickFrequency() > maxAge)
        previous.clear();
    std::vector<Detection> accepted;
    for (auto &detection : detections) {
        if (!cv::countNonZero(detection.mask))
            continue;
        double best = 0;
        auto match = previous.end();
        for (auto it = previous.begin(); it != previous.end(); ++it) {
            double overlap =
                double(cv::countNonZero(*it & detection.mask)) / cv::countNonZero(*it | detection.mask);
            if (overlap >= minOverlap && overlap > best) {
                best = overlap;
                match = it;
            }
        }
        if (match != previous.end())
            previous.erase(match);
        else if (detection.score < startThreshold)
            continue;
        accepted.push_back(detection);
    }
    previous.clear();
    for (const auto &detection : accepted)
        previous.push_back(detection.mask);
    previousTick = now;
    return accepted;
}
