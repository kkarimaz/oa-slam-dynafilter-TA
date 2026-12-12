/**
* Standalone YOLOv8n-seg detector benchmark (no SLAM), for the FP32 / FP16 / INT8
* TensorRT comparison (Doc/PLAN_DYNAMIC_FILTERING.md, section 6).
*
* The detector is picked exactly like in bin/oa-slam: .onnx -> ObjectDetector
* (OpenCV DNN, CPU), .engine -> TRTDetector (TensorRT, only if built with USE_TENSORRT).
* Thresholds, preprocessing and post-processing are therefore the ones used in SLAM.
*
* Usage:
*   bench_detector <model.onnx|model.engine> <images> [options]
*     <images>          a text file with one image path per line, or a folder (*.png, *.jpg)
*   Benchmark mode (default):
*     --warmup N        warm-up iterations (default 50)
*     --iters N         measured iterations (default 500); images are cycled
*     --max-images N    images loaded in memory for the benchmark (default 100)
*     --input-size S    label written to the CSV (e.g. 640); does not change the model
*     --out FILE        CSV to append one result row to (default bench_detector.csv)
*   Dump mode (for tools/trt/eval_map.py):
*     --dump FILE       run once on every image and write the detections as JSON lines
*                       (bbox in pixels, class index 0..79, mask as polygons)
*/

#include <ImageDetections.h>
#include <TRTDetector.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <numeric>
#include <sstream>
#include <string>
#include <vector>

#include <experimental/filesystem>
#include <opencv2/opencv.hpp>

#ifdef USE_TENSORRT
#include <cuda_runtime_api.h>
#endif

namespace fs = std::experimental::filesystem;
using ORB_SLAM2::Detection;
using ORB_SLAM2::DetectionTiming;
using ORB_SLAM2::ImageDetectionsManager;

namespace
{

struct Stats
{
    double mean = 0, p50 = 0, p95 = 0;
};

Stats ComputeStats(std::vector<double> v)
{
    Stats s;
    if (v.empty())
        return s;
    std::sort(v.begin(), v.end());
    s.mean = std::accumulate(v.begin(), v.end(), 0.0) / v.size();
    auto pct = [&](double p) {
        size_t idx = static_cast<size_t>(std::ceil(p * v.size())) - 1;
        return v[std::min(idx, v.size() - 1)];
    };
    s.p50 = pct(0.50);
    s.p95 = pct(0.95);
    return s;
}

std::vector<std::string> ListImages(const std::string& source)
{
    std::vector<std::string> files;
    if (fs::is_directory(source)) {
        for (const auto& entry : fs::directory_iterator(source)) {
            std::string ext = entry.path().extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
            if (ext == ".png" || ext == ".jpg" || ext == ".jpeg")
                files.push_back(entry.path().string());
        }
        std::sort(files.begin(), files.end());
    } else {
        std::ifstream in(source);
        std::string line;
        while (std::getline(in, line)) {
            line.erase(line.find_last_not_of(" \r\n\t") + 1);
            if (!line.empty() && line[0] != '#')
                files.push_back(line);
        }
    }
    return files;
}

std::string PrecisionFromName(const std::string& path, const std::string& ext)
{
    if (ext == "onnx")
        return "fp32";
    std::string name = fs::path(path).filename().string();
    std::transform(name.begin(), name.end(), name.begin(), ::tolower);
    for (const char* p : {"int8", "fp16", "fp32"})
        if (name.find(p) != std::string::npos)
            return p;
    return "unknown";
}

// Peak resident memory of this process, MB (Linux)
double PeakRssMB()
{
    std::ifstream f("/proc/self/status");
    std::string line;
    while (std::getline(f, line)) {
        if (line.rfind("VmHWM:", 0) == 0) {
            std::istringstream ss(line.substr(6));
            double kb = 0;
            ss >> kb;
            return kb / 1024.0;
        }
    }
    return -1;
}

// Device memory in use (total - free), MB; -1 without TensorRT/CUDA.
// On Jetson the GPU shares the system memory, so this is system-wide.
double GpuUsedMB()
{
#ifdef USE_TENSORRT
    size_t free_b = 0, total_b = 0;
    if (cudaMemGetInfo(&free_b, &total_b) == cudaSuccess)
        return (total_b - free_b) / (1024.0 * 1024.0);
#endif
    return -1;
}

std::string JsonEscape(const std::string& s)
{
    std::string out;
    for (char c : s) {
        if (c == '"' || c == '\\')
            out += '\\';
        out += c;
    }
    return out;
}

int Dump(const ImageDetectionsManager& detector, const std::vector<std::string>& images, const std::string& out_file)
{
    std::ofstream out(out_file);
    if (!out.is_open()) {
        std::cerr << "Cannot write " << out_file << "\n";
        return 1;
    }
    size_t n_done = 0;
    for (const auto& path : images) {
        cv::Mat img = cv::imread(path, cv::IMREAD_COLOR);
        if (img.empty()) {
            std::cerr << "Skipping unreadable image " << path << "\n";
            continue;
        }
        auto dets = detector.detect(img);
        out << "{\"image\":\"" << JsonEscape(path) << "\",\"width\":" << img.cols << ",\"height\":" << img.rows
            << ",\"detections\":[";
        for (size_t i = 0; i < dets.size(); ++i) {
            const auto& d = dets[i];
            if (i)
                out << ',';
            out << std::setprecision(6) << "{\"class\":" << d->category_id << ",\"score\":" << d->score
                << ",\"bbox\":[" << d->bbox[0] << ',' << d->bbox[1] << ',' << d->bbox[2] << ',' << d->bbox[3]
                << "],\"polygons\":[";
            bool first = true;
            if (!d->mask.empty()) {
                std::vector<std::vector<cv::Point>> contours;
                cv::findContours(d->mask.clone(), contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
                for (const auto& c : contours) {
                    if (c.size() < 3)
                        continue;   // COCO polygons need at least 3 points
                    out << (first ? "" : ",") << '[';
                    for (size_t k = 0; k < c.size(); ++k)
                        out << (k ? "," : "") << c[k].x << ',' << c[k].y;
                    out << ']';
                    first = false;
                }
            }
            out << "]}";
        }
        out << "]}\n";
        if (++n_done % 500 == 0)
            std::cout << n_done << " / " << images.size() << " images\n";
    }
    std::cout << "Wrote detections of " << n_done << " images to " << out_file << "\n";
    return 0;
}

} // namespace


int main(int argc, char** argv)
{
    if (argc < 3) {
        std::cerr << "Usage: bench_detector <model.onnx|model.engine> <image_list.txt|image_dir> "
                     "[--warmup N] [--iters N] [--max-images N] [--input-size S] [--out FILE] [--dump FILE]\n";
        return 1;
    }
    const std::string model = argv[1];
    const std::string source = argv[2];
    int warmup = 50, iters = 500, max_images = 100;
    std::string out_csv = "bench_detector.csv", dump_file, input_size;
    for (int i = 3; i < argc; ++i) {
        std::string a = argv[i];
        auto next = [&]() -> std::string {
            if (i + 1 >= argc) {
                std::cerr << "Missing value after " << a << "\n";
                std::exit(1);
            }
            return argv[++i];
        };
        if (a == "--warmup") warmup = std::stoi(next());
        else if (a == "--iters") iters = std::stoi(next());
        else if (a == "--max-images") max_images = std::stoi(next());
        else if (a == "--input-size") input_size = next();
        else if (a == "--out") out_csv = next();
        else if (a == "--dump") dump_file = next();
        else {
            std::cerr << "Unknown option " << a << "\n";
            return 1;
        }
    }

    std::vector<std::string> images = ListImages(source);
    if (images.empty()) {
        std::cerr << "No image found in " << source << "\n";
        return 1;
    }

    const std::string ext = get_file_extension(model);
    const double gpu_before = GpuUsedMB();
    std::shared_ptr<ImageDetectionsManager> detector;
    std::string backend;
    if (ext == "onnx") {
        detector = std::make_shared<ORB_SLAM2::ObjectDetector>(model, std::vector<int>());
        backend = "opencv-dnn-cpu";
    } else if (ext == "engine") {
#ifdef USE_TENSORRT
        detector = std::make_shared<ORB_SLAM2::TRTDetector>(model, std::vector<int>());
        backend = "tensorrt";
#else
        std::cerr << "This build has no TensorRT support; .engine models cannot be used.\n";
        return 1;
#endif
    } else {
        std::cerr << "Model must be .onnx or .engine\n";
        return 1;
    }
    const std::string precision = PrecisionFromName(model, ext);
    std::cout << "EFFECTIVE DETECTOR=" << model << "\nEFFECTIVE DETECTOR_BACKEND=" << backend
              << "\nEFFECTIVE DETECTOR_PRECISION=" << precision << "\n";

    if (!dump_file.empty())
        return Dump(*detector, images, dump_file);

    // Benchmark: images decoded once, so disk I/O and JPEG decoding are not measured.
    std::vector<cv::Mat> frames;
    for (const auto& path : images) {
        if (static_cast<int>(frames.size()) >= max_images)
            break;
        cv::Mat img = cv::imread(path, cv::IMREAD_COLOR);
        if (!img.empty())
            frames.push_back(img);
    }
    if (frames.empty()) {
        std::cerr << "No readable image\n";
        return 1;
    }

    std::vector<double> pre, inf, post, e2e;
    double gpu_peak = gpu_before;
    size_t n_dets = 0;
    for (int it = 0; it < warmup + iters; ++it) {
        const cv::Mat& img = frames[it % frames.size()];
        auto t0 = std::chrono::steady_clock::now();
        auto dets = detector->detect(img);
        auto t1 = std::chrono::steady_clock::now();
        if (it < warmup)
            continue;
        DetectionTiming t = detector->GetLastTiming();
        pre.push_back(t.preprocess_ms);
        inf.push_back(t.inference_ms);
        post.push_back(t.postprocess_ms);
        e2e.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
        n_dets += dets.size();
        if (it % 50 == 0)
            gpu_peak = std::max(gpu_peak, GpuUsedMB());
    }
    gpu_peak = std::max(gpu_peak, GpuUsedMB());

    Stats s_pre = ComputeStats(pre), s_inf = ComputeStats(inf), s_post = ComputeStats(post), s_e2e = ComputeStats(e2e);
    const double fps = s_e2e.mean > 0 ? 1000.0 / s_e2e.mean : 0;
    const double model_mb = fs::file_size(model) / (1024.0 * 1024.0);
    const double gpu_mem = (gpu_before >= 0) ? gpu_peak - gpu_before : -1;
    const double rss = PeakRssMB();

    std::cout << std::fixed << std::setprecision(2)
              << "images=" << frames.size() << " warmup=" << warmup << " iters=" << iters
              << " mean_detections=" << static_cast<double>(n_dets) / iters << "\n"
              << "stage        mean     p50     p95  [ms]\n"
              << "preprocess " << std::setw(7) << s_pre.mean << ' ' << std::setw(7) << s_pre.p50 << ' ' << std::setw(7) << s_pre.p95 << "\n"
              << "inference  " << std::setw(7) << s_inf.mean << ' ' << std::setw(7) << s_inf.p50 << ' ' << std::setw(7) << s_inf.p95 << "\n"
              << "postprocess" << std::setw(7) << s_post.mean << ' ' << std::setw(7) << s_post.p50 << ' ' << std::setw(7) << s_post.p95 << "\n"
              << "end-to-end " << std::setw(7) << s_e2e.mean << ' ' << std::setw(7) << s_e2e.p50 << ' ' << std::setw(7) << s_e2e.p95 << "\n"
              << "fps=" << fps << " model_MB=" << model_mb << " gpu_mem_MB=" << gpu_mem << " peak_rss_MB=" << rss << "\n";

    const bool new_file = !fs::exists(out_csv) || fs::file_size(out_csv) == 0;
    std::ofstream csv(out_csv, std::ios::app);
    if (new_file)
        csv << "model,backend,precision,input_size,model_size_MB,n_images,warmup,iters,"
               "pre_ms_mean,pre_ms_p50,pre_ms_p95,infer_ms_mean,infer_ms_p50,infer_ms_p95,"
               "post_ms_mean,post_ms_p50,post_ms_p95,e2e_ms_mean,e2e_ms_p50,e2e_ms_p95,fps,"
               "gpu_mem_MB,peak_rss_MB,mean_detections\n";
    csv << std::fixed << std::setprecision(3) << fs::path(model).filename().string() << ',' << backend << ','
        << precision << ',' << input_size << ',' << model_mb << ',' << frames.size() << ',' << warmup << ','
        << iters << ',' << s_pre.mean << ',' << s_pre.p50 << ',' << s_pre.p95 << ',' << s_inf.mean << ','
        << s_inf.p50 << ',' << s_inf.p95 << ',' << s_post.mean << ',' << s_post.p50 << ',' << s_post.p95 << ','
        << s_e2e.mean << ',' << s_e2e.p50 << ',' << s_e2e.p95 << ',' << fps << ',' << gpu_mem << ',' << rss << ','
        << static_cast<double>(n_dets) / iters << '\n';
    std::cout << "Appended to " << out_csv << "\n";
    return 0;
}
