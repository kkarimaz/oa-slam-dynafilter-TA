/**
 * TensorRT backend for the real-time YOLOv8n-seg detector (Jetson / GPU side of OA-3).
 *
 * The post-processing in detect() (transpose, scoring, NMS, mask decoding, ignored_cats_)
 * is copied unchanged from ObjectDetector::detect() in src/ImageDetections.cc, so the CPU
 * (ONNX, OpenCV DNN) and GPU (TensorRT) campaigns differ only in the forward pass.
 * Written against TensorRT 8.5 (binding-index API, enqueueV2).
 */

#include "TRTDetector.h"

#ifdef USE_TENSORRT

#include <fstream>
#include <iterator>
#include <stdexcept>

namespace ORB_SLAM2
{

namespace
{
void checkCuda(cudaError_t err, const char* what)
{
    if (err != cudaSuccess)
        throw std::runtime_error(std::string(what) + ": " + cudaGetErrorString(err));
}

std::vector<int> toShape(const nvinfer1::Dims& d)
{
    return std::vector<int>(d.d, d.d + d.nbDims);
}

size_t volume(const std::vector<int>& shape)
{
    size_t v = 1;
    for (int s : shape)
        v *= static_cast<size_t>(s);
    return v;
}
}

void TRTDetector::Logger::log(Severity severity, const char* msg) noexcept
{
    if (severity <= Severity::kWARNING)
        std::cerr << "[TensorRT] " << msg << '\n';
}

TRTDetector::TRTDetector(const std::string& engine_file, const std::vector<int>& cats_to_ignore)
    : ImageDetectionsManager(), ignored_cats_(cats_to_ignore.begin(), cats_to_ignore.end())
{
    std::ifstream file(engine_file, std::ios::binary);
    if (!file)
        throw std::runtime_error("Cannot open TensorRT engine: " + engine_file);
    std::vector<char> blob((std::istreambuf_iterator<char>(file)), std::istreambuf_iterator<char>());

    runtime_ = nvinfer1::createInferRuntime(logger_);
    engine_ = runtime_ ? runtime_->deserializeCudaEngine(blob.data(), blob.size()) : nullptr;
    context_ = engine_ ? engine_->createExecutionContext() : nullptr;
    if (!context_)
        throw std::runtime_error("Failed to deserialize TensorRT engine: " + engine_file);

    // Bindings are identified by role, not by index: the exported engine orders them
    // images / output1 (protos) / output0 (detections), unlike the ONNX output order.
    const int nb = engine_->getNbBindings();
    bindings_.assign(nb, nullptr);
    std::cout << "TensorRT engine bindings:\n";
    for (int i = 0; i < nb; ++i)
    {
        std::vector<int> shape = toShape(engine_->getBindingDimensions(i));
        std::cout << "  " << i << ' ' << engine_->getBindingName(i)
                  << (engine_->bindingIsInput(i) ? " (input) " : " (output) ");
        for (int s : shape)
            std::cout << s << ' ';
        std::cout << '\n';

        if (engine_->getBindingDataType(i) != nvinfer1::DataType::kFLOAT)
            throw std::runtime_error("TRTDetector expects FP32 bindings (FP16 internals are fine)");

        if (engine_->bindingIsInput(i))
        {
            input_idx_ = i;
            INPUT_HEIGHT_ = shape[2];
            INPUT_WIDTH_ = shape[3];
            input_count_ = volume(shape);
        }
        else if (shape.size() == 3)
        {
            det_idx_ = i;
            det_shape_ = shape;
            det_count_ = volume(shape);
        }
        else if (shape.size() == 4)
        {
            proto_idx_ = i;
            proto_shape_ = shape;
            proto_count_ = volume(shape);
        }
        checkCuda(cudaMalloc(&bindings_[i], volume(shape) * sizeof(float)), "cudaMalloc");
    }
    if (input_idx_ < 0 || det_idx_ < 0 || proto_idx_ < 0)
        throw std::runtime_error("Unexpected bindings: need 1 input, a 3-D detection output and a 4-D proto output");

    checkCuda(cudaStreamCreate(&stream_), "cudaStreamCreate");
}

TRTDetector::~TRTDetector()
{
    for (void* buf : bindings_)
        if (buf)
            cudaFree(buf);
    if (stream_)
        cudaStreamDestroy(stream_);
    delete context_;
    delete engine_;
    delete runtime_;
}

std::vector<Detection::Ptr> TRTDetector::detect(cv::Mat img) const
{
        const float SCORE_THRESHOLD = 0.5;
        const float NMS_THRESHOLD = 0.45;
        const int NUM_MASK_COEFS = 32; // yolov8n-seg punya 32 prototype masks

        using clock = std::chrono::steady_clock;
        const auto t_start = clock::now();
        cv::Mat result;
        cv::dnn::blobFromImage(img, result, 1.0 / 255, cv::Size(INPUT_WIDTH_, INPUT_HEIGHT_), cv::Scalar(), true, false);
        const auto t_pre = clock::now();

        // Forward pass lewat TensorRT (pengganti network_->forward() di ObjectDetector)
        cv::Mat output(static_cast<int>(det_shape_.size()), det_shape_.data(), CV_32F);
        cv::Mat protos(static_cast<int>(proto_shape_.size()), proto_shape_.data(), CV_32F);
        checkCuda(cudaMemcpyAsync(bindings_[input_idx_], result.ptr<float>(), input_count_ * sizeof(float),
                                  cudaMemcpyHostToDevice, stream_), "cudaMemcpy H2D");
        if (!context_->enqueueV2(bindings_.data(), stream_, nullptr))
            throw std::runtime_error("TensorRT enqueueV2 failed");
        checkCuda(cudaMemcpyAsync(output.ptr<float>(), bindings_[det_idx_], det_count_ * sizeof(float),
                                  cudaMemcpyDeviceToHost, stream_), "cudaMemcpy D2H output0");
        checkCuda(cudaMemcpyAsync(protos.ptr<float>(), bindings_[proto_idx_], proto_count_ * sizeof(float),
                                  cudaMemcpyDeviceToHost, stream_), "cudaMemcpy D2H output1");
        checkCuda(cudaStreamSynchronize(stream_), "cudaStreamSynchronize");
        const auto t_inf = clock::now();

        // ---- Mulai dari sini identik dengan ObjectDetector::detect() ----

        // YOLOv8 output: cols > rows, perlu di-transpose
        // setelah transpose: rows = 8400 (kandidat), cols = 4+nc+32
        int rows = output.size[1];
        int cols = output.size[2];
        if (cols > rows)
        {
            rows = output.size[2];
            cols = output.size[1];
            output = output.reshape(1, cols);
            cv::transpose(output, output);
        }

        // Jumlah kelas = total kolom - 4 (bbox) - 32 (mask coefs)
        int num_classes = cols - 4 - NUM_MASK_COEFS;

        float x_factor = (float)(img.cols) / INPUT_WIDTH_;
        float y_factor = (float)(img.rows) / INPUT_HEIGHT_;
        float *data = (float *)output.data;

        std::vector<int> class_ids;
        std::vector<float> confidences;
        std::vector<cv::Rect> boxes;
        std::vector<std::vector<float>> mask_coefs_list; // simpan koefisien mask tiap kandidat

        for (int i = 0; i < rows; ++i)
        {
            // Kolom 0-3: x, y, w, h (posisi)
            // Kolom 4 sampai 4+num_classes-1: skor per kelas
            // Kolom 4+num_classes sampai akhir: 32 mask coefficients
            float *classes_scores = data + 4;
            cv::Mat scores(1, num_classes, CV_32FC1, classes_scores);
            cv::Point class_id;
            double max_class_score;
            minMaxLoc(scores, 0, &max_class_score, 0, &class_id);

            if (ignored_cats_.count(class_id.x) == 0 && max_class_score > SCORE_THRESHOLD)
            {
                confidences.push_back(max_class_score);
                class_ids.push_back(class_id.x);

                float x = data[0], y = data[1], w = data[2], h = data[3];
                int left  = int((x - 0.5f * w) * x_factor);
                int top   = int((y - 0.5f * h) * y_factor);
                boxes.push_back(cv::Rect(left, top, int(w * x_factor), int(h * y_factor)));

                // Simpan 32 mask coefficients untuk kandidat ini
                std::vector<float> coefs(data + 4 + num_classes, data + 4 + num_classes + NUM_MASK_COEFS);
                mask_coefs_list.push_back(coefs);
            }
            data += cols;
        }

        // NMS: buang kotak yang overlap
        std::vector<int> nms_result;
        cv::dnn::NMSBoxes(boxes, confidences, SCORE_THRESHOLD, NMS_THRESHOLD, nms_result);

        // Ukuran prototype mask (biasanya 160x160)
        int proto_h = protos.size[2];
        int proto_w = protos.size[3];
        // Reshape protos dari [1, 32, 160, 160] menjadi [32, 160*160]
        cv::Mat protos_2d = protos.reshape(1, NUM_MASK_COEFS); // [32, 160*160]

        std::vector<Detection::Ptr> detections;
        for (int i = 0; i < (int)nms_result.size(); i++)
        {
            int idx = nms_result[i];
            cv::Rect &bb = boxes[idx];

            // --- Hitung mask ---
            // 1. mask_coefs [1x32] × protos_2d [32×25600] = raw_mask [1×25600]
            cv::Mat coefs_mat(1, NUM_MASK_COEFS, CV_32FC1, mask_coefs_list[idx].data());
            cv::Mat raw_mask = coefs_mat * protos_2d; // [1, 160*160]
            raw_mask = raw_mask.reshape(1, proto_h);  // [160, 160]

            // 2. Sigmoid: ubah nilai mentah jadi probabilitas 0-1
            cv::exp(-raw_mask, raw_mask);
            raw_mask = 1.0f / (1.0f + raw_mask);

            // 3. Resize mask dari 160x160 ke ukuran gambar asli
            cv::Mat mask_full;
            cv::resize(raw_mask, mask_full, cv::Size(img.cols, img.rows));

            // 4. Crop mask sesuai bbox, lalu threshold jadi binary (0 atau 255)
            cv::Mat mask_final = cv::Mat::zeros(img.rows, img.cols, CV_8UC1);
            cv::Rect safe_bb(
                std::max(bb.x, 0), std::max(bb.y, 0),
                std::min(bb.width,  img.cols - std::max(bb.x, 0)),
                std::min(bb.height, img.rows - std::max(bb.y, 0))
            );
            if (safe_bb.width > 0 && safe_bb.height > 0)
            {
                cv::Mat roi = mask_full(safe_bb);
                cv::Mat roi_thresh;
                cv::threshold(roi, roi_thresh, 0.5, 255, cv::THRESH_BINARY);
                roi_thresh.convertTo(mask_final(safe_bb), CV_8UC1);
            }

            Eigen::Vector4d bbox(bb.x, bb.y, bb.x + bb.width, bb.y + bb.height);
            detections.push_back(std::make_shared<Detection>(class_ids[idx], confidences[idx], bbox, mask_final));
        }
        const auto t_end = clock::now();
        last_timing_.preprocess_ms = std::chrono::duration<double, std::milli>(t_pre - t_start).count();
        last_timing_.inference_ms = std::chrono::duration<double, std::milli>(t_inf - t_pre).count();
        last_timing_.postprocess_ms = std::chrono::duration<double, std::milli>(t_end - t_inf).count();
        return detections;
}

}

#endif // USE_TENSORRT
