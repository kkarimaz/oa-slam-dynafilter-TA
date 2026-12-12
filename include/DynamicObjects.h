/**
* Dynamic object filtering for OA-SLAM (monocular).
*
* - DynamicFilteringSettings: the DynamicFiltering.* keys of the settings YAML.
* - BuildExclusionMask: image region (bbox or segmentation mask, dilated) whose
*   ORB features must not be used.
* - DynamicFrameLog: per-frame CSV logs (dynamic_frame_stats.csv,
*   dynamic_detections.csv) in the output folder.
*
* With DynamicFiltering.Enable: 0 (or the key missing) nothing here changes the
* behaviour of the system; only dynamic_frame_stats.csv is written.
*/

#ifndef DYNAMIC_OBJECTS_H
#define DYNAMIC_OBJECTS_H

#include <fstream>
#include <memory>
#include <string>
#include <unordered_set>
#include <vector>

#include <opencv2/core/core.hpp>

#include "ImageDetections.h"

namespace ORB_SLAM2
{

struct DynamicFilteringSettings
{
    enum Region { REGION_BBOX = 0, REGION_MASK = 1 };

    bool enable = false;
    std::unordered_set<int> classes = {0};  // COCO category ids treated as dynamic
    int region = REGION_BBOX;
    int dilation = 10;                      // px, applied to the exclusion region
    bool draw_ellipsoids = true;

    // Missing keys keep the defaults above; Enable defaults to 0.
    static DynamicFilteringSettings Load(const cv::FileStorage& fs);
    void Print() const;

    bool IsDynamic(unsigned int category_id) const {
        return enable && classes.count(static_cast<int>(category_id)) > 0;
    }
};


// Binary mask (CV_8UC1, image size, 255 = excluded) covering the given detections.
// Returns an empty Mat if there is no detection.
cv::Mat BuildExclusionMask(const std::vector<Detection::Ptr>& dets, const cv::Size& image_size,
                           int region, int dilation);


// One row of dynamic_detections.csv. Ellipsoid fields are NaN when no estimate
// exists for this frame (e.g. tracking not OK).
struct DynamicDetectionRecord
{
    int track_id = -1;
    Detection::Ptr det;
    double center[3];
    double axes[3];
    std::string depth_source = "none";
    DynamicDetectionRecord();
};

struct DynamicFrameStats
{
    size_t frame = 0;
    double timestamp = 0.0;
    int state = 0;
    size_t n_detections = 0;
    size_t n_dynamic = 0;
    long excluded_area_px = 0;
    long n_fast_candidates = 0;
    long n_fast_masked = 0;
    size_t n_keypoints = 0;
    size_t n_keypoints_in_dynamic = 0;
    double filter_ms = 0.0;
};

class DynamicFrameLog
{
public:
    // Files are created in `folder` on first write.
    explicit DynamicFrameLog(const std::string& folder);

    void Write(const DynamicFrameStats& stats, const std::vector<DynamicDetectionRecord>& records,
               int region);

private:
    void Open();

    std::string folder_;
    std::unique_ptr<std::ofstream> stats_file_;
    std::unique_ptr<std::ofstream> dets_file_;
};

} // namespace ORB_SLAM2

#endif // DYNAMIC_OBJECTS_H
