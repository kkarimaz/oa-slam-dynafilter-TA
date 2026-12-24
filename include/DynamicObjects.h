/**
* Dynamic object filtering for OA-SLAM (monocular).
*
* - DynamicFilteringSettings: the DynamicFiltering.* keys of the settings YAML.
* - BuildExclusionMask: image region (bbox or segmentation mask, dilated) whose
*   ORB features must not be used.
* - DynamicObjectTracker: dynamic tracks with a per-frame ellipsoid estimate,
*   kept apart from the map (visualization and log only).
* - DynamicFrameLog: per-frame CSV logs (dynamic_frame_stats.csv,
*   dynamic_detections.csv) in the output folder.
*
* With DynamicFiltering.Enable: 0 (or the key missing) nothing here changes the
* behaviour of the system; only dynamic_frame_stats.csv is written.
*/

#ifndef DYNAMIC_OBJECTS_H
#define DYNAMIC_OBJECTS_H

#include <deque>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <unordered_set>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core/core.hpp>
#include <opencv2/features2d/features2d.hpp>

#include "ImageDetections.h"
#include "Utils.h"

namespace ORB_SLAM2
{

class MapPoint;

struct DynamicFilteringSettings
{
    enum Region { REGION_BBOX = 0, REGION_MASK = 1 };

    bool enable = false;
    std::unordered_set<int> classes = {0};  // COCO category ids treated as dynamic
    int region = REGION_BBOX;
    int dilation = 10;                      // px, applied to the exclusion region
    bool draw_ellipsoids = true;
    // true: keep all features while the map is not initialized (dynamic detections still
    // never become objects). For sequences where the excluded region prevents initialization.
    bool skip_during_init = false;

    // Missing keys keep the defaults above; Enable defaults to 0. Environment variables
    // (0/1) override the YAML, to compare variants with the same binary and settings file:
    // OASLAM_DYNAMIC_FILTER (Enable), OASLAM_DYNAMIC_REGION (Region),
    // OASLAM_DYNAMIC_SKIP_INIT (SkipDuringInit).
    static DynamicFilteringSettings Load(const cv::FileStorage& fs);
    void Print() const;
    // "EFFECTIVE <variable>=<value>" lines, parsed by the oa3 harness.
    void PrintEffective() const;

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

// A dynamic object followed over frames. It lives only here: it is never an
// ObjectTrack nor a MapObject, so it is invisible to every optimization and to
// relocalization. Units of center/axes are the SLAM map units (no metric scale).
struct DynamicTrack
{
    int id = -1;
    unsigned int category_id = 0;
    BBox2 last_bbox;
    size_t last_seen_frame = 0;
    bool has_ellipsoid = false;
    size_t last_estimate_frame = 0;                     // frame of the last ellipsoid update
    Eigen::Vector3d center = Eigen::Vector3d::Zero();   // world frame
    Eigen::Vector3d axes = Eigen::Vector3d::Zero();     // half-axes
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();    // orientation (world)
    std::deque<Eigen::Vector3d> trail;                  // recent centers
    std::string depth_source = "none";
};

class DynamicObjectTracker
{
public:
    // exclusion_dilation: DynamicFiltering.Dilation, to skip the excluded band under the bbox.
    DynamicObjectTracker(double min_iou, int max_frames_unseen, int exclusion_dilation);

    // Associate the dynamic detections of a frame to tracks (Hungarian on 2D IoU,
    // same category) and update the per-frame ellipsoid estimate. Must be called on
    // every frame, also without dynamic detection, so that old tracks expire and
    // the viewer only shows objects estimated in the current frame.
    // Tcw: 4x4 CV_32F camera pose, empty if tracking is not OK (no estimate then).
    // keys/map_points/outliers: current Frame features, used for the depth estimate.
    // Returns one log record per detection, in the order of `dets`.
    std::vector<DynamicDetectionRecord> Update(size_t frame, const std::vector<Detection::Ptr>& dets,
                                               const cv::Mat& Tcw, const Eigen::Matrix3d& K,
                                               const std::vector<cv::KeyPoint>& keys,
                                               const std::vector<MapPoint*>& map_points,
                                               const std::vector<bool>& outliers,
                                               double mean_depth);

    // Thread-safe copy for the viewer, with the index of the last processed frame
    // taken under the same lock.
    std::vector<DynamicTrack> GetTracks(size_t* last_frame = nullptr) const;

    // Map reset: the world frame changes, drop everything.
    void Reset();

private:
    // Depth of the object: median depth of the static map points in a band just
    // below the bbox (the floor at the object's feet); fallback to the mean scene depth.
    double EstimateDepth(const BBox2& bb, const Matrix34d& Rt,
                         const std::vector<cv::KeyPoint>& keys, const std::vector<MapPoint*>& map_points,
                         const std::vector<bool>& outliers, double mean_depth, std::string& source) const;

    double min_iou_;
    int max_frames_unseen_;
    int exclusion_dilation_;
    int next_id_ = 0;
    size_t last_frame_ = 0;
    std::vector<DynamicTrack> tracks_;
    mutable std::mutex mutex_;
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
