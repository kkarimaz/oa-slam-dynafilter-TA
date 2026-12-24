/**
* Dynamic object filtering for OA-SLAM (monocular). See DynamicObjects.h.
*/

#include "DynamicObjects.h"
#include "MapPoint.h"
#include "oa3_params.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>

#include <opencv2/imgproc/imgproc.hpp>
#include <dlib/optimization/max_cost_assignment.h>

namespace ORB_SLAM2
{

DynamicFilteringSettings DynamicFilteringSettings::Load(const cv::FileStorage& fs)
{
    DynamicFilteringSettings s;

    cv::FileNode n = fs["DynamicFiltering.Enable"];
    if (!n.empty())
        s.enable = static_cast<int>(n) != 0;

    n = fs["DynamicFiltering.Classes"];
    if (!n.empty()) {
        s.classes.clear();
        if (n.isSeq()) {
            for (auto it = n.begin(); it != n.end(); ++it)
                s.classes.insert(static_cast<int>(*it));
        } else {
            s.classes.insert(static_cast<int>(n));
        }
    }

    n = fs["DynamicFiltering.Region"];
    if (!n.empty())
        s.region = static_cast<int>(n) == REGION_MASK ? REGION_MASK : REGION_BBOX;

    n = fs["DynamicFiltering.Dilation"];
    if (!n.empty())
        s.dilation = std::max(0, static_cast<int>(n));

    n = fs["DynamicFiltering.DrawEllipsoids"];
    if (!n.empty())
        s.draw_ellipsoids = static_cast<int>(n) != 0;

    n = fs["DynamicFiltering.SkipDuringInit"];
    if (!n.empty())
        s.skip_during_init = static_cast<int>(n) != 0;

    s.enable = oa3::env_int("OASLAM_DYNAMIC_FILTER", s.enable ? 1 : 0) != 0;
    s.region = oa3::env_int("OASLAM_DYNAMIC_REGION", s.region) == REGION_MASK ? REGION_MASK : REGION_BBOX;
    s.skip_during_init = oa3::env_int("OASLAM_DYNAMIC_SKIP_INIT", s.skip_during_init ? 1 : 0) != 0;

    return s;
}

void DynamicFilteringSettings::PrintEffective() const
{
    std::cout << "EFFECTIVE OASLAM_DYNAMIC_FILTER=" << (enable ? 1 : 0) << "\n"
              << "EFFECTIVE OASLAM_DYNAMIC_REGION=" << region << "\n"
              << "EFFECTIVE OASLAM_DYNAMIC_SKIP_INIT=" << (skip_during_init ? 1 : 0) << std::endl;
}

void DynamicFilteringSettings::Print() const
{
    std::cout << "\nDynamic Filtering Parameters:\n";
    std::cout << "- Enable: " << (enable ? 1 : 0) << "\n";
    if (!enable)
        return;
    std::vector<int> sorted(classes.begin(), classes.end());
    std::sort(sorted.begin(), sorted.end());
    std::cout << "- Classes:";
    for (int c : sorted)
        std::cout << " " << c;
    std::cout << "\n";
    std::cout << "- Region: " << (region == REGION_MASK ? "mask" : "bbox") << "\n";
    std::cout << "- Dilation: " << dilation << " px\n";
    std::cout << "- DrawEllipsoids: " << (draw_ellipsoids ? 1 : 0) << "\n";
    std::cout << "- SkipDuringInit: " << (skip_during_init ? 1 : 0) << "\n";
}


cv::Mat BuildExclusionMask(const std::vector<Detection::Ptr>& dets, const cv::Size& image_size,
                           int region, int dilation)
{
    if (dets.empty())
        return cv::Mat();

    cv::Mat mask = cv::Mat::zeros(image_size, CV_8UC1);
    const cv::Rect image_rect(0, 0, image_size.width, image_size.height);
    for (const auto& det : dets) {
        const bool has_mask = !det->mask.empty() && det->mask.size() == image_size &&
                              det->mask.type() == CV_8UC1;
        if (region == DynamicFilteringSettings::REGION_MASK && has_mask) {
            mask |= det->mask;
        } else {
            // bbox region, also the fallback when no segmentation mask is available
            cv::Rect r(cv::Point(static_cast<int>(std::floor(det->bbox[0])),
                                 static_cast<int>(std::floor(det->bbox[1]))),
                       cv::Point(static_cast<int>(std::ceil(det->bbox[2])) + 1,
                                 static_cast<int>(std::ceil(det->bbox[3])) + 1));
            r &= image_rect;
            if (r.area() > 0)
                mask(r).setTo(255);
        }
    }

    if (dilation > 0) {
        cv::Mat kernel = cv::getStructuringElement(cv::MORPH_RECT,
                                                   cv::Size(2 * dilation + 1, 2 * dilation + 1));
        cv::dilate(mask, mask, kernel);
    }
    return mask;
}


DynamicDetectionRecord::DynamicDetectionRecord()
{
    const double nan = std::numeric_limits<double>::quiet_NaN();
    for (int i = 0; i < 3; ++i) {
        center[i] = nan;
        axes[i] = nan;
    }
}


namespace
{
// Depth (camera z) half-axis as a fraction of the horizontal half-axis, per category.
double DepthRatioPrior(unsigned int category_id)
{
    switch (category_id) {
        case 0: return 0.5;    // person: thinner than wide
        default: return 1.0;
    }
}

const double kEmaAlpha = 0.5;        // weight of the new measurement
const size_t kTrailLength = 30;      // centers kept for the viewer
const size_t kMinDepthPoints = 5;    // map points needed for the floor depth
}

DynamicObjectTracker::DynamicObjectTracker(double min_iou, int max_frames_unseen, int exclusion_dilation)
    : min_iou_(min_iou), max_frames_unseen_(max_frames_unseen), exclusion_dilation_(exclusion_dilation)
{
}

double DynamicObjectTracker::EstimateDepth(const BBox2& bb, const Matrix34d& Rt,
                                           const std::vector<cv::KeyPoint>& keys,
                                           const std::vector<MapPoint*>& map_points,
                                           const std::vector<bool>& outliers,
                                           double mean_depth, std::string& source) const
{
    // Band under the bbox bottom edge, starting after the dilated excluded region
    // (no feature exists there) and as wide as the dilated bbox. These are static points.
    const double h = bb[3] - bb[1];
    const double y_min = bb[3] + exclusion_dilation_;
    const double y_max = y_min + std::max(40.0, 0.3 * h);
    const double x_min = bb[0] - exclusion_dilation_;
    const double x_max = bb[2] + exclusion_dilation_;
    std::vector<double> depths;
    for (size_t i = 0; i < keys.size() && i < map_points.size(); ++i) {
        MapPoint* mp = map_points[i];
        if (!mp || (i < outliers.size() && outliers[i]) || mp->isBad())
            continue;
        const auto& pt = keys[i].pt;
        if (pt.x < x_min || pt.x > x_max || pt.y < y_min || pt.y > y_max)
            continue;
        cv::Mat X = mp->GetWorldPos();
        Eigen::Vector4d Xh(X.at<float>(0), X.at<float>(1), X.at<float>(2), 1.0);
        double z = Rt.row(2).dot(Xh);
        if (z > 0)
            depths.push_back(z);
    }
    if (depths.size() >= kMinDepthPoints) {
        std::nth_element(depths.begin(), depths.begin() + depths.size() / 2, depths.end());
        source = "floor";
        return depths[depths.size() / 2];
    }
    if (mean_depth > 0 && std::isfinite(mean_depth)) {
        source = "mean";
        return mean_depth;
    }
    source = "none";
    return -1.0;
}

std::vector<DynamicDetectionRecord> DynamicObjectTracker::Update(
    size_t frame, const std::vector<Detection::Ptr>& dets, const cv::Mat& Tcw, const Eigen::Matrix3d& K,
    const std::vector<cv::KeyPoint>& keys, const std::vector<MapPoint*>& map_points,
    const std::vector<bool>& outliers, double mean_depth)
{
    std::unique_lock<std::mutex> lock(mutex_);
    last_frame_ = frame;

    // Drop tracks not seen for too long
    tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(), [&](const DynamicTrack& t) {
                      return static_cast<long>(frame) - static_cast<long>(t.last_seen_frame) > max_frames_unseen_;
                  }),
                  tracks_.end());

    // Hungarian assignment on 2D IoU with the last bbox (same category only)
    std::vector<long> assignment;
    const long m = static_cast<long>(std::max(dets.size(), tracks_.size()));
    dlib::matrix<long> cost = dlib::zeros_matrix<long>(m, m);
    for (size_t di = 0; di < dets.size(); ++di) {
        for (size_t ti = 0; ti < tracks_.size(); ++ti) {
            if (tracks_[ti].category_id != dets[di]->category_id)
                continue;
            double iou = bboxes_iou(tracks_[ti].last_bbox, dets[di]->bbox);
            if (iou >= min_iou_)
                cost(di, ti) = static_cast<long>(iou * 1000);
        }
    }
    if (m > 0)
        assignment = dlib::max_cost_assignment(cost);

    const bool has_pose = Tcw.rows == 4 && Tcw.cols == 4;
    Matrix34d Rt = Matrix34d::Zero();
    Eigen::Matrix3d Rwc = Eigen::Matrix3d::Identity();
    Eigen::Vector3d twc = Eigen::Vector3d::Zero();
    if (has_pose) {
        Rt = cvToEigenMatrix<double, float, 3, 4>(Tcw);
        Rwc = Rt.block<3, 3>(0, 0).transpose();
        twc = -Rwc * Rt.col(3);
    }

    const long n_old_tracks = static_cast<long>(tracks_.size());
    std::vector<DynamicDetectionRecord> records;
    records.reserve(dets.size());
    for (size_t di = 0; di < dets.size(); ++di) {
        const auto& det = dets[di];
        DynamicTrack* tr = nullptr;
        if (di < assignment.size() && assignment[di] < n_old_tracks && cost(di, assignment[di]) > 0) {
            tr = &tracks_[assignment[di]];
        } else {
            DynamicTrack t;
            t.id = next_id_++;
            t.category_id = det->category_id;
            tracks_.push_back(t);
            tr = &tracks_.back();   // only used in this iteration (push_back may reallocate)
        }
        tr->last_bbox = det->bbox;
        tr->last_seen_frame = frame;

        DynamicDetectionRecord rec;
        rec.det = det;
        rec.track_id = tr->id;

        if (has_pose) {
            std::string source;
            double z = EstimateDepth(det->bbox, Rt, keys, map_points, outliers, mean_depth, source);
            if (z > 0) {
                const double fx = K(0, 0), fy = K(1, 1), cx = K(0, 2), cy = K(1, 2);
                const double u = 0.5 * (det->bbox[0] + det->bbox[2]);
                const double v = 0.5 * (det->bbox[1] + det->bbox[3]);
                const double a = 0.5 * (det->bbox[2] - det->bbox[0]) * z / fx;
                const double b = 0.5 * (det->bbox[3] - det->bbox[1]) * z / fy;
                const double c = a * DepthRatioPrior(det->category_id);
                // The floor points are at the object's feet, so z is taken as the depth of its center.
                Eigen::Vector3d Xc((u - cx) / fx * z, (v - cy) / fy * z, z);
                Eigen::Vector3d center = Rwc * Xc + twc;
                Eigen::Vector3d axes(a, b, c);
                if (tr->has_ellipsoid) {
                    tr->center = kEmaAlpha * center + (1.0 - kEmaAlpha) * tr->center;
                    tr->axes = kEmaAlpha * axes + (1.0 - kEmaAlpha) * tr->axes;
                } else {
                    tr->center = center;
                    tr->axes = axes;
                    tr->has_ellipsoid = true;
                }
                tr->R = Rwc;   // aligned with the current view
                tr->last_estimate_frame = frame;
                tr->depth_source = source;
                tr->trail.push_back(tr->center);
                if (tr->trail.size() > kTrailLength)
                    tr->trail.pop_front();
                for (int k = 0; k < 3; ++k) {
                    rec.center[k] = tr->center[k];
                    rec.axes[k] = tr->axes[k];
                }
                rec.depth_source = source;
            }
        }
        records.push_back(rec);
    }
    return records;
}

std::vector<DynamicTrack> DynamicObjectTracker::GetTracks(size_t* last_frame) const
{
    std::unique_lock<std::mutex> lock(mutex_);
    if (last_frame)
        *last_frame = last_frame_;
    return tracks_;
}

void DynamicObjectTracker::Reset()
{
    std::unique_lock<std::mutex> lock(mutex_);
    tracks_.clear();
}


DynamicFrameLog::DynamicFrameLog(const std::string& folder)
    : folder_(folder)
{
}

void DynamicFrameLog::Open()
{
    stats_file_.reset(new std::ofstream(folder_ + "dynamic_frame_stats.csv"));
    *stats_file_ << "frame,timestamp,state,n_detections,n_dynamic,excluded_area_px,"
                    "n_fast_candidates,n_fast_masked,n_keypoints,n_keypoints_in_dynamic,filter_ms\n";
    dets_file_.reset(new std::ofstream(folder_ + "dynamic_detections.csv"));
    *dets_file_ << "frame,timestamp,track_id,category_id,score,x1,y1,x2,y2,region,mask_area_px,"
                   "center_x,center_y,center_z,axis_a,axis_b,axis_c,depth_source\n";
}

void DynamicFrameLog::Write(const DynamicFrameStats& s, const std::vector<DynamicDetectionRecord>& records,
                            int region)
{
    if (!stats_file_)
        Open();

    std::ofstream& f = *stats_file_;
    f << s.frame << ',' << std::fixed << std::setprecision(6) << s.timestamp << ','
      << s.state << ',' << s.n_detections << ',' << s.n_dynamic << ',' << s.excluded_area_px << ','
      << s.n_fast_candidates << ',' << s.n_fast_masked << ',' << s.n_keypoints << ','
      << s.n_keypoints_in_dynamic << ',' << std::setprecision(3) << s.filter_ms << '\n';

    std::ofstream& g = *dets_file_;
    for (const auto& r : records) {
        const auto& d = r.det;
        const bool use_mask = region == DynamicFilteringSettings::REGION_MASK && !d->mask.empty();
        long area = 0;
        if (use_mask)
            area = cv::countNonZero(d->mask);
        else
            area = static_cast<long>(std::max(0.0, d->bbox[2] - d->bbox[0]) *
                                     std::max(0.0, d->bbox[3] - d->bbox[1]));
        g << s.frame << ',' << std::fixed << std::setprecision(6) << s.timestamp << ','
          << r.track_id << ',' << d->category_id << ',' << std::setprecision(4) << d->score << ','
          << std::setprecision(1) << d->bbox[0] << ',' << d->bbox[1] << ',' << d->bbox[2] << ','
          << d->bbox[3] << ',' << (use_mask ? "mask" : "bbox") << ',' << area << ','
          << std::setprecision(5) << r.center[0] << ',' << r.center[1] << ',' << r.center[2] << ','
          << r.axes[0] << ',' << r.axes[1] << ',' << r.axes[2] << ',' << r.depth_source << '\n';
    }

    // Tracking is never destroyed at exit, so flush every frame to keep the logs complete.
    f.flush();
    g.flush();
}

} // namespace ORB_SLAM2
