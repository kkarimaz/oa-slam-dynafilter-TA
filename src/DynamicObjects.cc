/**
* Dynamic object filtering for OA-SLAM (monocular). See DynamicObjects.h.
*/

#include "DynamicObjects.h"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>

#include <opencv2/imgproc/imgproc.hpp>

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

    return s;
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
