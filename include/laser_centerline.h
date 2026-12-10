#pragma once

#include <opencv2/imgproc.hpp>
#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace laser_centerline {

struct Settings {
    int backgroundOffset = 9;       // 峰中心到估计背景的距离，单位为像素
    float minContrast = 14.f;       // 8 位灰度中，峰至少要比两侧背景高多少
    float motionCost = 0.85f;       // 相邻原始列之间，纵向移动一像素的代价
    float restartCost = 6.f;        // 开始新段的代价，用于抑制孤立亮点
};

namespace detail {
struct Peak {
    float y;
    float reward;
};
struct Node {
    float y;
    float score;
    int parent;
};

inline std::vector<Peak> findPeaks(const uchar* column, int rows, int threshold,
                                   const Settings& s) {
    std::vector<Peak> peaks;
    const int d = s.backgroundOffset;
    for (int first = 1; first + 1 < rows; ) {
        int last = first;
        while (last + 1 < rows && column[last + 1] == column[first]) ++last;
        const int mid = (first + last) / 2;
        const int top = column[first];
        const bool isPeak = last + 1 < rows && top > column[first - 1]
                         && top > column[last + 1];
        first = last + 1;
        if (!isPeak || mid < d || mid >= rows - d) continue;

        // 要求峰比两侧都亮，减小宽亮斑或亮斑边缘的响应。
        const int bg = std::max(column[mid - d], column[mid + d]);
        const float contrast = static_cast<float>(top - bg);
        if (contrast < s.minContrast) continue;

        // 只对当前峰连续的上半部求扣背景重心，遇谷即停。
        const float half = bg + 0.5f * contrast;
        int lo = mid, hi = mid;
        while (lo > mid - d && column[lo - 1] >= half
               && column[lo - 1] <= column[lo]) --lo;
        while (hi < mid + d && column[hi + 1] >= half
               && column[hi + 1] <= column[hi]) ++hi;
        float weight = 0.f, moment = 0.f;
        for (int y = lo; y <= hi; ++y) {
            const float w = static_cast<float>(column[y] - bg);
            weight += w;
            moment += w * y;
        }
        // threshold 是强峰的对比度参考值。弱峰仍可由邻列支持。
        const float reference = std::max(s.minContrast, static_cast<float>(threshold));
        peaks.push_back({moment / weight, 0.5f + std::min(1.f, contrast / reference)});
    }
    return peaks;
}
} // namespace detail

// roi 为空时使用整帧；返回值始终为原图坐标。输入为 8 位灰度或 BGR 图像。
inline std::vector<cv::Point2f> extract(const cv::Mat& img, int threshold,
                                        int colorChannel, int samplingStep,
                                        cv::Rect roi = {}, const Settings& s = Settings()) {
    if (img.empty()) return {};
    CV_Assert(img.type() == CV_8UC1 || img.type() == CV_8UC3);
    CV_Assert(samplingStep > 0 && s.backgroundOffset > 0 && s.minContrast > 0
              && s.motionCost > 0 && s.restartCost > 0);
    const cv::Rect frame(0, 0, img.cols, img.rows);
    roi = roi.empty() ? frame : roi & frame;
    if (roi.empty()) return {};

    cv::Mat gray;
    if (img.channels() == 3) {
        const int channel = colorChannel >= 0 && colorChannel < 3 ? colorChannel : 0;
        cv::extractChannel(img, gray, channel);
        cv::normalize(gray, gray, 0, 255, cv::NORM_MINMAX);
    } else {
        gray = img;
    }
    cv::Mat blurred, columns;
    cv::GaussianBlur(gray(roi), blurred, cv::Size(3, 3), 0.8);
    cv::transpose(blurred, columns);  // 原图的一列成为连续内存

    // 状态 0 表示该列缺测。每个非零状态对应一个实际观测到的峰。
    std::vector<std::vector<detail::Node>> path;
    std::vector<detail::Node> initial{{0.f, 0.f, 0}};
    path.reserve(roi.width);
    for (int x = 0; x < roi.width; ++x) {
        const auto& prev = x == 0 ? initial : path.back();
        std::vector<detail::Node> next{{0.f, prev[0].score, 0}};
        for (int i = 1; i < static_cast<int>(prev.size()); ++i) {
            if (prev[i].score > next[0].score) next[0] = {0.f, prev[i].score, i};
        }
        for (const auto& peak : detail::findPeaks(columns.ptr<uchar>(x), roi.height, threshold, s)) {
            float best = prev[0].score - s.restartCost;
            int parent = 0;
            for (int i = 1; i < static_cast<int>(prev.size()); ++i) {
                const float score = prev[i].score - s.motionCost * std::abs(peak.y - prev[i].y);
                if (score > best) { best = score; parent = i; }
            }
            next.push_back({peak.y, best + peak.reward, parent});
        }
        path.push_back(std::move(next));
    }
    const auto& tail = path.back();
    int state = static_cast<int>(std::max_element(tail.begin(), tail.end(),
        [](const detail::Node& a, const detail::Node& b) { return a.score < b.score; }) - tail.begin());
    std::vector<cv::Point2f> points;
    for (int x = roi.width - 1; x >= 0; --x) {
        const auto& node = path[x][state];
        if (state != 0 && x % samplingStep == 0)
            points.emplace_back(static_cast<float>(roi.x + x), roi.y + node.y);
        state = node.parent;
    }
    std::reverse(points.begin(), points.end());
    return points;
}
} // namespace laser_centerline