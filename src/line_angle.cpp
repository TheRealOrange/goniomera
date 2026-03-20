#include "line_angle.h"
#include <cmath>
#include <algorithm>
#include <numeric>

// gaussian weight centered on target_angle with given sigma (degrees)
static double angle_weight(double seg_angle, double target, double sigma) {
  double delta = normalize_angle(seg_angle - target);
  return std::exp(-(delta * delta) / (2.0 * sigma * sigma));
}

LineResult find_line_angle(const cv::Mat& roi, int thresh,
                           const DetectionHints& hints) {
  LineResult res;

  cv::Mat gray, blurred;
  if (roi.channels() == 3)
    cv::cvtColor(roi, gray, cv::COLOR_BGR2GRAY);
  else
    gray = roi.clone();
  res.debug_gray = gray.clone();

  cv::GaussianBlur(gray, blurred, {5, 5}, 0);

  // canny edge detection using thresh as the lower bound
  cv::Mat edges;
  cv::Canny(blurred, edges, thresh, thresh * 2.5);
  res.debug_canny = edges.clone();

  // dilate slightly to bridge small gaps in edges
  cv::Mat dilate_kernel = cv::getStructuringElement(cv::MORPH_RECT, {3, 3});
  cv::dilate(edges, edges, dilate_kernel, cv::Point(-1, -1), 1);

  // find line segments via probabilistic hough transform
  // min length proportional to roi size, small max gap to allow bridging
  int min_len = std::max(20, std::min(edges.cols, edges.rows) / 4);
  int max_gap = 8;
  std::vector<cv::Vec4i> segments;
  cv::HoughLinesP(edges, segments, 1, CV_PI / 180, thresh / 2,
                  min_len, max_gap);

  // draw all detected segments on the hough debug image
  cv::cvtColor(edges, res.debug_hough, cv::COLOR_GRAY2BGR);
  for (auto& s : segments)
    cv::line(res.debug_hough, {s[0], s[1]}, {s[2], s[3]}, {80, 80, 80}, 1);

  if (segments.empty()) {
    // fallback to direct edge pixel fitting if no hough segments
    std::vector<cv::Point> pts;
    pts.reserve(edges.total() / 4);
    for (int r = 0; r < edges.rows; r++)
      for (int c = 0; c < edges.cols; c++)
        if (edges.at<uchar>(r, c))
          pts.push_back({c, r});

    cv::cvtColor(edges, res.debug_fit, cv::COLOR_GRAY2BGR);
    if (pts.size() < 30) {
      res.found = false;
      return res;
    }

    cv::Vec4f fit;
    cv::fitLine(pts, fit, cv::DIST_HUBER, 0, 0.01, 0.01);
    res.angle_deg = std::atan2(fit[1], fit[0]) * 180.0 / M_PI;
    res.found = true;

    double rad = res.angle_deg * M_PI / 180.0;
    int len = std::max(edges.cols, edges.rows);
    cv::Point ctr((int)fit[2], (int)fit[3]);
    cv::Point p1(ctr.x - (int)(cos(rad) * len), ctr.y - (int)(sin(rad) * len));
    cv::Point p2(ctr.x + (int)(cos(rad) * len), ctr.y + (int)(sin(rad) * len));
    cv::line(res.debug_fit, p1, p2, {0, 0, 255}, 1);
    cv::circle(res.debug_fit, ctr, 3, {0, 255, 0}, -1);
    return res;
  }

  // score each segment by length and angular proximity to priors
  // prev_angle weighted tighter (15 deg sigma), ref_angle wider (30 deg)
  std::vector<double> scores(segments.size());
  for (size_t i = 0; i < segments.size(); i++) {
    auto& s = segments[i];
    double dx = s[2] - s[0];
    double dy = s[3] - s[1];
    double length = std::sqrt(dx * dx + dy * dy);
    double seg_angle = std::atan2(dy, dx) * 180.0 / M_PI;

    double score = length;
    if (hints.has_prev_angle)
      score *= angle_weight(seg_angle, hints.prev_angle, 15.0);
    if (hints.has_ref_angle)
      score *= angle_weight(seg_angle, hints.ref_angle, 30.0);

    scores[i] = score;
  }

  // select top scoring segments (top 30% or at least 1)
  std::vector<size_t> indices(segments.size());
  std::iota(indices.begin(), indices.end(), 0);
  std::sort(indices.begin(), indices.end(),
            [&](size_t a, size_t b) { return scores[a] > scores[b]; });

  size_t keep = std::max<size_t>(1, segments.size() * 3 / 10);
  keep = std::min(keep, indices.size());

  // collect edge pixels along the selected segments using a mask
  cv::Mat seg_mask = cv::Mat::zeros(edges.size(), CV_8UC1);
  for (size_t i = 0; i < keep; i++) {
    auto& s = segments[indices[i]];
    cv::line(seg_mask, {s[0], s[1]}, {s[2], s[3]}, 255, 3);
    // highlight kept segments on the hough debug image
    cv::line(res.debug_hough, {s[0], s[1]}, {s[2], s[3]}, {0, 255, 0}, 1);
  }

  // intersect with actual edge pixels so we fit on real edge data
  cv::Mat combined;
  cv::bitwise_and(edges, seg_mask, combined);

  std::vector<cv::Point> pts;
  pts.reserve(combined.total() / 4);
  for (int r = 0; r < combined.rows; r++)
    for (int c = 0; c < combined.cols; c++)
      if (combined.at<uchar>(r, c))
        pts.push_back({c, r});

  cv::cvtColor(edges, res.debug_fit, cv::COLOR_GRAY2BGR);

  if (pts.size() < 30) {
    res.found = false;
    return res;
  }

  // robust fit using huber distance to reject outliers
  cv::Vec4f fit;
  cv::fitLine(pts, fit, cv::DIST_HUBER, 0, 0.01, 0.01);
  res.angle_deg = std::atan2(fit[1], fit[0]) * 180.0 / M_PI;
  res.found = true;

  double rad = res.angle_deg * M_PI / 180.0;
  int len = std::max(edges.cols, edges.rows);
  cv::Point ctr((int)fit[2], (int)fit[3]);
  cv::Point p1(ctr.x - (int)(cos(rad) * len), ctr.y - (int)(sin(rad) * len));
  cv::Point p2(ctr.x + (int)(cos(rad) * len), ctr.y + (int)(sin(rad) * len));
  cv::line(res.debug_fit, p1, p2, {0, 0, 255}, 1);
  cv::circle(res.debug_fit, ctr, 3, {0, 255, 0}, -1);

  return res;
}

double normalize_angle(double a) {
  while (a > 90.0) a -= 180.0;
  while (a < -90.0) a += 180.0;
  return a;
}

AngleTracker::AngleTracker(double smoothing_factor) : alpha(smoothing_factor) {}

void AngleTracker::set_alpha(double a) { alpha = a; }

// smooth the angle while handling the ±90 wraparound.
// we compute the shortest angular delta and apply EMA to that.
double AngleTracker::update(double raw_angle) {
  raw_angle = normalize_angle(raw_angle);
  if (!initialized) {
    smooth = raw_angle;
    initialized = true;
    return smooth;
  }

  double delta = raw_angle - smooth;
  while (delta > 90.0) delta -= 180.0;
  while (delta < -90.0) delta += 180.0;

  smooth += alpha * delta;
  smooth = normalize_angle(smooth);
  return smooth;
}

void AngleTracker::reset() { initialized = false; smooth = 0; }
double AngleTracker::get() const { return smooth; }
