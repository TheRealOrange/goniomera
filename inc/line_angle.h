#pragma once
#include <opencv2/opencv.hpp>

struct LineResult {
  bool found = false;
  double angle_deg = 0;
  double smooth_angle = 0;
  cv::Mat debug_gray;
  cv::Mat debug_canny;
  cv::Mat debug_hough;
  cv::Mat debug_fit;
};

// optional angle priors for weighting candidate lines
struct DetectionHints {
  bool has_prev_angle = false;
  double prev_angle = 0;
  bool has_ref_angle = false;
  double ref_angle = 0;
};

LineResult find_line_angle(const cv::Mat& roi, int thresh,
                           const DetectionHints& hints = {});
double normalize_angle(double a);

// exponential moving average tracker for line angle.
// smoothing_factor in [0,1]: 0 = ignore new data, 1 = no smoothing.
class AngleTracker {
  double smooth = 0;
  bool initialized = false;
  double alpha;

public:
  AngleTracker(double smoothing_factor = 0.3);
  void set_alpha(double a);
  double update(double raw_angle);
  void reset();
  double get() const;
};
