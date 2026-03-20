#include "calibration.h"
#include <nlohmann/json.hpp>
#include <fstream>

using json = nlohmann::json;

static json mat_to_json(const cv::Mat& m) {
  json arr = json::array();
  cv::Mat d;
  m.convertTo(d, CV_64F);
  for (int r = 0; r < d.rows; r++) {
    json row = json::array();
    for (int c = 0; c < d.cols; c++)
      row.push_back(d.at<double>(r, c));
    arr.push_back(row);
  }
  return arr;
}

static cv::Mat json_to_mat(const json& j) {
  int rows = j.size();
  int cols = j[0].size();
  cv::Mat m(rows, cols, CV_64F);
  for (int r = 0; r < rows; r++)
    for (int c = 0; c < cols; c++)
      m.at<double>(r, c) = j[r][c].get<double>();
  return m;
}

bool load_calibration(const std::string& path, cv::Mat& cam_matrix, cv::Mat& dist_coeffs) {
  std::ifstream f(path);
  if (!f.is_open()) return false;
  try {
    json j = json::parse(f);
    cam_matrix = json_to_mat(j["camera_matrix"]);
    dist_coeffs = json_to_mat(j["dist_coeffs"]);
    return true;
  } catch (...) {
    return false;
  }
}

bool save_calibration(const std::string& path, const cv::Mat& cam_matrix,
                      const cv::Mat& dist_coeffs, double rms, const cv::Size& img_size) {
  json j;
  j["camera_matrix"] = mat_to_json(cam_matrix);
  j["dist_coeffs"] = mat_to_json(dist_coeffs);
  j["rms_error"] = rms;
  j["image_width"] = img_size.width;
  j["image_height"] = img_size.height;
  std::ofstream f(path);
  if (!f.is_open()) return false;
  f << j.dump(2) << std::endl;
  return f.good();
}
