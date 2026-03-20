#pragma once
#include <opencv2/opencv.hpp>
#include <string>

bool load_calibration(const std::string& path, cv::Mat& cam_matrix, cv::Mat& dist_coeffs);

bool save_calibration(const std::string& path, const cv::Mat& cam_matrix,
                      const cv::Mat& dist_coeffs, double rms, const cv::Size& img_size);
