#include <SDL3/SDL.h>
#include <SDL3/SDL_main.h>
#include <opencv2/opencv.hpp>

#include <string>
#include <vector>
#include <algorithm>
#include <cctype>

#include "calibration.h"
#include "line_angle.h"
#include "plot.h"
#include "utils.h"

enum Mode { SETUP, MEASURE, CALIBRATE };

struct Layout {
  SDL_FRect cam;
  SDL_FRect panel;
  float thumb_h;
  float scale;
};

static Layout compute_layout(int win_w, int win_h, int frame_w, int frame_h,
                             int n_thumbs, bool show_panel) {
  Layout l = {};
  if (frame_w == 0 || frame_h == 0) {
    l.cam = {0, 0, (float)win_w, (float)win_h};
    l.scale = 1.0f;
    l.panel = {0, 0, 0, 0};
    l.thumb_h = 0;
    return l;
  }

  float avail_w = (float)win_w;
  float avail_h = (float)win_h;

  if (show_panel) {
    l.thumb_h = (float)win_h / n_thumbs;
    float panel_w = l.thumb_h;
    avail_w -= panel_w;
    l.panel = {avail_w, 0, panel_w, (float)win_h};
  } else {
    l.panel = {0, 0, 0, 0};
    l.thumb_h = 0;
  }

  // fit frame into available area preserving aspect ratio
  l.scale = std::min(avail_w / frame_w, avail_h / frame_h);
  float disp_w = frame_w * l.scale;
  float disp_h = frame_h * l.scale;
  float ox = (avail_w - disp_w) / 2.0f;
  float oy = (avail_h - disp_h) / 2.0f;
  l.cam = {ox, oy, disp_w, disp_h};

  return l;
}

static void draw_tooltips(SDL_Renderer* r, int win_w, int win_h,
                          Mode mode, bool rectified, double alpha,
                          int roi_half_w, int roi_half_h,
                          int roi_offset_x, int roi_offset_y,
                          int exposure_offset) {
  float y = win_h - 26.0f;
  float step = 18.0f;
  float s = 1.5f;

  std::vector<std::string> tips;
  if (mode == CALIBRATE) {
    tips.push_back("q:quit  +/-:thresh  n/p:switch cam");
    tips.push_back("space:capture  s:save  r:back");
  } else if (mode == MEASURE) {
    char buf[256];
    tips.push_back("q:quit  +/-:thresh  [/]:exposure  shift+c:reset roi  n/p:switch cam");
    tips.push_back("h/l:roi height  j/k:roi width  shift:move roi");
    tips.push_back("space:set rel ref  c:clear rel ref  r:reset");
    snprintf(buf, sizeof(buf), "a/d:smooth(%.2f)  roi %dx%d @(%+d,%+d)  exp %+d",
             alpha, roi_half_w * 2, roi_half_h * 2,
             roi_offset_x, roi_offset_y, exposure_offset);
    tips.push_back(buf);
  } else {
    char buf[256];
    tips.push_back("q:quit  +/-:thresh  [/]:exposure  shift+c:reset roi  n/p:switch cam");
    tips.push_back("h/l:roi height  j/k:roi width  shift:move roi");
    snprintf(buf, sizeof(buf), "space:set ref  r:reset  c:calibrate  a/d:smooth(%.2f)", alpha);
    tips.push_back(buf);
    snprintf(buf, sizeof(buf), "roi %dx%d @(%+d,%+d)  exp %+d",
             roi_half_w * 2, roi_half_h * 2,
             roi_offset_x, roi_offset_y, exposure_offset);
    tips.push_back(buf);
  }
  if (rectified) tips.push_back("[rectified]");

  for (int i = 0; i < (int)tips.size(); i++)
    draw_text(r, tips[i].c_str(), 14, y - i * step, s, 0, 200, 0);
}

static cv::Mat surface_to_mat(SDL_Surface* surf) {
  SDL_Surface* rgba = SDL_ConvertSurface(surf, SDL_PIXELFORMAT_RGBA32);
  if (!rgba) return {};
  cv::Mat tmp(rgba->h, rgba->w, CV_8UC4, rgba->pixels, rgba->pitch);
  cv::Mat bgr;
  cv::cvtColor(tmp, bgr, cv::COLOR_RGBA2BGR);
  SDL_DestroySurface(rgba);
  return bgr;
}

// sanitize camera name into a filesystem safe identifier
static std::string make_camera_uid(const char* name) {
  std::string uid;
  if (!name) return "unknown";
  for (const char* p = name; *p; p++) {
    char c = *p;
    if (std::isalnum((unsigned char)c))
      uid += (char)std::tolower((unsigned char)c);
    else if (c == ' ' || c == '-' || c == '_')
      uid += '_';
  }
  // collapse consecutive underscores and trim trailing ones
  std::string collapsed;
  for (char c : uid) {
    if (c == '_' && !collapsed.empty() && collapsed.back() == '_')
      continue;
    collapsed += c;
  }
  while (!collapsed.empty() && collapsed.back() == '_')
    collapsed.pop_back();
  return collapsed.empty() ? "unknown" : collapsed;
}

// get camera ids without querying names to avoid probing all devices
static std::vector<SDL_CameraID> get_camera_ids() {
  std::vector<SDL_CameraID> ids;
  int count = 0;
  SDL_CameraID* raw = SDL_GetCameras(&count);
  if (!raw) return ids;
  ids.assign(raw, raw + count);
  SDL_free(raw);
  return ids;
}

// resolve name and uid for a specific camera only when needed
static std::string get_camera_name(SDL_CameraID id) {
  const char* name = SDL_GetCameraName(id);
  return name ? name : "unknown";
}

static std::string calib_path_for_uid(const std::string& uid) {
  return "calibration_" + uid + ".json";
}

int main(int argc, char** argv) {
  int selected = 0;
  std::string calib_override;

  for (int i = 1; i < argc; i++) {
    std::string arg = argv[i];
    if (arg == "-c" && i + 1 < argc)
      selected = std::atoi(argv[++i]);
    else if (arg.find(".json") != std::string::npos)
      calib_override = arg;
  }

  if (!SDL_Init(SDL_INIT_VIDEO | SDL_INIT_CAMERA)) {
    SDL_Log("SDL_Init failed: %s", SDL_GetError());
    return 1;
  }

  auto camera_ids = get_camera_ids();
  if (camera_ids.empty()) {
    SDL_Log("no cameras found");
    SDL_Quit();
    return 1;
  }
  if (selected >= (int)camera_ids.size()) {
    SDL_Log("camera %d not available (found %zu)", selected, camera_ids.size());
    SDL_Quit();
    return 1;
  }

  SDL_Log("found %zu camera(s)", camera_ids.size());

  SDL_CameraSpec desired = {};
  desired.format = SDL_PIXELFORMAT_UNKNOWN;
  desired.colorspace = SDL_COLORSPACE_SRGB;
  desired.width = 1280;
  desired.height = 720;
  desired.framerate_numerator = 30;
  desired.framerate_denominator = 1;

  // per-camera state that resets when switching
  SDL_Camera* camera = nullptr;
  cv::Mat cam_matrix, dist_coeffs, map1, map2;
  bool rectified = false;
  bool maps_ready = false;
  cv::Mat frame_bgr;
  int frame_w = 0, frame_h = 0;
  bool first_frame = true;
  std::string calib_path;
  std::string cam_display_name;

  // open camera by index, resolve its name/uid, load calibration, reset state
  auto open_camera = [&](int idx) -> bool {
    if (camera) {
      SDL_CloseCamera(camera);
      camera = nullptr;
    }
    if (idx < 0 || idx >= (int)camera_ids.size()) return false;

    camera = SDL_OpenCamera(camera_ids[idx], &desired);
    if (!camera) {
      SDL_Log("failed to open camera %d: %s", idx, SDL_GetError());
      return false;
    }

    selected = idx;

    // resolve name and uid only for the camera we actually opened
    std::string name = get_camera_name(camera_ids[idx]);
    std::string uid = make_camera_uid(name.c_str());
    cam_display_name = name + "  [" + uid + "]";

    calib_path = calib_override.empty()
      ? calib_path_for_uid(uid)
      : calib_override;

    cam_matrix = cv::Mat();
    dist_coeffs = cv::Mat();
    map1 = cv::Mat();
    map2 = cv::Mat();
    rectified = false;
    maps_ready = false;
    frame_bgr = cv::Mat();
    frame_w = 0;
    frame_h = 0;
    first_frame = true;

    if (load_calibration(calib_path, cam_matrix, dist_coeffs))
      SDL_Log("loaded calibration from %s (maps deferred)", calib_path.c_str());
    else
      SDL_Log("no calibration at %s", calib_path.c_str());

    SDL_Log("using camera %d: %s  uid=%s  calib=%s",
            idx, name.c_str(), uid.c_str(), calib_path.c_str());
    return true;
  };

  if (!open_camera(selected)) {
    SDL_Quit();
    return 1;
  }

  int win_w = 1280, win_h = 720;
  SDL_Window* window = nullptr;
  SDL_Renderer* renderer = nullptr;
  if (!SDL_CreateWindowAndRenderer("angle measure", win_w, win_h,
                                   SDL_WINDOW_RESIZABLE, &window, &renderer)) {
    SDL_Log("failed to create window: %s", SDL_GetError());
    SDL_CloseCamera(camera);
    SDL_Quit();
    return 1;
  }
  SDL_SetRenderVSync(renderer, 1);

  cv::Size board_size(9, 6);
  float square_size = 25.0f;
  std::vector<std::vector<cv::Point2f>> all_corners;
  std::vector<std::vector<cv::Point3f>> all_obj_pts;
  std::vector<cv::Point3f> obj_pts;
  for (int r = 0; r < board_size.height; r++)
    for (int c = 0; c < board_size.width; c++)
      obj_pts.push_back({c * square_size, r * square_size, 0});
  bool cb_found = false;
  cv::Mat cb_display;

  int roi_half_w = 100;
  int roi_half_h = 100;
  int roi_offset_x = 0;
  int roi_offset_y = 0;

  int thresh = 60;
  double ref_angle = 0;
  double smooth_alpha = 0.3;
  int exposure_offset = 0;
  Mode mode = SETUP;
  LineResult last_lr;
  AngleTracker tracker(smooth_alpha);

  bool has_ephemeral_ref = false;
  double ephemeral_ref_angle = 0;
  std::vector<int64_t> graph_markers;

  SDL_Texture* cam_tex = nullptr;
  static const int N_DEBUG = 4;
  SDL_Texture* debug_tex[N_DEBUG] = {};

  graph angle_graph(5, 2000);
  int64_t measure_start_ns = 0;

  // reset measurement state when switching cameras
  auto reset_measurement_state = [&]() {
    mode = SETUP;
    tracker.reset();
    last_lr = LineResult();
    has_ephemeral_ref = false;
    graph_markers.clear();
    all_corners.clear();
    all_obj_pts.clear();
    cb_found = false;
  };

  SDL_Log("usage: %s [-c cam_index] [calibration.json]", argv[0]);

  bool running = true;
  while (running) {
    SDL_Event ev;
    while (SDL_PollEvent(&ev)) {
      switch (ev.type) {
        case SDL_EVENT_QUIT:
          running = false;
          break;

        case SDL_EVENT_WINDOW_RESIZED:
          win_w = ev.window.data1;
          win_h = ev.window.data2;
          break;

        case SDL_EVENT_CAMERA_DEVICE_APPROVED:
          SDL_Log("camera approved");
          break;

        case SDL_EVENT_CAMERA_DEVICE_DENIED:
          SDL_Log("camera access denied");
          running = false;
          break;

        case SDL_EVENT_KEY_DOWN: {
          SDL_Scancode sc = ev.key.scancode;
          bool shift = (ev.key.mod & SDL_KMOD_SHIFT) != 0;

          if (sc == SDL_SCANCODE_Q)
            running = false;

          // n/p to switch between cameras
          if (sc == SDL_SCANCODE_N && camera_ids.size() > 1) {
            int next = (selected + 1) % (int)camera_ids.size();
            reset_measurement_state();
            if (!open_camera(next))
              open_camera(selected);
          }
          if (sc == SDL_SCANCODE_P && camera_ids.size() > 1) {
            int prev = (selected - 1 + (int)camera_ids.size()) % (int)camera_ids.size();
            reset_measurement_state();
            if (!open_camera(prev))
              open_camera(selected);
          }

          if (mode == CALIBRATE) {
            if (sc == SDL_SCANCODE_R) mode = SETUP;

            if (sc == SDL_SCANCODE_SPACE && cb_found) {
              cv::Mat gray;
              cv::cvtColor(frame_bgr, gray, cv::COLOR_BGR2GRAY);
              std::vector<cv::Point2f> corners;
              bool found = cv::findChessboardCorners(gray, board_size, corners,
                cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);
              if (found) {
                cv::cornerSubPix(gray, corners, {11, 11}, {-1, -1},
                  cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.1));
                all_corners.push_back(corners);
                all_obj_pts.push_back(obj_pts);
                SDL_Log("captured frame %zu", all_corners.size());
              }
            }

            if (sc == SDL_SCANCODE_S && all_corners.size() >= 5) {
              cv::Mat cm, dc;
              std::vector<cv::Mat> rvecs, tvecs;
              double rms = cv::calibrateCamera(all_obj_pts, all_corners,
                cv::Size(frame_w, frame_h), cm, dc, rvecs, tvecs);
              SDL_Log("calibration rms: %.4f", rms);
              if (save_calibration(calib_path, cm, dc, rms, cv::Size(frame_w, frame_h))) {
                SDL_Log("saved to %s", calib_path.c_str());
                cam_matrix = cm;
                dist_coeffs = dc;
                cv::initUndistortRectifyMap(cam_matrix, dist_coeffs, cv::Mat(),
                  cv::getOptimalNewCameraMatrix(cam_matrix, dist_coeffs,
                    cv::Size(frame_w, frame_h), 1),
                  cv::Size(frame_w, frame_h), CV_16SC2, map1, map2);
                maps_ready = true;
                rectified = true;
                mode = SETUP;
              } else {
                SDL_Log("error saving calibration");
              }
            }
          } else {
            if (sc == SDL_SCANCODE_SPACE && last_lr.found) {
              if (mode == SETUP) {
                ref_angle = tracker.get();
                mode = MEASURE;
                measure_start_ns = (int64_t)SDL_GetTicksNS();
                has_ephemeral_ref = false;
                graph_markers.clear();
              } else if (mode == MEASURE) {
                ephemeral_ref_angle = tracker.get();
                has_ephemeral_ref = true;
                graph_markers.push_back((int64_t)SDL_GetTicksNS());
              }
            }
            if (sc == SDL_SCANCODE_R) {
              mode = SETUP;
              tracker.reset();
              has_ephemeral_ref = false;
              graph_markers.clear();
            }
            if (sc == SDL_SCANCODE_C && shift) {
              roi_half_w = 100;
              roi_half_h = 100;
              roi_offset_x = 0;
              roi_offset_y = 0;
            } else if (sc == SDL_SCANCODE_C && !shift) {
              if (mode == MEASURE) {
                has_ephemeral_ref = false;
              } else {
                mode = CALIBRATE;
                all_corners.clear();
                all_obj_pts.clear();
              }
            }

            if (sc == SDL_SCANCODE_EQUALS) thresh = std::min(thresh + 5, 200);
            if (sc == SDL_SCANCODE_MINUS) thresh = std::max(thresh - 5, 10);

            if (sc == SDL_SCANCODE_RIGHTBRACKET) exposure_offset = std::min(exposure_offset + 5, 100);
            if (sc == SDL_SCANCODE_LEFTBRACKET) exposure_offset = std::max(exposure_offset - 5, -100);

            if (sc == SDL_SCANCODE_H && !shift)
              roi_half_h = std::max(roi_half_h - 10, 20);
            if (sc == SDL_SCANCODE_L && !shift)
              roi_half_h = std::min(roi_half_h + 10, 400);
            if (sc == SDL_SCANCODE_J && !shift)
              roi_half_w = std::max(roi_half_w - 10, 20);
            if (sc == SDL_SCANCODE_K && !shift)
              roi_half_w = std::min(roi_half_w + 10, 400);

            if (sc == SDL_SCANCODE_H && shift) roi_offset_y -= 10;
            if (sc == SDL_SCANCODE_L && shift) roi_offset_y += 10;
            if (sc == SDL_SCANCODE_J && shift) roi_offset_x -= 10;
            if (sc == SDL_SCANCODE_K && shift) roi_offset_x += 10;

            if (sc == SDL_SCANCODE_A) {
              smooth_alpha = std::max(0.05, smooth_alpha - 0.05);
              tracker.set_alpha(smooth_alpha);
            }
            if (sc == SDL_SCANCODE_D) {
              smooth_alpha = std::min(1.0, smooth_alpha + 0.05);
              tracker.set_alpha(smooth_alpha);
            }
          }
          break;
        }
      }
    }

    // acquire camera frame
    Uint64 ts;
    SDL_Surface* surf = SDL_AcquireCameraFrame(camera, &ts);
    if (surf) {
      frame_bgr = surface_to_mat(surf);
      SDL_ReleaseCameraFrame(camera, surf);

      if (!frame_bgr.empty()) {
        frame_w = frame_bgr.cols;
        frame_h = frame_bgr.rows;

        if (first_frame) {
          float thumb = (float)frame_h / N_DEBUG;
          win_w = frame_w + (int)thumb;
          win_h = frame_h;
          SDL_SetWindowSize(window, win_w, win_h);

          if (!cam_matrix.empty() && !maps_ready) {
            cv::initUndistortRectifyMap(cam_matrix, dist_coeffs, cv::Mat(),
              cv::getOptimalNewCameraMatrix(cam_matrix, dist_coeffs,
                cv::Size(frame_w, frame_h), 0),
              cv::Size(frame_w, frame_h), CV_16SC2, map1, map2);
            maps_ready = true;
            rectified = true;
          }
          first_frame = false;
        }

        cv::Mat display;
        if (rectified && maps_ready)
          cv::remap(frame_bgr, display, map1, map2, cv::INTER_LINEAR);
        else
          display = frame_bgr.clone();

        if (exposure_offset != 0)
          display.convertTo(display, -1, 1.0, exposure_offset);

        if (mode == CALIBRATE) {
          cv::Mat gray;
          cv::cvtColor(display, gray, cv::COLOR_BGR2GRAY);
          std::vector<cv::Point2f> corners;
          cb_found = cv::findChessboardCorners(gray, board_size, corners,
            cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE);
          if (cb_found) {
            cv::cornerSubPix(gray, corners, {11, 11}, {-1, -1},
              cv::TermCriteria(cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 30, 0.1));
          }
          cb_display = display.clone();
          if (cb_found)
            cv::drawChessboardCorners(cb_display, board_size, corners, true);

          cam_tex = mat_to_texture(renderer, cb_display, cam_tex);
        } else {
          int cx = display.cols / 2 + roi_offset_x;
          int cy = display.rows / 2 + roi_offset_y;
          cx = std::clamp(cx, roi_half_w, display.cols - roi_half_w);
          cy = std::clamp(cy, roi_half_h, display.rows - roi_half_h);
          roi_offset_x = cx - display.cols / 2;
          roi_offset_y = cy - display.rows / 2;

          int x0 = cx - roi_half_w;
          int y0 = cy - roi_half_h;
          int x1 = cx + roi_half_w;
          int y1 = cy + roi_half_h;
          cv::Mat roi = display(cv::Rect(x0, y0, x1 - x0, y1 - y0));

          DetectionHints hints;
          if (last_lr.found) {
            hints.has_prev_angle = true;
            hints.prev_angle = last_lr.smooth_angle;
          }
          if (mode == MEASURE) {
            hints.has_ref_angle = true;
            hints.ref_angle = ref_angle;
          }

          last_lr = find_line_angle(roi, thresh, hints);
          if (last_lr.found) {
            double raw = normalize_angle(last_lr.angle_deg);
            last_lr.smooth_angle = tracker.update(raw);
          }

          if (mode == MEASURE && last_lr.found) {
            double delta = normalize_angle(last_lr.smooth_angle - ref_angle);
            angle_graph.push_data(delta);
          }

          cam_tex = mat_to_texture(renderer, display, cam_tex);

          debug_tex[0] = mat_to_texture(renderer, last_lr.debug_gray, debug_tex[0]);
          debug_tex[1] = mat_to_texture(renderer, last_lr.debug_canny, debug_tex[1]);
          debug_tex[2] = mat_to_texture(renderer, last_lr.debug_hough, debug_tex[2]);
          debug_tex[3] = mat_to_texture(renderer, last_lr.debug_fit, debug_tex[3]);
        }
      }
    }

    bool show_panel = (mode != CALIBRATE) && !last_lr.debug_gray.empty();
    Layout lay = compute_layout(win_w, win_h, frame_w, frame_h, N_DEBUG, show_panel);

    SDL_SetRenderDrawColor(renderer, 0, 0, 0, 255);
    SDL_RenderClear(renderer);

    if (cam_tex)
      SDL_RenderTexture(renderer, cam_tex, nullptr, &lay.cam);

    if (frame_w > 0) {
      int cx_frame = frame_w / 2 + roi_offset_x;
      int cy_frame = frame_h / 2 + roi_offset_y;
      float scx = lay.cam.x + cx_frame * lay.scale;
      float scy = lay.cam.y + cy_frame * lay.scale;
      float sroi_x = roi_half_w * lay.scale;
      float sroi_y = roi_half_h * lay.scale;
      char buf[256];

      if (mode == CALIBRATE) {
        snprintf(buf, sizeof(buf), "CALIBRATE  %zu captures (need >=5)",
                 all_corners.size());
        draw_text(renderer, buf, 10, 25, 1.5f, 0, 200, 0);

      } else if (mode == SETUP) {
        draw_text(renderer, "SETUP  align inside ROI and press SPACE to set ref",
                  10, 25, 1.5f, 0, 200, 0);
        if (last_lr.found) {
          double angle = last_lr.smooth_angle;
          snprintf(buf, sizeof(buf), "detected: %.1f deg  thresh=%d  roi=%dx%d @(%+d,%+d)",
                   angle, thresh, roi_half_w * 2, roi_half_h * 2,
                   roi_offset_x, roi_offset_y);
          draw_text(renderer, buf, 10, 46, 1.2f, 0, 200, 0);
          draw_line_overlay(renderer, scx, scy, sroi_x, sroi_y,
                            angle, 255, 255, 0);
        }

      } else {
        if (last_lr.found) {
          double angle = last_lr.smooth_angle;
          double delta = normalize_angle(angle - ref_angle);
          snprintf(buf, sizeof(buf), "%.2f deg", delta);
          draw_text(renderer, buf, scx - 55, scy - sroi_y - 16, 2.5f, 255, 0, 0);

          if (has_ephemeral_ref) {
            double rel_delta = normalize_angle(angle - ephemeral_ref_angle);
            snprintf(buf, sizeof(buf), "rel %.2f deg", rel_delta);
            draw_text(renderer, buf, scx - 55, scy - sroi_y - 40, 1.8f, 255, 165, 0);
            draw_line_overlay(renderer, scx, scy, sroi_x, sroi_y,
                              ephemeral_ref_angle, 255, 165, 0);
          }

          draw_line_overlay(renderer, scx, scy, sroi_x, sroi_y,
                            angle, 255, 0, 0);
          draw_line_overlay(renderer, scx, scy, sroi_x, sroi_y,
                            ref_angle, 0, 0, 255);

          float graph_h = lay.cam.h * 0.18f;
          float graph_w = lay.cam.w * 0.6f;
          float gx = lay.cam.x + (lay.cam.w - graph_w) / 2;
          float gy = lay.cam.y + lay.cam.h - graph_h - 30;
          SDL_FRect graph_rect = {gx, gy, graph_w, graph_h};

          int64_t now = (int64_t)SDL_GetTicksNS();
          int64_t window_ns = 10LL * 1000000000LL;
          int64_t start = std::max(measure_start_ns, now - window_ns);
          angle_graph.draw_graph(renderer, graph_rect, 0, 255, 255, start, now);

          // horizontal line showing the ephemeral reference delta
          if (has_ephemeral_ref) {
            double ref_delta = normalize_angle(ephemeral_ref_angle - ref_angle);
            angle_graph.draw_hline(renderer, graph_rect, ref_delta, 255, 165, 0);
          }

          // vertical marker lines on the graph for each ephemeral ref set point
          SDL_SetRenderDrawColor(renderer, 255, 165, 0, 200);
          for (auto m_ns : graph_markers) {
            if (m_ns < start || m_ns > now) continue;
            double frac = (double)(m_ns - start) / (double)(now - start);
            float mx = graph_rect.x + (float)(frac * graph_rect.w);
            SDL_RenderLine(renderer, mx, graph_rect.y, mx, graph_rect.y + graph_rect.h);
          }

          draw_text(renderer, "angle (deg)", gx + 4, gy + 4, 1.0f, 0, 200, 200);
        } else {
          draw_text(renderer, "no line detected", 10, 25, 1.5f, 255, 0, 0);
        }
      }

      if (mode != CALIBRATE)
        draw_crosshair(renderer, scx, scy, sroi_x, sroi_y);

      // camera name and uid in top right
      snprintf(buf, sizeof(buf), "%d/%zu %s",
               selected + 1, camera_ids.size(), cam_display_name.c_str());
      draw_text(renderer, buf, lay.cam.x + 10, lay.cam.y + lay.cam.h - 14,
                1.0f, 0, 200, 0);

      draw_tooltips(renderer, win_w, win_h, mode, rectified, smooth_alpha,
                    roi_half_w, roi_half_h, roi_offset_x, roi_offset_y,
                    exposure_offset);

      if (show_panel) {
        float px = lay.panel.x;
        float pw = lay.panel.w;
        float th = lay.thumb_h;
        const char* labels[] = {"gray", "canny", "hough", "fit"};
        for (int i = 0; i < N_DEBUG; i++) {
          if (!debug_tex[i]) continue;
          SDL_FRect dr = {px, i * th, pw, th};
          SDL_RenderTexture(renderer, debug_tex[i], nullptr, &dr);
          draw_text(renderer, labels[i], px + 4, i * th + 14, 1.2f, 0, 200, 200);
        }
      }
    }

    SDL_RenderPresent(renderer);
  }

  for (auto& t : debug_tex)
    if (t) SDL_DestroyTexture(t);
  if (cam_tex) SDL_DestroyTexture(cam_tex);
  if (camera) SDL_CloseCamera(camera);
  SDL_DestroyRenderer(renderer);
  SDL_DestroyWindow(window);
  SDL_Quit();
  return 0;
}
