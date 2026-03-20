#include "plot.h"
#include <cmath>
#include <algorithm>

static int64_t now_nsec() {
  return (int64_t)SDL_GetTicksNS();
}

graph::graph(int lowpass_hz, size_t max_samples)
  : max_samples(max_samples), lowpass_hz(lowpass_hz) {}

void graph::push_data(double point, int64_t nsec) {
  if (nsec < 0) nsec = now_nsec();
  points.push_back({nsec, point});
  while (points.size() > max_samples)
    points.erase(points.begin());
}

// single-pole IIR lowpass: y[n] = alpha * x[n] + (1-alpha) * y[n-1]
// evaluated up to the given timestamp
double graph::get_lowpass_data(int64_t nsec) {
  if (points.empty()) return 0.0;
  if (nsec < 0) nsec = now_nsec();

  double y = points[0].second;
  for (size_t i = 1; i < points.size(); i++) {
    if (points[i].first > nsec) break;
    double dt = (points[i].first - points[i - 1].first) * 1e-9;
    if (dt <= 0) continue;
    double rc = 1.0 / (2.0 * M_PI * lowpass_hz);
    double alpha = dt / (rc + dt);
    y = alpha * points[i].second + (1.0 - alpha) * y;
  }
  return y;
}

void graph::draw_graph(SDL_Renderer* r, const SDL_FRect& rect,
                       uint8_t cr, uint8_t cg, uint8_t cb,
                       int64_t nsec_start, int64_t nsec_end, int thickness) {
  if (points.empty()) return;
  if (nsec_end < 0) nsec_end = now_nsec();

  double time_span = (nsec_end - nsec_start) * 1e-9;
  if (time_span <= 0) return;

  double vmin = 1e18, vmax = -1e18;
  for (auto& [t, v] : points) {
    if (t < nsec_start || t > nsec_end) continue;
    vmin = std::min(vmin, v);
    vmax = std::max(vmax, v);
  }
  double margin = std::max(0.1, (vmax - vmin) * 0.1);
  vmin -= margin;
  vmax += margin;
  double vrange = vmax - vmin;
  if (vrange < 1e-9) vrange = 1.0;

  last_vmin = vmin;
  last_vmax = vmax;

  SDL_SetRenderDrawColor(r, 0, 0, 0, 180);
  SDL_RenderFillRect(r, &rect);

  if (vmin < 0 && vmax > 0) {
    float zy = rect.y + rect.h * (float)(1.0 - (0.0 - vmin) / vrange);
    SDL_SetRenderDrawColor(r, 80, 80, 80, 255);
    SDL_RenderLine(r, rect.x, zy, rect.x + rect.w, zy);
  }

  SDL_SetRenderDrawColor(r, cr, cg, cb, 255);
  float prev_x = -1, prev_y = -1;
  bool have_prev = false;

  for (auto& [t, v] : points) {
    if (t < nsec_start || t > nsec_end) continue;
    double frac_x = (t - nsec_start) / (double)(nsec_end - nsec_start);
    double frac_y = 1.0 - (v - vmin) / vrange;

    float px = rect.x + (float)(frac_x * rect.w);
    float py = rect.y + (float)(frac_y * rect.h);

    if (have_prev)
      SDL_RenderLine(r, prev_x, prev_y, px, py);

    prev_x = px;
    prev_y = py;
    have_prev = true;
  }
}

void graph::set_lowpass_hz(int hz) { lowpass_hz = hz; }
int graph::get_lowpass_hz() { return lowpass_hz; }

void graph::draw_hline(SDL_Renderer* r, const SDL_FRect& rect, double value,
                       uint8_t cr, uint8_t cg, uint8_t cb) {
  double vrange = last_vmax - last_vmin;
  if (vrange < 1e-9) return;
  // skip if the value is outside the visible range
  if (value < last_vmin || value > last_vmax) return;

  float hy = rect.y + rect.h * (float)(1.0 - (value - last_vmin) / vrange);
  SDL_SetRenderDrawColor(r, cr, cg, cb, 200);
  SDL_RenderLine(r, rect.x, hy, rect.x + rect.w, hy);
}
