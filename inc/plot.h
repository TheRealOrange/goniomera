#pragma once
#include <SDL3/SDL.h>
#include <vector>
#include <cstdint>

class graph {
  std::vector<std::pair<int64_t, double>> points;
  size_t max_samples;
  int lowpass_hz;

  // cached from last draw_graph call for use by draw_hline
  double last_vmin = 0, last_vmax = 0;

public:
  graph(int lowpass_hz, size_t max_samples);

  // if nsec == -1, use system clock
  void push_data(double point, int64_t nsec = -1);

  // draw the time-series graph into a rect on the SDL renderer.
  // nsec_start/end define the visible time window.
  void draw_graph(SDL_Renderer* r, const SDL_FRect& rect,
                  uint8_t cr, uint8_t cg, uint8_t cb,
                  int64_t nsec_start, int64_t nsec_end = -1, int thickness = 1);

  // draw a horizontal line at a given value using the range from the last draw_graph
  void draw_hline(SDL_Renderer* r, const SDL_FRect& rect, double value,
                  uint8_t cr, uint8_t cg, uint8_t cb);

  double get_lowpass_data(int64_t nsec);

  void set_lowpass_hz(int hz);
  int get_lowpass_hz();
};
