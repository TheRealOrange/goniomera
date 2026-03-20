#include "utils.h"
#include <cmath>

void draw_text(SDL_Renderer* r, const char* text, float x, float y,
               float scale, uint8_t cr, uint8_t cg, uint8_t cb) {
  SDL_SetRenderScale(r, scale, scale);
  float sx = x / scale;
  float sy = y / scale;

  // black outline
  SDL_SetRenderDrawColor(r, 0, 0, 0, 255);
  for (int dx = -1; dx <= 1; dx++)
    for (int dy = -1; dy <= 1; dy++)
      if (dx || dy)
        SDL_RenderDebugText(r, sx + dx, sy + dy, text);

  SDL_SetRenderDrawColor(r, cr, cg, cb, 255);
  SDL_RenderDebugText(r, sx, sy, text);
  SDL_SetRenderScale(r, 1.0f, 1.0f);
  SDL_SetRenderScale(r, 1.0f, 1.0f);
}

void draw_crosshair(SDL_Renderer* r, float cx, float cy, float roi_hx, float roi_hy) {
  SDL_SetRenderDrawColor(r, 0, 200, 0, 255);

  SDL_RenderLine(r, cx - 40, cy, cx - 8, cy);
  SDL_RenderLine(r, cx + 8, cy, cx + 40, cy);
  SDL_RenderLine(r, cx, cy - 40, cx, cy - 8);
  SDL_RenderLine(r, cx, cy + 8, cx, cy + 40);

  SDL_FRect dot = {cx - 2, cy - 2, 5, 5};
  SDL_RenderFillRect(r, &dot);

  SDL_FRect roi = {cx - roi_hx, cy - roi_hy, roi_hx * 2, roi_hy * 2};
  SDL_RenderRect(r, &roi);
}

void draw_line_overlay(SDL_Renderer* r, float cx, float cy, float roi_hx, float roi_hy,
                       double angle_deg, uint8_t cr, uint8_t cg, uint8_t cb) {
  double rad = angle_deg * M_PI / 180.0;
  float lx = (roi_hx - 10) * (float)cos(rad);
  float ly = (roi_hy - 10) * (float)sin(rad);

  SDL_SetRenderDrawColor(r, cr, cg, cb, 255);
  SDL_RenderLine(r, cx - lx, cy - ly, cx + lx, cy + ly);
}

SDL_Texture* mat_to_texture(SDL_Renderer* r, const cv::Mat& mat, SDL_Texture* reuse) {
  if (mat.empty()) return reuse;

  cv::Mat rgba;
  if (mat.channels() == 1)
    cv::cvtColor(mat, rgba, cv::COLOR_GRAY2RGBA);
  else if (mat.channels() == 3)
    cv::cvtColor(mat, rgba, cv::COLOR_BGR2RGBA);
  else
    rgba = mat;

  if (reuse) {
    float tw, th;
    SDL_GetTextureSize(reuse, &tw, &th);
    if ((int)tw != rgba.cols || (int)th != rgba.rows) {
      SDL_DestroyTexture(reuse);
      reuse = nullptr;
    }
  }
  if (!reuse)
    reuse = SDL_CreateTexture(r, SDL_PIXELFORMAT_RGBA32,
                              SDL_TEXTUREACCESS_STREAMING, rgba.cols, rgba.rows);

  SDL_UpdateTexture(reuse, nullptr, rgba.data, (int)rgba.step);
  return reuse;
}
