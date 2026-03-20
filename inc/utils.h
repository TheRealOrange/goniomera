#pragma once
#include <SDL3/SDL.h>
#include <opencv2/opencv.hpp>
#include "line_angle.h"

// outlined text via SDL_RenderDebugText (8x8 built-in font)
void draw_text(SDL_Renderer* r, const char* text, float x, float y,
               float scale, uint8_t cr, uint8_t cg, uint8_t cb);

void draw_crosshair(SDL_Renderer* r, float cx, float cy, float roi_hx, float roi_hy);

void draw_line_overlay(SDL_Renderer* r, float cx, float cy, float roi_hx, float roi_hy,
                       double angle_deg, uint8_t cr, uint8_t cg, uint8_t cb);

// upload a cv::Mat (BGR or grayscale) to an SDL_Texture.
// reuses the texture if dimensions match, otherwise recreates it.
SDL_Texture* mat_to_texture(SDL_Renderer* r, const cv::Mat& mat, SDL_Texture* reuse);
