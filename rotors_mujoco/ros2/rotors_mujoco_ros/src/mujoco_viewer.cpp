#include "mujoco_viewer.hpp"

#include <SDL.h>

#include <stdexcept>
#include <string>

namespace {

std::runtime_error sdl_error(const char* operation) {
  return std::runtime_error(std::string(operation) + ": " + SDL_GetError());
}

}  // namespace

MujocoViewer::MujocoViewer(const mjModel& model) : model_(model) {
  if (SDL_InitSubSystem(SDL_INIT_VIDEO) != 0) {
    throw sdl_error("Could not initialize SDL2 video");
  }

  // MuJoCo's bundled OpenGL renderer uses the compatibility pipeline.
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MAJOR_VERSION, 2);
  SDL_GL_SetAttribute(SDL_GL_CONTEXT_MINOR_VERSION, 1);
  SDL_GL_SetAttribute(SDL_GL_DOUBLEBUFFER, 1);
  try {
    window_ = SDL_CreateWindow("RotorS MuJoCo", SDL_WINDOWPOS_CENTERED, SDL_WINDOWPOS_CENTERED,
                               1200, 900, SDL_WINDOW_OPENGL | SDL_WINDOW_RESIZABLE |
                                              SDL_WINDOW_ALLOW_HIGHDPI);
    if (!window_) {
      throw sdl_error("Could not create the MuJoCo window");
    }
    gl_context_ = SDL_GL_CreateContext(window_);
    if (!gl_context_) {
      throw sdl_error("Could not create the MuJoCo OpenGL context");
    }
  } catch (...) {
    if (window_) {
      SDL_DestroyWindow(window_);
    }
    SDL_QuitSubSystem(SDL_INIT_VIDEO);
    throw;
  }
  SDL_GL_SetSwapInterval(0);

  mjv_defaultCamera(&camera_);
  mjv_defaultFreeCamera(&model_, &camera_);
  mjv_defaultOption(&options_);
  mjv_defaultScene(&scene_);
  mjr_defaultContext(&context_);
  mjv_makeScene(&model_, &scene_, 10000);
  mjr_makeContext(&model_, &context_, mjFONTSCALE_100);
}

MujocoViewer::~MujocoViewer() {
  mjr_freeContext(&context_);
  mjv_freeScene(&scene_);
  SDL_GL_DeleteContext(gl_context_);
  SDL_DestroyWindow(window_);
  SDL_QuitSubSystem(SDL_INIT_VIDEO);
}

bool MujocoViewer::update(mjData& data) {
  const auto now = std::chrono::steady_clock::now();
  if (now < next_frame_) {
    return true;
  }
  next_frame_ = now + std::chrono::milliseconds(16);

  SDL_Event event;
  const auto window_id = SDL_GetWindowID(window_);
  while (SDL_PollEvent(&event)) {
    if (event.type == SDL_QUIT ||
        (event.type == SDL_WINDOWEVENT && event.window.windowID == window_id &&
         event.window.event == SDL_WINDOWEVENT_CLOSE)) {
      return false;
    }
    if (event.type == SDL_MOUSEMOTION && event.motion.windowID == window_id) {
      const auto buttons = event.motion.state;
      if (buttons & (SDL_BUTTON_LMASK | SDL_BUTTON_RMASK)) {
        int height = 0;
        SDL_GetWindowSize(window_, nullptr, &height);
        if (height > 0) {
          const auto action = buttons & SDL_BUTTON_RMASK ? mjMOUSE_MOVE_V : mjMOUSE_ROTATE_V;
          move_camera(action, static_cast<double>(event.motion.xrel) / height,
                      static_cast<double>(event.motion.yrel) / height);
        }
      }
    }
    if (event.type == SDL_MOUSEWHEEL && event.wheel.windowID == window_id) {
      const double direction = event.wheel.direction == SDL_MOUSEWHEEL_FLIPPED ? -1.0 : 1.0;
      move_camera(mjMOUSE_ZOOM, 0, -0.05 * direction * event.wheel.y);
    }
  }

  mjrRect viewport{};
  SDL_GL_GetDrawableSize(window_, &viewport.width, &viewport.height);
  if (viewport.width > 0 && viewport.height > 0) {
    mjv_updateScene(&model_, &data, &options_, nullptr, &camera_, mjCAT_ALL, &scene_);
    mjr_render(viewport, &scene_, &context_);
    SDL_GL_SwapWindow(window_);
  }
  return true;
}

void MujocoViewer::move_camera(int action, double dx, double dy) {
#if mjVERSION_HEADER >= 3011000
  mjv_moveCamera(&model_, action, dx, dy, &camera_);
#else
  mjv_moveCamera(&model_, action, dx, dy, &scene_, &camera_);
#endif
}
