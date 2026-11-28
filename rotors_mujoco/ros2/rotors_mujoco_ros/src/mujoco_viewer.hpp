#pragma once

#include <mujoco/mujoco.h>

#include <chrono>

struct SDL_Window;

class MujocoViewer {
 public:
  explicit MujocoViewer(const mjModel& model);
  ~MujocoViewer();

  MujocoViewer(const MujocoViewer&) = delete;
  MujocoViewer& operator=(const MujocoViewer&) = delete;

  // Polls input and draws a frame when due. Returns false when the window closes.
  bool update(mjData& data);

 private:
  void move_camera(int action, double dx, double dy);

  const mjModel& model_;
  SDL_Window* window_ = nullptr;
  void* gl_context_ = nullptr;
  mjvCamera camera_{};
  mjvOption options_{};
  mjvScene scene_{};
  mjrContext context_{};
  std::chrono::steady_clock::time_point next_frame_ = std::chrono::steady_clock::now();
};
