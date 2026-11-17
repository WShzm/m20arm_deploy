#ifndef _GUI_CONTROL_H_
#define _GUI_CONTROL_H_

#include <GLFW/glfw3.h>
#include <mujoco/mujoco.h>

#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "mujoco_utility.h"

struct ButtonState {
  bool key_w = false;
  bool key_s = false;
  bool key_a = false;
  bool key_d = false;
  bool key_h = false;
  bool key_j = false;
  bool key_space = false;
};

class GUIControl {
 private:
  bool save_video_ = false;
  // int width = 1920, height = 1080;
  int width = 800, height = 600;
  mjrRect viewport = {0, 0, 0, 0};
  // UI handler
  mjvCamera camera;    // abstract camera
  mjvOption option;    // visualization options
  mjvScene scene;      // abstract scene
  mjrContext context;  // custom GPU context
  unsigned char *image_rgb_;
  float *image_depth_;
  FILE *file_;

 public:
  GLFWwindow *window;
  // keyboard
  struct ButtonState button_state;
  // mouse interaction
  bool mouse_left = false;
  bool mouse_middle = false;
  bool mouse_right = false;
  bool run_sim = true;
  bool is_continuous = true;
  double lastx = 0;
  double lasty = 0;
  mjModel *mj_model = nullptr;
  mjData *mj_data = nullptr;
  std::mutex *data_mutex = nullptr;

 private:
  void Keyboard(int key, int scancode, int act, int mods);  // keyboard callback
  void MouseButton(int button, int act, int mods);          // mouse button callback
  void MouseMove(double xpos, double ypos);                 // mouse move callback
  void Scroll(double xoffset, double yoffset);              // scroll callback
  static void scroll(GLFWwindow *window, double xoffset, double yoffset);
  static void mouse_move(GLFWwindow *window, double xpos, double ypos);
  static void mouse_button(GLFWwindow *window, int button, int act, int mods);
  static void keyboard(GLFWwindow *window, int key, int scancode, int act, int mods);
  static void window_close_callback(GLFWwindow *window);

 public:
  GUIControl(mjModel *model_in, mjData *data_in);
  ~GUIControl();
  void Initialize(const char *windowTitle, bool save_video);
  void Update();
  ButtonState GetButtonState();
  void Close();
};

#endif  // _GUI_CONTROL_H_