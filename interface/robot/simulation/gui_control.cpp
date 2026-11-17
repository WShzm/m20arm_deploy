#include "gui_control.h"

GUIControl::GUIControl(mjModel *model_in, mjData *data_in) {
  mj_model = model_in;
  mj_data = data_in;
  camera = mjvCamera();
  option = mjvOption();
  scene = mjvScene();
  context = mjrContext();
}

GUIControl::~GUIControl() {
  // 释放内存
}

void GUIControl::Initialize(const char *windowTitle, bool save_video) {
  if (!glfwInit()) mju_error("Could not initialize GLFW!");
  window = glfwCreateWindow(width, height, windowTitle, NULL, NULL);
  glfwMakeContextCurrent(window);
  glfwSwapInterval(0);
  // initialize visualization data structures
  mjv_defaultCamera(&camera);
  mjv_defaultOption(&option);
  mjv_defaultScene(&scene);
  mjr_defaultContext(&context);

  double arr_view[] = {150, -16, 3, 0, 0.000000, 1.00000};  // view the right side
  camera.azimuth = arr_view[0];
  camera.elevation = arr_view[1];
  camera.distance = arr_view[2];
  camera.lookat[0] = arr_view[3];
  camera.lookat[1] = arr_view[4];
  camera.lookat[2] = arr_view[5];
  camera.type = mjCAMERA_FREE;

  // create scene and context
  mjv_makeScene(mj_model, &scene, 2000);                 // space for 2000 objects
  mjr_makeContext(mj_model, &context, mjFONTSCALE_150);  // model-specific context
  mjv_moveCamera(mj_model, mjMOUSE_ROTATE_H, 0.0, 0.0, &camera);

  // install GLFW mouse and keyboard callbacks
  glfwSetWindowUserPointer(window, this);
  glfwSetWindowCloseCallback(window, window_close_callback);
  glfwSetKeyCallback(window, keyboard);
  glfwSetCursorPosCallback(window, mouse_move);
  glfwSetMouseButtonCallback(window, mouse_button);
  glfwSetScrollCallback(window, scroll);

  save_video_ = save_video;
  if (save_video_) {
    image_rgb_ = (unsigned char *)malloc(3 * width * height * sizeof(unsigned char));
    image_depth_ = (float *)malloc(sizeof(float) * width * height);
    // create output rgb record file
    file_ = fopen("../record/rgb_record.out", "wb");
    if (!file_) mju_error("Could not open record file for writing");
  }
}

void GUIControl::Update() {
  if (!is_continuous) run_sim = false;
  button_state.key_w = false;
  button_state.key_a = false;
  button_state.key_s = false;
  button_state.key_d = false;
  button_state.key_h = false;
  button_state.key_j = false;
  button_state.key_space = false;
  // get framebuffer viewport
  viewport = {0, 0, 0, 0};
  glfwMakeContextCurrent(window);
  glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
  // std::cout << "Viewport Width: " << viewport.width << " , Height: " << viewport.height << std::endl;
  // std::cout << "Viewport Bottom: " << viewport.bottom << ", Left: " << viewport.left << std::endl;
  // Update scene and render
  {
    std::unique_lock<std::mutex> lock;
    if (data_mutex != nullptr) lock = std::unique_lock<std::mutex>(*data_mutex);
    mjv_updateScene(mj_model, mj_data, &option, NULL, &camera, mjCAT_ALL, &scene);
  }
  glfwGetFramebufferSize(window, &viewport.width, &viewport.height);
  mjr_render(viewport, &scene, &context);
  char buffer[100];
  std::sprintf(buffer, "Time: %.3f", mj_data->time);
  mjr_overlay(mjFONT_NORMAL, mjGRID_TOPRIGHT, viewport, buffer, NULL, &context);
  glfwSwapBuffers(window);  // swap OpenGL buffers (blocking call due to v-sync)
  glfwPollEvents();         // process pending GUI events, call GLFW callbacks

  if (save_video_) {
    mjr_readPixels(image_rgb_, image_depth_, viewport, &context);
    fwrite(image_rgb_, sizeof(unsigned char), 3 * width * height, file_);
  }
}

ButtonState GUIControl::GetButtonState() {
  ButtonState tmp = button_state;
  button_state.key_w = false;
  button_state.key_a = false;
  button_state.key_s = false;
  button_state.key_d = false;
  button_state.key_h = false;
  button_state.key_j = false;
  button_state.key_space = false;
  return tmp;
}

void GUIControl::Close() {
  // free visualization storage
  mjv_freeScene(&scene);
  mjr_freeContext(&context);
  // free MuJoCo model and data
  mj_deleteData(mj_data);
  mj_deleteModel(mj_model);

  glfwTerminate();
}

void GUIControl::Keyboard(int key, int scancode, int act, int mods) {
  // backspace: reset simulation
  if (act == GLFW_PRESS && key == GLFW_KEY_BACKSPACE) {
    mj_resetData(mj_model, mj_data);
    mj_forward(mj_model, mj_data);
  }

  if (act == GLFW_RELEASE && key == GLFW_KEY_1) {
    run_sim = !run_sim;
    is_continuous = true;
  }

  if (act == GLFW_RELEASE && key == GLFW_KEY_2) {
    run_sim = true;
    is_continuous = false;
  }

  if (act == GLFW_RELEASE && key == GLFW_KEY_W) {
    button_state.key_w = true;
  }

  if (act == GLFW_RELEASE && key == GLFW_KEY_A) {
    button_state.key_a = true;
  }

  if (act == GLFW_RELEASE && key == GLFW_KEY_S) {
    button_state.key_s = true;
  }

  if (act == GLFW_RELEASE && key == GLFW_KEY_D) {
    button_state.key_d = true;
  }

  if (act == GLFW_RELEASE && key == GLFW_KEY_H) {
    button_state.key_h = true;
  }

  if (act == GLFW_RELEASE && key == GLFW_KEY_J) {
    button_state.key_j = true;
  }

  if (act == GLFW_RELEASE && key == GLFW_KEY_SPACE) {
    button_state.key_space = true;
  }
}

void GUIControl::MouseButton(int button, int act, int mods) {
  // update button state
  mouse_left = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_LEFT) == GLFW_PRESS);
  mouse_middle = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_MIDDLE) == GLFW_PRESS);
  mouse_right = (glfwGetMouseButton(window, GLFW_MOUSE_BUTTON_RIGHT) == GLFW_PRESS);
  // update mouse position
  glfwGetCursorPos(window, &lastx, &lasty);
}

void GUIControl::MouseMove(double xpos, double ypos) {
  // no buttons down: nothing to do
  if (!mouse_left && !mouse_middle && !mouse_right) return;
  // compute mouse displacement, save
  double dx = xpos - lastx;
  double dy = ypos - lasty;
  lastx = xpos;
  lasty = ypos;
  // get current window size
  glfwGetWindowSize(window, &width, &height);
  // get shift key state
  bool mod_shift = (glfwGetKey(window, GLFW_KEY_LEFT_SHIFT) == GLFW_PRESS || glfwGetKey(window, GLFW_KEY_RIGHT_SHIFT) == GLFW_PRESS);
  // determine action based on mouse button
  mjtMouse action;
  if (mouse_right)
    action = mod_shift ? mjMOUSE_MOVE_H : mjMOUSE_MOVE_V;
  else if (mouse_left)
    action = mod_shift ? mjMOUSE_ROTATE_H : mjMOUSE_ROTATE_V;
  else
    action = mjMOUSE_ZOOM;
  // move camera
  mjv_moveCamera(mj_model, action, dx / height, dy / height, &camera);
}

void GUIControl::Scroll(double xoffset, double yoffset) {
  // emulate vertical mouse motion = 5% of window height
  mjv_moveCamera(mj_model, mjMOUSE_ZOOM, 0, 0.05 * yoffset, &camera);
}

void GUIControl::scroll(GLFWwindow *window, double xoffset, double yoffset) {
  ((GUIControl *)(glfwGetWindowUserPointer(window)))->Scroll(xoffset, yoffset);
}

void GUIControl::mouse_move(GLFWwindow *window, double xpos, double ypos) {
  ((GUIControl *)(glfwGetWindowUserPointer(window)))->MouseMove(xpos, ypos);
}

void GUIControl::mouse_button(GLFWwindow *window, int button, int act, int mods) {
  ((GUIControl *)(glfwGetWindowUserPointer(window)))->MouseButton(button, act, mods);
}

void GUIControl::keyboard(GLFWwindow *window, int key, int scancode, int act, int mods) {
  ((GUIControl *)(glfwGetWindowUserPointer(window)))->Keyboard(key, scancode, act, mods);
}

void GUIControl::window_close_callback(GLFWwindow *window) { ((GUIControl *)(glfwGetWindowUserPointer(window)))->Close(); }
