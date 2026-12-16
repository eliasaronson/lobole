// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "app/WaylandFrames.h"

#include "common/Logger.h"

#if defined(__linux__)

#include <dlfcn.h>
#include <poll.h>

#include <cerrno>
#include <chrono>
#include <cstdint>

// Weak: a GLFW 3.3 built for X11 alone has neither.
extern "C" {
__attribute__((weak)) void* glfwGetWaylandDisplay(void);
__attribute__((weak)) void* glfwGetWaylandWindow(GLFWwindow* window);
}

namespace app::wlframes {

namespace {

// The part of libwayland-client's C ABI used here (wayland-client-core.h).
// Declared rather than included: no build of ours needs Wayland's headers.
struct Proxy;                         // wl_proxy, which every wl_* object is
struct Display;                       // wl_display
struct Queue;                         // wl_event_queue
constexpr uint32_t kSurfaceFrame = 3; // WL_SURFACE_FRAME

struct Api {
  const void* callbackInterface = nullptr; // wl_callback_interface
  Queue* (*createQueue)(Display*) = nullptr;
  void (*destroyQueue)(Queue*) = nullptr;
  void* (*createWrapper)(void*) = nullptr;
  void (*destroyWrapper)(void*) = nullptr;
  void (*setQueue)(Proxy*, Queue*) = nullptr;
  Proxy* (*marshalConstructor)(Proxy*, uint32_t, const void*, ...) = nullptr;
  int (*addListener)(Proxy*, void (**)(void), void*) = nullptr;
  void (*destroyProxy)(Proxy*) = nullptr;
  int (*getFd)(Display*) = nullptr;
  int (*flush)(Display*) = nullptr;
  int (*prepareRead)(Display*, Queue*) = nullptr;
  int (*readEvents)(Display*) = nullptr;
  void (*cancelRead)(Display*) = nullptr;
  int (*dispatchPending)(Display*, Queue*) = nullptr;
};

Api s_api;
Display* s_display = nullptr;
// A queue of our own: waiting on GLFW's would run its input callbacks in the
// middle of a frame.
Queue* s_queue = nullptr;
Proxy* s_surface = nullptr; // a wrapper of the window's, on s_queue
Proxy* s_callback = nullptr;

template <class F> bool Load(void* lib, const char* name, F* out) {
  *out = reinterpret_cast<F>(dlsym(lib, name));
  return *out != nullptr;
}

bool LoadApi() {
  // Already loaded by GLFW, so this only takes a handle to it.
  void* lib = dlopen("libwayland-client.so.0", RTLD_LAZY | RTLD_NOLOAD);
  if (lib == nullptr)
    return false;
  Api& a = s_api;
  return Load(lib, "wl_callback_interface", &a.callbackInterface) &&
         Load(lib, "wl_display_create_queue", &a.createQueue) &&
         Load(lib, "wl_event_queue_destroy", &a.destroyQueue) &&
         Load(lib, "wl_proxy_create_wrapper", &a.createWrapper) &&
         Load(lib, "wl_proxy_wrapper_destroy", &a.destroyWrapper) &&
         Load(lib, "wl_proxy_set_queue", &a.setQueue) &&
         Load(lib, "wl_proxy_marshal_constructor", &a.marshalConstructor) &&
         Load(lib, "wl_proxy_add_listener", &a.addListener) &&
         Load(lib, "wl_proxy_destroy", &a.destroyProxy) &&
         Load(lib, "wl_display_get_fd", &a.getFd) &&
         Load(lib, "wl_display_flush", &a.flush) &&
         Load(lib, "wl_display_prepare_read_queue", &a.prepareRead) &&
         Load(lib, "wl_display_read_events", &a.readEvents) &&
         Load(lib, "wl_display_cancel_read", &a.cancelRead) &&
         Load(lib, "wl_display_dispatch_queue_pending", &a.dispatchPending);
}

void OnDone(void* /*data*/, Proxy* callback, uint32_t /*ms*/) {
  s_api.destroyProxy(callback);
  if (callback == s_callback)
    s_callback = nullptr;
}

} // namespace

bool Attach(GLFWwindow* window) {
  if (glfwGetWaylandDisplay == nullptr || glfwGetWaylandWindow == nullptr)
    return false;
  s_display = static_cast<Display*>(glfwGetWaylandDisplay());
  void* surface = glfwGetWaylandWindow(window);
  if (s_display == nullptr || surface == nullptr)
    return false;
  if (!LoadApi()) {
    LOG_WARN("Rendering: libwayland-client lacks what it takes to see whether "
             "the window is on screen: the app answers nothing while it is "
             "not");
    return false;
  }
  s_queue = s_api.createQueue(s_display);
  s_surface = static_cast<Proxy*>(s_api.createWrapper(surface));
  if (s_queue == nullptr || s_surface == nullptr) {
    Detach();
    return false;
  }
  s_api.setQueue(s_surface, s_queue);
  return true;
}

void Detach() {
  Forget();
  if (s_surface != nullptr)
    s_api.destroyWrapper(s_surface);
  s_surface = nullptr;
  if (s_queue != nullptr)
    s_api.destroyQueue(s_queue);
  s_queue = nullptr;
}

void Expect() {
  if (s_surface == nullptr || s_callback != nullptr)
    return;
  s_callback = s_api.marshalConstructor(s_surface, kSurfaceFrame,
                                        s_api.callbackInterface, nullptr);
  if (s_callback == nullptr)
    return;
  static void (*s_listener[])(void) = {
      reinterpret_cast<void (*)(void)>(&OnDone)};
  s_api.addListener(s_callback, s_listener, nullptr);
}

void Forget() {
  if (s_callback != nullptr)
    s_api.destroyProxy(s_callback);
  s_callback = nullptr;
}

bool Shown(int timeoutMs) {
  using Clock = std::chrono::steady_clock;
  const auto deadline = Clock::now() + std::chrono::milliseconds(timeoutMs);
  while (s_callback != nullptr) {
    if (s_api.dispatchPending(s_display, s_queue) < 0)
      return true;
    if (s_callback == nullptr)
      break;
    if (s_api.prepareRead(s_display, s_queue) != 0)
      continue; // an event arrived in between: dispatch it
    s_api.flush(s_display);
    const auto left =
        std::chrono::ceil<std::chrono::milliseconds>(deadline - Clock::now());
    pollfd fd{s_api.getFd(s_display), POLLIN, 0};
    const int ready =
        poll(&fd, 1, left.count() > 0 ? static_cast<int>(left.count()) : 0);
    if (ready > 0) {
      if (s_api.readEvents(s_display) < 0)
        return true;
      continue;
    }
    s_api.cancelRead(s_display);
    if (ready < 0 && errno != EINTR)
      return true;
    if (Clock::now() >= deadline) {
      // From here the loop waits for events, not here: on GLFW's queue the
      // callback ends that wait, so a window shown again is drawn at once.
      s_api.setQueue(s_callback, nullptr);
      return false;
    }
  }
  return true;
}

} // namespace app::wlframes

#else

namespace app::wlframes {
bool Attach(GLFWwindow*) { return false; }
void Detach() {}
void Expect() {}
void Forget() {}
bool Shown(int) { return true; }
} // namespace app::wlframes

#endif
