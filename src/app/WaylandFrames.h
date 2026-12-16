// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

struct GLFWwindow;

// Has the compositor shown the last frame? Asked of Wayland itself, with a
// frame callback of our own on the window's surface
// (docs/rendering/frame-pacing.md#a-window-that-is-not-shown). The driver
// waits for the same callback inside a FIFO present, with no timeout; ours is
// requested just before that present, so it travels with the same commit and
// answers the same question, and this wait has one.
//
// Not VK_KHR_present_wait: on both Mesa and NVIDIA its wait ends for a frame
// a hidden window never showed, and the next present then blocks.
//
// libwayland-client is the one GLFW has loaded; nothing is linked. Everywhere
// but a Wayland window Attach returns false and the rest does nothing.
namespace app::wlframes {

// Once, when the window exists. False: not Wayland, or libwayland lacks a
// function this needs.
bool Attach(GLFWwindow* window);
// Before the window is destroyed.
void Detach();

// Ask for the callback of the next commit, which is the present's. At most
// one is outstanding.
void Expect();
// Forget an outstanding callback: the swapchain it was asked for is gone.
void Forget();
// Has the frame last expected been shown? Waits up to `timeoutMs` for it. True
// with none outstanding, and when the connection has failed (the present that
// follows reports that). After a false, glfwWaitEvents returns when it comes.
bool Shown(int timeoutMs);

} // namespace app::wlframes
