// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#include "remote/RemoteServer.h"

#include "remote/InstanceRegistry.h"
#include "remote/results/DispatchResults.h"

#include <Standard_Failure.hxx>

#include "cad/CADKernel.h"
#include "cad/CADMaterials.h"
#include "cad/FaceSelector.h"
#include "cad/MeshExport.h"
#include "common/Logger.h"
#include "common/Watchdog.h"
#include "core/Conventions.h"
#include "core/Expression.h"
#include "core/MassProps.h"
#include "core/Measure.h"
#include "core/drawing/DrawingExport.h"
#include "core/features/DerivedFeature.h"
#include "core/features/SketchFeature.h"
#include "core/io/Autosaver.h"
#include "core/io/Checkpoints.h"
#include "core/io/GitVault.h"
#include "core/io/Keymap.h"
#include "core/io/Serialization.h"
#include "core/io/Settings.h"
#include "core/sketch/SketchSolver.h"
#include "remote/RefusalLog.h"
#include "remote/RemoteAssembly.h"
#include "remote/RemoteCam.h"
#include "remote/RemoteConfigurations.h"
#include "remote/RemoteDrawings.h"
#include "remote/RemoteHelpers.h"
#include "remote/RemoteModeling.h"
#include "remote/RemoteMotion.h"
#include "remote/RemoteProject.h"
#include "remote/RemoteSimulation.h"
#include "remote/ReturnsCheck.h"
#include "remote/RpcErrors.h"
#include "remote/RpcParams.h"

#include "render/Camera.h"
#include "render/FrameTimer.h"
#include "render/MeshRenderer.h"
#include "render/RayTracingRenderer.h"
#include "render/RenderSheet.h"
#include "ui/AssemblyActions.h"
#include "ui/BackgroundJobs.h"
#include "ui/CamJobs.h"
#include "ui/Commands.h" // ActiveContext (get_keymap)
#include "ui/DerivedActions.h"
#include "ui/DocumentSlots.h"
#include "ui/PreviewFeature.h"
#include "ui/ProjectActions.h"
#include "ui/RendererSync.h"
#include "ui/SelectionPipeline.h" // ResolveFaceItem (U1b)
#include "ui/SettingsWindow.h"    // ApplySettings / the save debounce
#include "ui/SimulationActions.h"
#include "ui/SketchInteraction.h" // FaceElementRef
#include "ui/VariableActions.h"
#include "ui/ViewActions.h"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <map>
#include <string_view>

#include "imgui.h"
#ifdef HAVE_TEST_ENGINE
#include "imgui_te_context.h"
#include "imgui_te_engine.h"
#endif

#include <cstring>

using nlohmann::json;

#include "remote/RemoteServerInternal.h"

// The connection itself: the listening socket, the reader and client threads,
// and framing a response. Nothing here knows what a method MEANS.
//
// The screenshot handshake is here too, because it belongs to the session
// rather than to any one RPC -- the frame loop asks whether a capture is
// wanted and reports back when it lands.
// Split out of RemoteServer.cpp (docs/architecture.md#the-remote-json-rpc).
// RemoteServer.h is unchanged: these are the same class's members,
// defined across three translation units instead of one.

// --- Sockets: BSD on Linux/mac, Winsock on Windows (loopback JSON-RPC only)
// ---
#if defined(_WIN32)
#include <winsock2.h>
#include <ws2tcpip.h>
namespace {
// Winsock needs global init; a static object brackets the process lifetime.
struct WinsockInit {
  WinsockInit() {
    WSADATA d;
    WSAStartup(MAKEWORD(2, 2), &d);
  }
  ~WinsockInit() { WSACleanup(); }
} g_winsockInit;
inline int SockClose(int fd) { return ::closesocket(fd); }
inline long SockRead(int fd, void* b, size_t n) {
  return ::recv(fd, static_cast<char*>(b), static_cast<int>(n), 0);
}
inline long SockWrite(int fd, const void* b, size_t n) {
  return ::send(fd, static_cast<const char*>(b), static_cast<int>(n), 0);
}
// Wakes a client thread blocked reading `fd`. shutdown() does that on POSIX
// but not here: a headless instance asked to stop with a client still
// connected waited in Stop() for good (seen under Wine). Cancelling the
// socket's I/O ends the blocked recv, which then closes the socket itself.
inline void SockNoSigpipe(int) {} // Windows has no SIGPIPE
inline void SockWake(int fd) {
  ::shutdown(fd, SD_BOTH);
  CancelIoEx(reinterpret_cast<HANDLE>(static_cast<intptr_t>(fd)), nullptr);
}
} // namespace
#ifndef SHUT_RDWR
#define SHUT_RDWR SD_BOTH
#endif
#else
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
namespace {
inline int SockClose(int fd) { return ::close(fd); }
inline long SockRead(int fd, void* b, size_t n) { return ::read(fd, b, n); }
inline void SockWake(int fd) { ::shutdown(fd, SHUT_RDWR); }
// A client that dies while its answer is being written (a stage script
// killed at its cap_s) resets the connection, and the next write() to it
// raised SIGPIPE, whose default action ended the app at once: no crash
// report, no log line, the next client "not reachable"
// (tests/client_vanishes_smoke.py). The write fails with EPIPE instead.
inline long SockWrite(int fd, const void* b, size_t n) {
#if defined(MSG_NOSIGNAL)
  return ::send(fd, b, n, MSG_NOSIGNAL);
#else
  return ::write(fd, b, n); // macOS: SO_NOSIGPIPE, set on accept
#endif
}
inline void SockNoSigpipe([[maybe_unused]] int fd) {
#if defined(SO_NOSIGPIPE)
  int on = 1;
  ::setsockopt(fd, SOL_SOCKET, SO_NOSIGPIPE, &on, sizeof on);
#endif
}
} // namespace
#endif

namespace {
// How deep a request may nest. The deepest real one (a batch of sketch
// features) is about a dozen levels, and the hostile sweep sends values 64
// deep that must still reach their handlers.
constexpr int kMaxRequestDepth = 256;

// A line that is HTTP, not JSON-RPC: a request line ("POST / HTTP/1.1") or a
// Host header. A web page can POST to localhost without asking anyone, and
// the server used to refuse the header lines one by one and then RUN the JSON
// in the body: any site open in a browser could drive an instance that reads
// and writes files. The request line always comes first, so hanging up on it
// leaves nothing of the request behind (tests/http_on_rpc_port_smoke.py).
bool LooksLikeHttp(std::string_view line) {
  static constexpr std::string_view kMethods[] = {
      "GET ",     "POST ",  "PUT ",     "DELETE ", "HEAD ",
      "OPTIONS ", "PATCH ", "CONNECT ", "TRACE "};
  for (std::string_view m : kMethods)
    if (line.starts_with(m))
      return line.find(" HTTP/") != std::string_view::npos;
  static constexpr std::string_view kHost = "host:";
  if (line.size() < kHost.size())
    return false;
  for (size_t i = 0; i < kHost.size(); ++i)
    if (std::tolower(static_cast<unsigned char>(line[i])) != kHost[i])
      return false;
  return true;
}
} // namespace

// True when the executable this process is running has been replaced or
// removed on disk since it started. See the `ping` handler for why.
bool BinaryReplaced() {
#ifdef __linux__
  std::error_code ec;
  const std::string exe =
      std::filesystem::read_symlink("/proc/self/exe", ec).string();
  if (ec)
    return false;
  static const std::string kDeleted = " (deleted)";
  return exe.size() >= kDeleted.size() &&
         exe.compare(exe.size() - kDeleted.size(), kDeleted.size(), kDeleted) ==
             0;
#else
  return false;
#endif
}

// The one live server. RemoteUiActions.cpp needs it: the reusable test the
// engine runs has no argument, so the queued action is reached through here.
RemoteServer* g_RemoteServerInstance = nullptr;

RemoteServer::~RemoteServer() { Stop(); }

const char* ModeName(RemoteMode mode) {
  switch (mode) {
  case RemoteMode::Gui:
    return "gui";
  case RemoteMode::Headless:
    return "headless";
  }
  return "headless"; // unreachable; the safe answer is the capability floor
}

bool RemoteServer::Start(uint16_t port, RemoteMode mode, bool bindAll) {
  m_mode = mode;
  g_RemoteServerInstance = this;

  // Bind synchronously so a taken/privileged port fails Start (headless CI
  // must exit non-zero, not serve nothing); the thread only accepts.
  m_listenFd = ::socket(AF_INET, SOCK_STREAM, 0);
  int opt = 1;
  // Winsock's optval is const char*; POSIX takes const void* (accepts this
  // too).
  ::setsockopt(m_listenFd, SOL_SOCKET, SO_REUSEADDR,
               reinterpret_cast<const char*>(&opt), sizeof(opt));
  sockaddr_in addr{};
  addr.sin_family = AF_INET;
  // Loopback unless explicitly told otherwise: this interface can create,
  // read, overwrite and export files with no authentication of any kind.
  addr.sin_addr.s_addr = htonl(bindAll ? INADDR_ANY : INADDR_LOOPBACK);
  // Port 0 asks the KERNEL to choose, and the chosen port is read back below.
  // That closes a race every test script here used to run: pick a free port
  // by binding 0, CLOSE the socket, then hand the number to a child that
  // binds it later — between those two steps the same port can be handed to
  // somebody else. Binding once, in the process that keeps it, has no window.
  addr.sin_port = htons(port);
  if (::bind(m_listenFd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) <
          0 ||
      ::listen(m_listenFd, SOMAXCONN) < 0) {
    LOG_ERROR("Remote control: cannot listen on port {}", port);
    SockClose(m_listenFd);
    m_listenFd = -1;
    return false;
  }
  if (port == 0) {
    sockaddr_in actual{};
    // Winsock spells this `int`, POSIX `socklen_t`; the packaging/windows
    // shim surface is deliberately small, so do not add a typedef for one use.
#ifdef _WIN32
    int len = sizeof(actual);
#else
    socklen_t len = sizeof(actual);
#endif
    if (::getsockname(m_listenFd, reinterpret_cast<sockaddr*>(&actual), &len) <
        0) {
      LOG_ERROR("Remote control: bound a port the OS will not name");
      SockClose(m_listenFd);
      m_listenFd = -1;
      return false;
    }
    port = ntohs(actual.sin_port);
  }

  m_running = true;
  m_port = port;
  m_thread = std::thread([this] { ReaderThread(); });
  // Announce it so a client can FIND this instance rather than be told which
  // port to assume (remote/InstanceRegistry.h). The registry records the
  // MODE, which is what decides whether renders are possible; whether the
  // GUI can be driven is per-build and `ping` reports it.
  remote::AnnounceInstance(port, ModeName(mode));
  if (bindAll) {
    LOG_WARN("Remote control listening on 0.0.0.0:{} — UNAUTHENTICATED, and "
             "it can read and write files. Only do this inside a sandbox you "
             "trust (a container with a published port, not a shared LAN).",
             port);
  } else {
    LOG_INFO("Remote control listening on 127.0.0.1:{}", port);
  }
  return true;
}

bool RemoteServer::UiActionsAvailable() const {
#ifdef HAVE_TEST_ENGINE
  return m_engine != nullptr;
#else
  return false;
#endif
}

void RemoteServer::WaitForRequest(std::chrono::milliseconds most) {
  std::unique_lock<std::mutex> lock(m_queueMutex);
  m_arrived.wait_for(lock, most, [&] { return m_arrivals != m_arrivalsSeen; });
  m_arrivalsSeen = m_arrivals;
}

bool RemoteServer::StartRecording(const std::string& path) {
  m_recording.open(path, std::ios::trunc);
  if (!m_recording.is_open()) {
    LOG_ERROR("Cannot open session recording file {}", path);
    return false;
  }
  LOG_INFO("Recording session to {}", path);
  return true;
}

void RemoteServer::Stop() {
  if (!m_running)
    return;
  m_running = false;
  remote::returns::FlushLog();
  remote::refusals::Flush();
  if (m_port != 0) {
    remote::WithdrawInstance(
        m_port); // a crash leaves it; readers check the pid
    m_port = 0;
  }
  {
    // A connection still in the map has not been closed: its thread forgets
    // it before closing the fd, under this lock.
    std::lock_guard<std::mutex> lock(m_clientsMutex);
    for (const auto& [number, connection] : m_connections)
      SockWake(connection->fd);
  }
  if (m_listenFd >= 0) {
    ::shutdown(m_listenFd, SHUT_RDWR);
    SockClose(m_listenFd);
    m_listenFd = -1;
  }
  if (m_thread.joinable())
    m_thread.join();
  for (std::thread& t : m_clientThreads)
    if (t.joinable())
      t.join();
  m_clientThreads.clear();
}

void RemoteServer::ReaderThread() {
  while (m_running) {
    int client = ::accept(m_listenFd, nullptr, nullptr);
    if (client < 0)
      break;
    SockNoSigpipe(client);
    std::lock_guard<std::mutex> lock(m_clientsMutex);
    if (m_connections.size() >= 8) { // runaway-connection backstop
      SockClose(client);
      continue;
    }
    const uint64_t connection = m_nextConnection++;
    auto open = std::make_shared<Connection>();
    open->fd = client;
    m_connections.emplace(connection, std::move(open));
    m_clientThreads.emplace_back(
        [this, client, connection] { ClientThread(client, connection); });
    LOG_INFO("Remote control: client connected ({} active)",
             m_connections.size());
  }
}

void RemoteServer::ClientThread(int client, uint64_t connection) {
  std::string buffer;
  char chunk[4096];
  while (m_running) {
    auto n = SockRead(client, chunk, sizeof(chunk));
    if (n <= 0)
      break;
    buffer.append(chunk, static_cast<size_t>(n));

    size_t pos;
    bool hangUp = false;
    while ((pos = buffer.find('\n')) != std::string::npos) {
      std::string line = buffer.substr(0, pos);
      buffer.erase(0, pos + 1);
      if (line.empty())
        continue;
      if (LooksLikeHttp(line)) {
        LOG_WARN("Remote control: an HTTP request on the JSON-RPC port, "
                 "refused and closed (a web page reaching localhost?)");
        hangUp = true;
        break;
      }

      Request request;
      request.connection = connection;
      try {
        // Refused past kMaxRequestDepth while it is parsed: nlohmann parses
        // iteratively but copies recursively, a level a stack frame, and the
        // params are copied from here on. A line nested 100 000 deep
        // overflowed this thread's stack and took the instance down.
        json msg = json::parse(line, [](int depth, json::parse_event_t, json&) {
          if (depth > kMaxRequestDepth)
            throw std::runtime_error("nesting deeper than " +
                                     std::to_string(kMaxRequestDepth) +
                                     " levels");
          return true;
        });
        request.id = msg.value("id", json());
        request.method = msg.value("method", "");
        request.params = msg.value("params", json::object());
      } catch (const std::exception& e) {
        RespondError(connection, nullptr, {},
                     std::string("parse: ") + e.what());
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(m_queueMutex);
        m_requests.push_back(std::move(request));
        ++m_arrivals;
      }
      m_arrived.notify_one();
      // Outside the lock: wake a throttled frame loop so the request is
      // pumped now, not after the idle timeout
      // (docs/rendering/frame-pacing.md#idle-throttle).
      if (m_wake)
        m_wake();
    }
    if (hangUp)
      break;
  }
  std::shared_ptr<Connection> closing;
  {
    std::lock_guard<std::mutex> lock(m_clientsMutex);
    // Forgotten BEFORE the fd is closed, so nothing can look this connection
    // up and find an fd the kernel has already handed to the next client
    // (tests/parked_reply_smoke.py, tests/answer_to_wrong_client_smoke.py).
    auto it = m_connections.find(connection);
    if (it != m_connections.end()) {
      closing = it->second;
      m_connections.erase(it);
    }
    // The pump cancels the study jobs this connection started, unless they
    // were asked to outlive it.
    m_closedConnections.push_back(connection);
  }
  if (closing) {
    // And closed under its write lock: an answer Send looked up just before
    // the erase finishes writing (or fails) before the number is reused.
    std::lock_guard<std::mutex> lock(closing->write);
    closing->closed = true;
    SockClose(client);
  } else {
    SockClose(client);
  }
  if (m_wake)
    m_wake();
  LOG_INFO("Remote control: client disconnected");
}

// A message as one line. A string that is not valid UTF-8 -- a parse error
// quoting the bytes it choked on, a refusal echoing a name cut mid-character
// -- is written with U+FFFD in place of the bad bytes: nlohmann's default
// throws, and from a client thread that was std::terminate, so one line of
// invalid UTF-8 took the app down (hostile_params_smoke's raw lines).
static std::string Dump(const json& message) {
  return message.dump(-1, ' ', false, json::error_handler_t::replace);
}

void RemoteServer::NoteDropped(uint64_t connection, const char* why) {
  if (m_lastDropped.exchange(connection) != connection)
    LOG_INFO("Remote control: an answer for connection {} was dropped, {}",
             connection, why);
}

void RemoteServer::Send(uint64_t connection, const json& message) {
  if (connection == 0)
    return;
  // JSON has no NaN or infinity, and nlohmann writes them as `null`: a NaN
  // volume would reach the caller as a missing value, a default where the
  // answer should be. Each one is still written as null, and the message
  // lists where they are (docs/scripting/rpc.md#what-a-response-carries).
  // Not an error after the fact: a mutating call has already happened.
  // A stated expectation that missed (docs/scripting/rpc.md#expect): the
  // judge leaves its sentences in the answer, and they travel beside it, as
  // `nonfinite` does, so a client raises on them without reading the result.
  if (message.is_object() && message.contains("result") &&
      message["result"].is_object()) {
    const json& result = message["result"];
    const json* missed = nullptr;
    if (result.contains("expect_failed"))
      missed = &result["expect_failed"];
    else if (result.contains("expect") && result["expect"].is_object() &&
             result["expect"].contains("expect_failed"))
      missed = &result["expect"]["expect_failed"];
    if (missed != nullptr) {
      json lifted = message;
      lifted["expect_failed"] = *missed;
      json& r = lifted["result"];
      if (r.contains("expect_failed"))
        r.erase("expect_failed");
      else
        r["expect"].erase("expect_failed");
      return Send(connection, lifted);
    }
  }
  std::string line;
  if (std::vector<std::string> bad = remote::NonFinitePointers(message);
      !bad.empty() && message.is_object()) {
    char label[160];
    watchdog::CopyLabel(label, sizeof label);
    LOG_WARN("{}: the answer holds {} non-finite number(s), sent as null: "
             "{}{}",
             label[0] != '\0' ? label : "a message", bad.size(), bad.front(),
             bad.size() > 1 ? " ..." : "");
    json marked = message;
    marked["nonfinite"] = std::move(bad);
    line = Dump(marked) + "\n";
  } else {
    line = Dump(message) + "\n";
  }
  // By the connection's number, never its fd: a queued answer for a client
  // that has left reached whoever was given the same fd next
  // (tests/answer_to_wrong_client_smoke.py).
  std::shared_ptr<Connection> to;
  {
    std::lock_guard<std::mutex> lock(m_clientsMutex);
    auto it = m_connections.find(connection);
    if (it != m_connections.end())
      to = it->second;
  }
  if (!to)
    return NoteDropped(connection, "its client had disconnected");
  std::lock_guard<std::mutex> lock(to->write);
  if (to->closed)
    return NoteDropped(connection, "its client had disconnected");
  size_t sent = 0;
  while (sent < line.size()) {
    auto n = SockWrite(to->fd, line.data() + sent, line.size() - sent);
    if (n <= 0) {
      char why[96];
      snprintf(why, sizeof why, "its client hung up (%zu of %zu bytes sent)",
               sent, line.size());
      return NoteDropped(connection, why);
    }
    sent += static_cast<size_t>(n);
  }
}

void RemoteServer::Respond(uint64_t connection, const json& id,
                           const json& result) {
  Send(connection, {{"id", id}, {"result", result}});
}

void RemoteServer::RespondAnswer(const std::string& method, uint64_t connection,
                                 const json& id, const json& result) {
  if (remote::returns::Active())
    if (auto drift = remote::returns::Check(method, result)) {
      RespondError(connection, id, method, drift->what(), drift->diagnostic);
      return;
    }
  Respond(connection, id, result);
}

void RemoteServer::RespondError(uint64_t connection, const json& id,
                                const std::string& method,
                                const std::string& error,
                                const json& diagnostic) {
  NoteRefusal(method, diagnostic, error);
  json message{{"id", id}, {"error", error}};
  if (!diagnostic.is_null())
    message["diagnostic"] = diagnostic;
  Send(connection, message);
}

// ---------------------------------------------------------------------------
// Main-thread dispatch

bool RemoteServer::WantsScreenshot(std::string& path) {
  if (!m_screenshotPending)
    return false;
  // Not while the camera is still moving. A camera move ANIMATES for about a
  // second, so a capture taken straight after one shows a frame part way
  // through the turn — a view nobody asked for, and one that reads as a bug in
  // whatever was being looked at. Two false findings in one dogfooding session
  // came from exactly this (docs/rendering/README.md#screenshots). The `view`
  // RPC already dodges it by snapping instead of animating; every other route
  // into a camera move — menu_click, the view cube, AlignToFace — does not, so
  // the wait belongs here, where all of them pass through.
  //
  // Capped, because "wait for a condition" and "wait forever" are one bug
  // apart: 300 frames is several times the longest animation, and after it the
  // capture goes ahead rather than leaving a client with no answer.
  constexpr int kMaxHeldFrames = 300;
  //
  // Nor while a big assembly is still appearing: the frames place its parts
  // as their meshes finish (docs/assemblies/README.md#opening-a-big-assembly),
  // and a capture part way through shows half a car.
  if (m_state != nullptr &&
      ((m_state->camera != nullptr && m_state->camera->IsAnimating()) ||
       ui::ProjectionPending(*m_state)) &&
      m_screenshotHeldFrames < kMaxHeldFrames) {
    m_screenshotHeldFrames++;
    return false;
  }
  path = m_screenshotPath;
  return true;
}

void RemoteServer::ScreenshotDone(bool ok, const std::string& error,
                                  float dominant, uint64_t frameHash) {
  m_screenshotPending = false;
  // Frame postconditions: a capture that "succeeded" but shows nothing (or
  // shows the same thing again) is the trap — warn in the same response.
  std::vector<std::string> warnings;
  if (ok) {
    char buf[160];
    if (dominant > 0.95f) {
      snprintf(buf, sizeof buf,
               "%.0f%% of the frame is a single color — is the camera aimed "
               "at the model? (fit_view, or render_sheet for framed views)",
               dominant * 100.0f);
      warnings.push_back(buf);
    }
    if (frameHash != 0 && frameHash == m_lastFrameHash)
      warnings.push_back(
          "frame is pixel-identical to the previous capture — did the scene "
          "or camera actually change?");
    m_lastFrameHash = frameHash;
  }
  if (m_sheet.active) {
    // A sheet tile: progress (and the final response) belong to the pump.
    if (!ok) {
      RespondError(m_sheet.connection, m_sheet.id, "render_sheet",
                   "render_sheet capture failed: " + error);
      for (const std::string& tile : m_sheet.tilePaths)
        std::filesystem::remove(tile);
      m_sheet = SheetJob{};
      return;
    }
    const size_t tile = m_sheet.nextView - 1; // the tile just captured
    for (const std::string& w : warnings)
      m_sheet.warnings.push_back((tile < m_sheet.views.size()
                                      ? "view '" + m_sheet.views[tile] + "': "
                                      : "") +
                                 w);
    return;
  }
  if (ok) {
    remote::ScreenshotAnswer resp;
    resp.path = m_screenshotPath;
    // Where the 3D view sits inside the captured framebuffer. A caller that
    // wants to reason about PIXELS — a render regression test, a diffing
    // script — otherwise has to guess which part of the image is the model
    // and which is panel chrome, and guesses go stale with the layout.
    if (m_state) {
      resp.viewport = remote::CaptureViewport{
          (int)m_state->viewportPos.x, (int)m_state->viewportPos.y,
          (int)m_state->viewportSize.x, (int)m_state->viewportSize.y};
    }
    if (!warnings.empty())
      resp.warnings = warnings;
    RespondAnswer("screenshot", m_screenshotConnection, m_screenshotId,
                  remote::Answer(resp));
  } else {
    RespondError(m_screenshotConnection, m_screenshotId, "screenshot", error);
  }
}
