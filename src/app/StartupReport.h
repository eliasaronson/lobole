// SPDX-FileCopyrightText: Elias Högbom Aronsson and Loböle contributors
// SPDX-License-Identifier: AGPL-3.0-or-later

#pragma once

#include <filesystem>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

// What the app does when the graphics path cannot start, or stops: the
// failure as a value, the words a user reads, where they are written, and the
// native box that says them when there is no terminal to read
// (docs/architecture.md#when-the-renderer-cannot-start).
//
// Vulkan-free on purpose, like core: the unit tests check the text, the
// parsers and the device ladder without an instance. app/GpuOwners.cpp
// turns a VkResult into its name (VkResultName) and hands that over.
namespace startup {

// The exit code of a start that found no usable renderer. 1 is a bad flag
// or a taken port, 2 a refused environment variable; a launcher (the
// AppImage smoke, a desktop file's wrapper) can tell this one apart.
inline constexpr int kExitNoRenderer = 3;

// The steps, in words, as the message and the tests both name them.
namespace step {
inline constexpr const char* kGlfwInit = "start the windowing system";
inline constexpr const char* kWindow = "open the main window";
inline constexpr const char* kVulkanLoader = "load Vulkan";
inline constexpr const char* kInstance = "create the Vulkan instance";
inline constexpr const char* kNoDevice = "find a graphics device";
inline constexpr const char* kDevice = "create the graphics device";
inline constexpr const char* kSurface = "open the window surface";
inline constexpr const char* kSwapchain = "set up the swapchain";
inline constexpr const char* kMeshRenderer = "initialise the mesh renderer";
} // namespace step

// One failed start. `result` is a VkResult's NAME ("VK_ERROR_DEVICE_LOST"),
// never the number alone; empty when the step is not a Vulkan call.
struct Failure {
  std::string step;
  std::string result;
  // What else is known: GLFW's last error, the preference that was not
  // honoured.
  std::string detail;
  // Every device the loader offered, as "NVIDIA GeForce RTX 4060 (discrete)".
  std::vector<std::string> devices;
  // Each device tried and how it failed, in the order tried:
  // "NVIDIA GeForce RTX 4060: VK_ERROR_INITIALIZATION_FAILED at device
  // creation".
  std::vector<std::string> attempts;
  // A CPU device (lavapipe, llvmpipe) was among those tried, or was the one
  // a later row (the mesh renderer) failed on: the software restart is no
  // cure for it when it came through a clean loader (LoaderIsClean).
  bool softwareTried = false;
  // Set by the software restart when it failed too: how. The report leads
  // with the first failure and says this after it.
  std::string softwareAttempt;
};

class StartupError : public std::runtime_error {
public:
  explicit StartupError(Failure f);
  const Failure& failure() const { return m_failure; }

private:
  Failure m_failure;
};

// "VK_ERROR_DEVICE_LOST"; "VkResult -1000001004" for one this table does not
// know. Takes the int so this header needs no Vulkan.
std::string VkResultName(int result);

// The message, in words: what failed, what Vulkan said, the devices, what to
// try for that step, the log of this start and where the text is kept.
std::string FailureText(const Failure& f, const std::string& logPath,
                        const std::filesystem::path& failureFile);

// The failure in one line, for renderer.reason and the notices: "could not
// create the Vulkan instance: VK_ERROR_INCOMPATIBLE_DRIVER", then each
// device tried.
std::string FailureReason(const Failure& f);

// <state>/last-startup-failure.txt: the last start that found no renderer.
std::filesystem::path FailureFile(const std::filesystem::path& stateDir);

// Says it everywhere it can be read: stderr, the session log, the failure
// file, and — for a windowed start whose stderr is not a terminal, unless
// LOBOLE_NO_DIALOG=1 — a native box (DialogsWanted). Returns kExitNoRenderer.
int ReportStartupFailure(const Failure& f,
                         const std::filesystem::path& stateDir,
                         const std::string& logPath, bool windowed);

// --- native message boxes -----------------------------------------------
//
// MessageBoxW on Windows. On Linux `zenity`, else `kdialog`, else a desktop
// notification over D-Bus (the portal's inside a Flatpak), which cannot ask
// anything and so names the text file. None of them is shown when
// LOBOLE_NO_DIALOG=1 (every test launch: tests/smoke_app.py), because a box
// nobody will click is a test that never ends.

// LOBOLE_NO_DIALOG=1, or stderr is a terminal (someone is reading it).
bool DialogsWanted();
// Shows `text` and waits for it to be dismissed. False when nothing could
// show it.
// `brief` is what a desktop notification has room for, which cannot show the
// whole text: it should name where the rest is.
bool ShowError(const std::string& title, const std::string& text,
               const std::string& brief);

// A Restart / Quit question that does not block the frame loop: the remote
// keeps serving while it is open. Poll() each iteration.
class Question {
public:
  enum class Answer { Pending, Restart, Quit, Unanswerable };
  Question(const std::string& title, const std::string& text);
  ~Question();
  Question(const Question&) = delete;
  Question& operator=(const Question&) = delete;
  Answer Poll();

private:
  struct Impl;
  std::unique_ptr<Impl> m_impl;
};

// --- the environment ------------------------------------------------------

// LOBOLE_RENDERER: which rung of the device ladder to use. Unset or empty is
// automatic; `none` empties the ladder (a --headless instance then refuses
// every pixel call and loads no driver; the window refuses it at start);
// anything but `software`, `hardware` or `none` is refused, naming them.
enum class RendererChoice { Automatic, Software, Hardware, None };
[[nodiscard]] bool RendererChoiceFromString(std::string_view text,
                                            RendererChoice* out,
                                            std::string* error);

// A switch in the environment (LOBOLE_SAFE_MODE, LOBOLE_NO_DIALOG): `1` is
// on, `0`, empty or unset is off, and anything else is refused, naming the
// variable and the two values — never read as whichever it looks closer to.
[[nodiscard]] bool ZeroOneFromString(std::string_view name,
                                     std::string_view text, bool* out,
                                     std::string* error);

// LOBOLE_FAULT, honoured only with LOBOLE_ALLOW_DEBUG_CRASH=1: a startup
// failure on purpose, for the tests that judge one.
//   device_create          the first device tried fails vkCreateDevice
//   swapchain              the first device tried cannot set up a swapchain
//   renderer_init:<name>   that renderer's Initialize fails (kFaultRenderers)
//   rebuild                a device REBUILD fails device creation on every
//                          rung (start-up is untouched), so a lost device
//                          ends at the backstop (docs/rendering/README.md
//                          #rebuilding-the-device)
//   software_restart       the software restart fails device creation on
//                          every rung, so a start whose first try failed
//                          ends at the report naming both
//   instance               the first vkCreateInstance fails, as with no
//                          driver at all (a --headless bring-up then retries
//                          in software, in the same process)
//   instance_crash         the process aborts creating the first instance,
//                          as a driver that crashes does
// The first three fail the first start only: the software restart
// (--software-fallback) runs without them.
struct Fault {
  enum class Kind {
    None,
    DeviceCreate,
    Swapchain,
    RendererInit,
    Rebuild,
    SoftwareRestart,
    Instance,
    InstanceCrash
  };
  Kind kind = Kind::None;
  std::string renderer; // RendererInit only
};
inline constexpr const char* kFaultRenderers[] = {
    "mesh", "outline", "sketch", "underlay", "field", "stock", "raytracing"};
[[nodiscard]] bool FaultFromString(std::string_view text, bool allowed,
                                   Fault* out, std::string* error);

// --- the device ladder ----------------------------------------------------

struct Device {
  std::string name;
  bool cpu = false; // VK_PHYSICAL_DEVICE_TYPE_CPU: lavapipe, llvmpipe
  int score = 0;    // devicepref's: < 0 ineligible (cannot present here)
  // On the skip list: its driver crashed a start (graphics.json). Not a rung.
  bool skipped = false;
};

// The order to try devices in, as indices: the one devicepref::Choose picks
// for `preferred` first, then the other hardware by score (first on a tie),
// then the software ones. Ineligible devices are not rungs, and neither are
// skipped ones. `Software` keeps only the CPU devices and `Hardware` only the
// rest.
//
// `first` >= 0 puts that device on the first rung whatever the preference
// says, when it is eligible: a rebuild after a loss tries the device that
// was lost again first (the spec's lost state belongs to the logical device;
// the physical one is usually fine), then the usual order.
std::vector<int> DeviceLadder(const std::vector<Device>& devices,
                              const std::string& preferred,
                              RendererChoice choice, int first = -1);

// --- rebuilding the device ------------------------------------------------
//
// The two things that rebuild the device in place
// (docs/rendering/README.md#rebuilding-the-device), and nothing else does:
// a VK_ERROR_DEVICE_LOST (or debug_fault's), and a change of the gpu_device
// preference that moves the first rung.
enum class RebuildReason { DeviceLost, GpuPreference };
const char* RebuildReasonName(RebuildReason reason); // "device_lost", ...

// A device that dies again this soon after a rebuild is not one a second
// rebuild will save.
inline constexpr double kRebuildRetryWindowSeconds = 60.0;

// Whether a loss is rebuilt in place or ends at the backstop (the lost
// state, its report and Restart). `secondsSinceLastRebuild` < 0 = there has
// been none.
enum class LossVerdict { Rebuild, Backstop };
LossVerdict JudgeLoss(double secondsSinceLastRebuild);

// --- device loss ----------------------------------------------------------

// The box a lost device shows: what happened, that the work is saved for
// recovery (`autosaved` documents; the report folder), Restart or Quit.
std::string DeviceLossText(const std::string& reason, int autosaved,
                           const std::filesystem::path& reportDir);

// Starts this executable again with `args` (argv[1..], as given), replacing
// this process where the OS can (execv: the pid stays, so a launcher that
// watches it keeps watching) and otherwise starting it and returning true for
// the caller to exit. False with `error` when it could not. The caller has
// already let go of what the new process will want: the remote port, the
// session marker, a terminal panel's child.
bool Relaunch(const std::vector<std::string>& args, std::string* error);

// --- software rendering when the GPU will not ----------------------------
//
// docs/rendering/README.md#software-rendering-when-the-gpu-will-not: a start
// that cannot get a hardware renderer restarts itself on the host's
// lavapipe, through a loader that sees that driver alone and no implicit
// layer.

// The restart's own flag: only the software rungs, and the loop guard.
inline constexpr const char* kSoftwareFallbackFlag = "--software-fallback";

// LOBOLE_SOFTWARE_DRIVER: unset or empty searches (FindSoftwareDriver);
// `none` turns the automatic restart off; anything else must be the path of
// a Vulkan driver manifest, and is refused when it is not one.
struct SoftwareDriverChoice {
  enum class Kind { Automatic, None, Manifest } kind = Kind::Automatic;
  std::filesystem::path manifest;
};
[[nodiscard]] bool SoftwareDriverFromString(std::string_view text,
                                            SoftwareDriverChoice* out,
                                            std::string* error);

// The `ICD.library_path` a driver manifest names, or empty when the file is
// not one (unreadable, not JSON, no library_path).
std::string ManifestLibrary(const std::filesystem::path& manifest);
// Where the loader looks for driver manifests, in its order: XDG_CONFIG_HOME
// (default ~/.config), /etc, XDG_DATA_HOME (default ~/.local/share), each of
// XDG_DATA_DIRS (default /usr/local/share:/usr/share), each + vulkan/icd.d;
// and NixOS's /run/opengl-driver/share/vulkan/icd.d. Read from the
// environment at every call.
std::vector<std::filesystem::path> DriverSearchDirs();
// The first manifest in `dirs` (each in name order) whose library is
// lavapipe (`libvulkan_lvp`), or empty. Reads files; loads nothing.
std::filesystem::path
FindSoftwareDriverIn(const std::vector<std::filesystem::path>& dirs);
// Where a package that carries its own lavapipe puts the manifest: the data
// directory's vulkan/icd.d (the GUI AppImage's, whose AppRun also hands it
// to the loader in VK_ADD_DRIVER_FILES;
// docs/packaging/README.md#the-gui-appimage).
std::filesystem::path BundledDriverDir();
// Whether a VK_ADD_DRIVER_FILES value names only manifests in
// BundledDriverDir(): the package's addition, not the user's.
bool IsBundledDriverAddition(const std::string& value);
// The manifest the restart would use: the override's, none for `none`, else
// the search's: the loader's directories, then BundledDriverDir(). Always
// empty off Linux, where nothing is bundled.
std::filesystem::path FindSoftwareDriver(const SoftwareDriverChoice& choice);

// Whether the steps' failure is one software rendering can cure: the
// instance, no device, the device, the surface, the swapchain, the mesh
// renderer. Not the windowing system, the window or the loader.
bool SoftwareCures(const std::string& step);
// The loader here sees `manifest` alone and no implicit layer: what the
// restart sets up (SetSoftwareEnvironment).
bool LoaderIsClean(const std::filesystem::path& manifest);
// VK_DRIVER_FILES and VK_ICD_FILENAMES = manifest, VK_ADD_DRIVER_FILES
// unset, VK_LOADER_LAYERS_DISABLE=~implicit~.
void SetSoftwareEnvironment(const std::filesystem::path& manifest);
// The loader variables this environment sets, as "NAME=value": what may
// have been in the way, for the notice.
std::vector<std::string> LoaderEnvironment();

// Whether this start should restart on software instead of reporting `f`.
// `restart` is true in the restart itself (kSoftwareFallbackFlag); a choice
// other than Automatic is the user's; `manifest` is FindSoftwareDriver's.
bool ShouldRestartInSoftware(const Failure& f, bool restart,
                             RendererChoice choice,
                             const std::filesystem::path& manifest);

// <state>/renderer-fallback.json: what the first start could not do, for the
// restart to say. Written by the start that restarts, read by the restart.
struct FallbackRecord {
  Failure failure;
  std::string manifest;
  std::string build; // BuildId()
  // LoaderEnvironment() of the start that failed.
  std::vector<std::string> environment;
};
std::filesystem::path FallbackRecordFile(const std::filesystem::path& stateDir);
bool WriteFallbackRecord(const std::filesystem::path& stateDir,
                         const FallbackRecord& record);
std::optional<FallbackRecord>
ReadFallbackRecord(const std::filesystem::path& stateDir);

// What to do about software rendering that the user did not ask for: the
// rows of the failure report's tips that fit the step (the driver and the
// loader by distribution, 3D acceleration in a VM), the loader variable or
// layer that was in the way when there was one, and LOBOLE_SOFTWARE_DRIVER=
// none for the report instead.
std::string FallbackAdvice(const Failure& f,
                           const std::vector<std::string>& environment);

// "0.2.1 (abc1234, Release)": a skip list entry and the records hold to it.
std::string BuildId();

// <state>/graphics-attempt.json: what the start is doing in the graphics
// path, written before the instance and before each rung, removed at the
// first frame, on a StartupError and on a clean exit. One left behind by a
// process that is gone says where it died.
struct GraphicsAttempt {
  std::string stage;          // "instance" or "device"
  std::string device, driver; // stage "device"
  std::string build;
  long pid = 0;
};
std::filesystem::path
GraphicsAttemptFile(const std::filesystem::path& stateDir);
void WriteGraphicsAttempt(const std::filesystem::path& stateDir,
                          const GraphicsAttempt& attempt);
std::optional<GraphicsAttempt>
ReadGraphicsAttempt(const std::filesystem::path& stateDir);
void RemoveGraphicsAttempt(const std::filesystem::path& stateDir);

// <state>/graphics.json's skip list: devices whose driver crashed a start,
// left off the ladder while the driver version and the build are the ones
// recorded.
struct SkippedDevice {
  std::string device, driver, build, why;
};
std::filesystem::path GraphicsStateFile(const std::filesystem::path& stateDir);
std::vector<SkippedDevice>
ReadSkippedDevices(const std::filesystem::path& stateDir);
bool WriteSkippedDevices(const std::filesystem::path& stateDir,
                         const std::vector<SkippedDevice>& skipped);

} // namespace startup
