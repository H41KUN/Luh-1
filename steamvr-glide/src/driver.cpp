// SteamVR "glide" driver: moves the whole playspace with the right thumbstick.
// Method: hook IVRServerDriverHost::TrackedDevicePoseUpdated and add an offset to
// vecWorldFromDriverTranslation of every device; hook IVRDriverInput to read the stick.
#define NOMINMAX
#include <windows.h>
#include <openvr_driver.h>
#include "MinHook.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <unordered_map>
#include <vector>

using namespace vr;

namespace {

struct Comp { PropertyContainerHandle_t container; int axis; float value; int hand; };

std::mutex g_mu;
std::unordered_map<VRInputComponentHandle_t, Comp> g_comps;

std::atomic<float> g_speed{2.0f};
float g_step = 0.25f, g_deadzone = 0.2f;
bool g_strafe = true, g_swallow = false;
int g_targetRole = TrackedControllerRole_RightHand;

std::atomic<float> g_fx{0.f}, g_fz{-1.f};
std::atomic<double> g_offX{0.0}, g_offY{0.0}, g_offZ{0.0};
std::atomic<bool> g_run{false};
std::thread g_thread;

using PoseFn = void (*)(void*, uint32_t, const DriverPose_t&, uint32_t);
using CreateScalarFn = EVRInputError (*)(void*, PropertyContainerHandle_t, const char*,
                                         VRInputComponentHandle_t*, EVRScalarType, EVRScalarUnits);
using UpdateScalarFn = EVRInputError (*)(void*, VRInputComponentHandle_t, float, double);
PoseFn g_origPose = nullptr;
CreateScalarFn g_origCreate = nullptr;
UpdateScalarFn g_origUpdate = nullptr;

void Log(const char* msg) {
  if (VRDriverLog()) { VRDriverLog()->Log("[glide] "); VRDriverLog()->Log(msg); VRDriverLog()->Log("\n"); }
}

HmdQuaternion_t Mul(const HmdQuaternion_t& a, const HmdQuaternion_t& b) {
  HmdQuaternion_t r;
  r.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
  r.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
  r.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
  r.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
  return r;
}

void Detour_Pose(void* self, uint32_t id, const DriverPose_t& pose, uint32_t size) {
  if (size != sizeof(DriverPose_t)) { g_origPose(self, id, pose, size); return; }
  DriverPose_t p = pose;
  if (id == k_unTrackedDeviceIndex_Hmd && pose.poseIsValid) {
    HmdQuaternion_t q = Mul(pose.qWorldFromDriverRotation, pose.qRotation);
    float fx = -2.f * (q.x * q.z + q.w * q.y);
    float fz = -(1.f - 2.f * (q.x * q.x + q.y * q.y));
    float len = std::sqrt(fx * fx + fz * fz);
    if (len > 0.2f) { g_fx = fx / len; g_fz = fz / len; }
  }
  p.vecWorldFromDriverTranslation[0] += g_offX;
  p.vecWorldFromDriverTranslation[1] += g_offY;
  p.vecWorldFromDriverTranslation[2] += g_offZ;
  g_origPose(self, id, p, size);
}

EVRInputError Detour_CreateScalar(void* self, PropertyContainerHandle_t c, const char* name,
                                  VRInputComponentHandle_t* h, EVRScalarType t, EVRScalarUnits u) {
  EVRInputError e = g_origCreate(self, c, name, h, t, u);
  if (e == VRInputError_None && name && h) {
    int axis = -1;
    if (!std::strcmp(name, "/input/joystick/x") || !std::strcmp(name, "/input/thumbstick/x")) axis = 0;
    if (!std::strcmp(name, "/input/joystick/y") || !std::strcmp(name, "/input/thumbstick/y")) axis = 1;
    if (axis >= 0) {
      std::lock_guard<std::mutex> lk(g_mu);
      g_comps[*h] = Comp{c, axis, 0.f, -1};
    }
  }
  return e;
}

EVRInputError Detour_UpdateScalar(void* self, VRInputComponentHandle_t h, float v, double t) {
  bool swallow = false;
  {
    std::lock_guard<std::mutex> lk(g_mu);
    auto it = g_comps.find(h);
    if (it != g_comps.end()) {
      it->second.value = v;
      swallow = g_swallow && it->second.hand == g_targetRole;
    }
  }
  return g_origUpdate(self, h, swallow ? 0.f : v, t);
}

bool Down(int vk) { return (GetAsyncKeyState(vk) & 0x8000) != 0; }

void Worker() {
  timeBeginPeriod(1);
  LARGE_INTEGER freq, last, now;
  QueryPerformanceFrequency(&freq);
  QueryPerformanceCounter(&last);
  ULONGLONG lastRole = 0;
  bool pUp = false, pDown = false, pReset = false;

  while (g_run) {
    Sleep(2);
    QueryPerformanceCounter(&now);
    double dt = double(now.QuadPart - last.QuadPart) / double(freq.QuadPart);
    last = now;
    if (dt > 0.1) dt = 0.1;

    // Resolve which hand each stick component belongs to (retry until role is known).
    if (GetTickCount64() - lastRole > 500) {
      lastRole = GetTickCount64();
      std::vector<std::pair<VRInputComponentHandle_t, PropertyContainerHandle_t>> todo;
      { std::lock_guard<std::mutex> lk(g_mu);
        for (auto& kv : g_comps) if (kv.second.hand < 0) todo.push_back({kv.first, kv.second.container}); }
      for (auto& t : todo) {
        ETrackedPropertyError err = TrackedProp_Success;
        int32_t role = VRProperties()->GetInt32Property(t.second, Prop_ControllerRoleHint_Int32, &err);
        if (err == TrackedProp_Success && role > 0) {
          std::lock_guard<std::mutex> lk(g_mu);
          auto it = g_comps.find(t.first);
          if (it != g_comps.end()) it->second.hand = role;
        }
      }
    }

    // Hotkeys: Ctrl+Alt+Up/Down = speed, Ctrl+Alt+Backspace = reset position offset.
    bool mod = Down(VK_CONTROL) && Down(VK_MENU);
    bool up = mod && Down(VK_UP), dn = mod && Down(VK_DOWN), rs = mod && Down(VK_BACK);
    if (up && !pUp) g_speed = std::fmin(20.f, g_speed + g_step);
    if (dn && !pDown) g_speed = std::fmax(0.25f, g_speed - g_step);
    if (rs && !pReset) { g_offX = 0; g_offY = 0; g_offZ = 0; }
    pUp = up; pDown = dn; pReset = rs;

    // Read stick for the target hand.
    float sx = 0.f, sy = 0.f;
    { std::lock_guard<std::mutex> lk(g_mu);
      for (auto& kv : g_comps) {
        const Comp& c = kv.second;
        if (c.hand != g_targetRole) continue;
        float& dst = c.axis == 0 ? sx : sy;
        if (std::fabs(c.value) > std::fabs(dst)) dst = c.value;
      } }
    if (!g_strafe) sx = 0.f;
    float mag = std::sqrt(sx * sx + sy * sy);
    if (mag <= g_deadzone) continue;
    float scale = std::fmin(1.f, (mag - g_deadzone) / (1.f - g_deadzone));
    sx = sx / mag * scale; sy = sy / mag * scale;

    float fx = g_fx, fz = g_fz;
    float rx = -fz, rz = fx;                 // right = forward rotated 90 degrees
    double vx = (fx * sy + rx * sx) * g_speed;
    double vz = (fz * sy + rz * sx) * g_speed;
    g_offX = g_offX + vx * dt;
    g_offZ = g_offZ + vz * dt;
  }
  timeEndPeriod(1);
}

class Provider : public IServerTrackedDeviceProvider {
 public:
  EVRInitError Init(IVRDriverContext* ctx) override {
    VR_INIT_SERVER_DRIVER_CONTEXT(ctx);

    auto* s = VRSettings();
    float sp = s->GetFloat("driver_glide", "speed");
    g_speed = sp > 0.f ? sp : 2.0f;
    float st = s->GetFloat("driver_glide", "speed_step");
    if (st > 0.f) g_step = st;
    g_deadzone = std::fmin(0.9f, std::fmax(0.f, s->GetFloat("driver_glide", "deadzone")));
    g_strafe = s->GetBool("driver_glide", "strafe");
    g_swallow = s->GetBool("driver_glide", "swallow_stick");
    char hand[16] = {};
    s->GetString("driver_glide", "hand", hand, sizeof(hand));
    g_targetRole = (!std::strcmp(hand, "left")) ? TrackedControllerRole_LeftHand : TrackedControllerRole_RightHand;

    if (MH_Initialize() != MH_OK) { Log("MH_Initialize failed"); return VRInitError_None; }
    // vtable slots: IVRServerDriverHost[1]=TrackedDevicePoseUpdated,
    // IVRDriverInput[2]=CreateScalarComponent, [3]=UpdateScalarComponent.
    void** host = *reinterpret_cast<void***>(VRServerDriverHost());
    void** input = *reinterpret_cast<void***>(VRDriverInput());
    bool ok = MH_CreateHook(host[1], (LPVOID)&Detour_Pose, (LPVOID*)&g_origPose) == MH_OK
           && MH_CreateHook(input[2], (LPVOID)&Detour_CreateScalar, (LPVOID*)&g_origCreate) == MH_OK
           && MH_CreateHook(input[3], (LPVOID)&Detour_UpdateScalar, (LPVOID*)&g_origUpdate) == MH_OK
           && MH_EnableHook(MH_ALL_HOOKS) == MH_OK;
    Log(ok ? "hooks installed" : "hook install FAILED");
    if (ok) { g_run = true; g_thread = std::thread(Worker); }
    return VRInitError_None;
  }
  void Cleanup() override {
    g_run = false;
    if (g_thread.joinable()) g_thread.join();
    MH_DisableHook(MH_ALL_HOOKS);
    Sleep(50);
    MH_Uninitialize();
  }
  const char* const* GetInterfaceVersions() override { return k_InterfaceVersions; }
  void RunFrame() override {}
  bool ShouldBlockStandbyMode() override { return false; }
  void EnterStandby() override {}
  void LeaveStandby() override {}
};

Provider g_provider;

}  // namespace

extern "C" __declspec(dllexport) void* HmdDriverFactory(const char* name, int* rc) {
  if (!std::strcmp(name, IServerTrackedDeviceProvider_Version)) return &g_provider;
  if (rc) *rc = VRInitError_Init_InterfaceNotFound;
  return nullptr;
}
