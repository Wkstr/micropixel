#ifndef MICROPIXEL_RUNTIME_LUA_POCKET_LUA_SESSION_HPP
#define MICROPIXEL_RUNTIME_LUA_POCKET_LUA_SESSION_HPP

#include <array>
#include <atomic>
#include <cstdint>
#include <expected>
#include <memory>

#include "abi/micropixel_abi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"
#include "runtime/app_session.hpp"
#include "runtime/bundle/aot_package.hpp"

struct cc_lua_vm;

namespace micropixel::device {
class DeviceServices;
struct TouchSample;
}  // namespace micropixel::device

namespace micropixel::runtime {

class GuestLogSink;

// Executes a zero-compile Seeed XIAO Pocket Lua (.ccapp / CCLP) package on top of
// MicroPixel's DeviceServices (double-buffered DirectSurface RGB565 + hardware fonts,
// Touch, IMU, ES8311 Audio, NVS KV storage, Battery) without WAMR AOT compilation.
class PocketLuaSession final {
   public:
    PocketLuaSession(const PocketLuaSession&) = delete;
    PocketLuaSession& operator=(const PocketLuaSession&) = delete;
    ~PocketLuaSession();

    [[nodiscard]] static std::expected<std::unique_ptr<PocketLuaSession>, AppSessionFailure> Create(
        device::DeviceServices& devices, AotPackage package, GuestLogSink* log_sink = nullptr);

    [[nodiscard]] std::expected<void, AppSessionFailure> Run();
    [[nodiscard]] bool Suspend(TickType_t timeout);
    [[nodiscard]] bool Resume();
    void RequestStop();
    void ForceStop();
    [[nodiscard]] const char* app_id() const;  // NOLINT(readability-identifier-naming)

   private:
    static constexpr size_t kMaxTimers = 8U;
    static constexpr size_t kMaxPendingResponses = 16U;
    static constexpr uint32_t kSurfaceBuffers = 2U;
    static constexpr size_t kMaxBlobs = 4U;
    static constexpr size_t kMaxBlobBytes = 2U * 1024U * 1024U;

    struct BlobSlot final {
        uint32_t handle{};
        uint32_t size{};
        uint8_t kind{};
        uint16_t first{};
        uint16_t second{};
        uint8_t* data{};
    };

    struct TimerSlot final {
        bool active{};
        uint32_t id{};
        uint32_t period_ms{};
        uint64_t next_ms{};
    };

    struct PendingResponse final {
        uint32_t correlation{};
        uint16_t method{};
        int32_t status{};
        bool telemetry{};
        char capability[64]{};
        uint8_t* data{};
        size_t size{};
    };

    PocketLuaSession(device::DeviceServices& devices, AotPackage package, GuestLogSink* log_sink);

    [[nodiscard]] std::expected<void, AppSessionFailure> InitializeVm();
    [[nodiscard]] std::expected<void, AppSessionFailure> InitializeSurface();
    void UpdateViewportGeometry(bool compat_mode);
    void ToggleDisplayMode();
    void Teardown();
    void RenderCcuiAndPresent(const uint8_t* ccui_bytes, size_t ccui_len);
    void HandleTouchSample(const device::TouchSample& sample);
    void SendInputEvent(uint8_t input_kind, uint8_t code, int16_t x, int16_t y);
    [[nodiscard]] int32_t CallLuaExport(const char* name, const uint8_t* payload, size_t payload_size);
    [[nodiscard]] int32_t HandleHostCall(uint32_t op, const uint8_t* req, size_t req_len, uint8_t* resp,
                                         size_t resp_cap);
    [[nodiscard]] int32_t HandleCapCall(const char* capability, size_t cap_len, uint16_t method,
                                        const uint8_t* body, size_t body_len, uint32_t correlation);
    [[nodiscard]] int32_t HandleCameraCapCall(const char* cap, uint16_t method, const uint8_t* body, size_t body_len,
                                              uint32_t correlation);
    [[nodiscard]] int32_t HandleBlobCapCall(const char* cap, uint16_t method, const uint8_t* body, size_t body_len,
                                            uint32_t correlation);
    [[nodiscard]] BlobSlot* FindBlob(uint32_t handle);
    [[nodiscard]] const BlobSlot* FindBlob(uint32_t handle) const;
    [[nodiscard]] BlobSlot* AllocateBlob(uint8_t kind, uint16_t first, uint16_t second, uint8_t* owned_psram_data,
                                         uint32_t size);
    bool ReleaseBlob(uint32_t handle);
    void ClearBlobs();
    void QueueCapResponse(uint32_t correlation, const char* capability, uint16_t method, int32_t status,
                          const uint8_t* data, size_t size, bool telemetry = false);
    void DrainPendingResponses();
    void EnsureImuStarted();
    void EncodeImuSample(uint8_t out[28]);

    static void* PsramRealloc(void* context, void* ptr, size_t size);
    static uint64_t MonotonicMs(void* context);
    static int32_t HostTrampoline(void* context, uint32_t op, const uint8_t* req, size_t req_len, uint8_t* resp,
                                  size_t resp_cap);
    static bool TouchSinkTrampoline(void* context, const device::TouchSample& sample);
    static void SurfaceReleaseTrampoline(void* context, uint8_t buffer_index, uint64_t timestamp_us);

    device::DeviceServices& devices_;
    AotPackage package_;
    GuestLogSink* log_sink_{};
    cc_lua_vm* vm_{};

    // Display / double-buffered DirectSurface state
    uint32_t phys_width_{800U};
    uint32_t phys_height_{1280U};
    uint32_t logical_width_{480U};
    uint32_t logical_height_{480U};
    uint32_t view_offset_x_{0U};
    uint32_t view_offset_y_{128U};
    uint32_t view_draw_w_{800U};
    uint32_t view_draw_h_{800U};
    uint32_t surface_revision_{1U};
    bool compat_centered_{true};
    bool byte_swapped_{false};
    bool surface_created_{false};
    uint8_t* surface_pixels_[kSurfaceBuffers]{};
    uint8_t* logical_pixels_{};
    uint32_t surface_pitch_{};
    uint32_t frame_count_{};
    std::atomic<uint8_t> free_buffer_mask_{0x03U};
    uint8_t next_buffer_{0U};
    SemaphoreHandle_t surface_free_sem_{};

    // Input & lifecycle sync
    QueueHandle_t touch_queue_{};
    SemaphoreHandle_t state_sem_{};
    SemaphoreHandle_t suspended_ack_sem_{};
    bool touch_bound_{false};
    bool pointer_down_{false};
    uint32_t active_pointer_id_{0U};
    int16_t pointer_start_x_{};
    int16_t pointer_start_y_{};
    int16_t pointer_cur_x_{};
    int16_t pointer_cur_y_{};
    uint32_t touch_log_count_{0U};

    // Timers & capability queue
    TimerSlot timers_[kMaxTimers]{};
    uint32_t next_timer_id_{1U};
    PendingResponse responses_[kMaxPendingResponses]{};
    size_t resp_head_{};
    size_t resp_tail_{};
    size_t resp_count_{};
    bool render_requested_{false};
    bool initialized_{false};
    bool deinitialized_{false};

    // IMU sensor devices (discovered via DeviceCatalog)
    bool imu_probed_{false};
    bool imu_started_{false};
    micropixel_device_id_t accel_dev_{0U};
    micropixel_device_id_t gyro_dev_{0U};
    uint32_t imu_sub_interval_ms_{0U};
    uint64_t imu_next_sample_ms_{0U};

    // Camera & Blob state (session-scoped PSRAM blobs)
    BlobSlot blobs_[kMaxBlobs]{};
    uint32_t next_blob_handle_{1U};
    size_t blob_bytes_used_{0U};
    bool camera_preview_active_{false};
    bool camera_preview_suspended_{false};
    uint32_t camera_capture_seq_{0U};

    // Lifecycle atomics
    std::atomic<bool> stop_requested_{false};
    std::atomic<bool> suspend_requested_{false};
    std::atomic<bool> resumed_flag_{false};
    std::array<char, 256U> error_detail_{};
};

}  // namespace micropixel::runtime

#endif
