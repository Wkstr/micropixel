#include "runtime/lua/pocket_lua_session.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <ctime>

#include "cc_lua/sandbox.h"
#include "device/device_services.hpp"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "lua_sdk.h"
#include "nvs.h"
#include "pocket_asset_path.h"
#include "psa/crypto.h"
#include "runtime/guest_log_sink.hpp"

namespace micropixel::runtime {
namespace {

constexpr const char* kTag = "pocket_lua_session";
constexpr size_t kMaxLuaModules = 128U;
constexpr size_t kMaxLuaPackageBytes = 512U * 1024U;
constexpr size_t kLuaUiMaxBytes = 49152U;
constexpr size_t kLuaIoBytes = kLuaUiMaxBytes + 1U;
constexpr uint32_t kLuaStackDepth = 128U;
constexpr const char* kBootstrapModule = "sdk/codecraft/bootstrap.lua";
constexpr const char* kAgentModule = "lua/__cc_agent.lua";

constexpr uint8_t kCcuiText = 1U;
constexpr uint8_t kCcuiRow = 2U;
constexpr uint8_t kCcuiColumn = 3U;
constexpr uint8_t kCcuiStack = 4U;
constexpr uint8_t kCcuiList = 5U;
constexpr uint8_t kCcuiGauge = 6U;
constexpr uint8_t kCcuiSpace = 7U;
constexpr uint8_t kCcuiCanvas = 8U;

constexpr uint8_t kCanvasLine = 1U;
constexpr uint8_t kCanvasRect = 2U;
constexpr uint8_t kCanvasText = 3U;
constexpr uint8_t kCanvasSprite = 4U;
constexpr uint8_t kCanvasFrame = 5U;

constexpr size_t kCcuiMaxNodes = 256U;
constexpr size_t kCcuiMaxChildren = 64U;
constexpr size_t kCcuiMaxDepth = 16U;

uint16_t ReadU16(const uint8_t* p) { return static_cast<uint16_t>(p[0] | (static_cast<uint16_t>(p[1]) << 8U)); }
int16_t ReadI16(const uint8_t* p) { return static_cast<int16_t>(ReadU16(p)); }
uint32_t ReadU32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8U) |
           (static_cast<uint32_t>(p[2]) << 16U) | (static_cast<uint32_t>(p[3]) << 24U);
}
int32_t ReadI32(const uint8_t* p) { return static_cast<int32_t>(ReadU32(p)); }

void PutU16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>(v & 0xffU);
    p[1] = static_cast<uint8_t>((v >> 8U) & 0xffU);
}
void PutU32(uint8_t* p, uint32_t v) {
    PutU16(p, static_cast<uint16_t>(v & 0xffffU));
    PutU16(p + 2, static_cast<uint16_t>((v >> 16U) & 0xffffU));
}
void PutU64(uint8_t* p, uint64_t v) {
    PutU32(p, static_cast<uint32_t>(v & 0xffffffffULL));
    PutU32(p + 4, static_cast<uint32_t>((v >> 32U) & 0xffffffffULL));
}

bool ValidLuaModulePath(const char* path, size_t len) {
    if (pocket_lua_sdk_reserved_path(path)) return false;
    if (len < 9U || len > 160U) return false;
    if (std::strncmp(path, "lua/", 4U) != 0 && std::strncmp(path, "sdk/", 4U) != 0) return false;
    if (std::strcmp(path + len - 4U, ".lua") != 0) return false;
    for (size_t i = 0; i < len; ++i) {
        const char c = path[i];
        const bool ok = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '_' ||
                        c == '-' || c == '.' || c == '/';
        if (!ok) return false;
    }
    return std::strstr(path, "//") == nullptr && std::strstr(path, "/./") == nullptr &&
           std::strstr(path, "/../") == nullptr;
}

uint16_t EncodeRgb565(uint8_t r, uint8_t g, uint8_t b, bool byte_swapped) {
    const uint16_t v = static_cast<uint16_t>(((r >> 3U) << 11U) | ((g >> 2U) << 5U) | (b >> 3U));
    return byte_swapped ? static_cast<uint16_t>((v << 8U) | (v >> 8U)) : v;
}

uint16_t ConvertRgb565Order(uint16_t rgb565_le, bool byte_swapped) {
    return byte_swapped ? static_cast<uint16_t>((rgb565_le << 8U) | (rgb565_le >> 8U)) : rgb565_le;
}

uint32_t Rgb565ToRgb888(uint16_t v) {
    const uint32_t r = (((v >> 11U) & 0x1fU) * 255U) / 31U;
    const uint32_t g = (((v >> 5U) & 0x3fU) * 255U) / 63U;
    const uint32_t b = ((v & 0x1fU) * 255U) / 31U;
    return (r << 16U) | (g << 8U) | b;
}

micropixel_font_handle_t FontForRequestedPx(uint16_t px) {
    if (px <= 15U) return MICROPIXEL_SYSTEM_FONT_SMALL;
    if (px <= 22U) return MICROPIXEL_SYSTEM_FONT_MEDIUM;
    if (px <= 28U) return MICROPIXEL_SYSTEM_FONT_LARGE;
    return MICROPIXEL_SYSTEM_FONT_TITLE;
}

struct Rgb565Canvas final {
    uint16_t* pixels{};
    uint32_t width{};
    uint32_t height{};
    bool byte_swapped{};

    void Clear(uint16_t color) {
        const size_t total = static_cast<size_t>(width) * height;
        for (size_t i = 0; i < total; ++i) {
            pixels[i] = color;
        }
    }

    void SetPixel(int32_t x, int32_t y, uint16_t color) {
        if (x < 0 || y < 0 || static_cast<uint32_t>(x) >= width || static_cast<uint32_t>(y) >= height) return;
        pixels[static_cast<size_t>(y) * width + static_cast<size_t>(x)] = color;
    }

    void FillRect(int32_t x, int32_t y, int32_t w, int32_t h, uint16_t color) {
        if (w <= 0 || h <= 0) return;
        const int32_t x0 = std::max<int32_t>(0, x);
        const int32_t y0 = std::max<int32_t>(0, y);
        const int32_t x1 = std::min<int32_t>(static_cast<int32_t>(width), x + w);
        const int32_t y1 = std::min<int32_t>(static_cast<int32_t>(height), y + h);
        for (int32_t py = y0; py < y1; ++py) {
            uint16_t* row = pixels + static_cast<size_t>(py) * width;
            for (int32_t px = x0; px < x1; ++px) {
                row[px] = color;
            }
        }
    }

    void StrokeRect(int32_t x, int32_t y, int32_t w, int32_t h, uint16_t color) {
        if (w <= 0 || h <= 0) return;
        FillRect(x, y, w, 1, color);
        FillRect(x, y + h - 1, w, 1, color);
        FillRect(x, y, 1, h, color);
        FillRect(x + w - 1, y, 1, h, color);
    }

    void DrawLine(int32_t x0, int32_t y0, int32_t x1, int32_t y1, uint16_t color) {
        const int32_t dx = std::abs(x1 - x0);
        const int32_t dy = -std::abs(y1 - y0);
        const int32_t sx = x0 < x1 ? 1 : -1;
        const int32_t sy = y0 < y1 ? 1 : -1;
        int32_t err = dx + dy;
        for (;;) {
            SetPixel(x0, y0, color);
            if (x0 == x1 && y0 == y1) break;
            const int32_t e2 = 2 * err;
            if (e2 >= dy) {
                err += dy;
                x0 += sx;
            }
            if (e2 <= dx) {
                err += dx;
                y0 += sy;
            }
        }
    }
};

struct CcuiReader final {
    const uint8_t* data{};
    size_t size{};
    size_t offset{};

    bool Take(size_t n, const uint8_t** out) {
        if (n > size - offset) return false;
        if (out) *out = data + offset;
        offset += n;
        return true;
    }
    bool U8(uint8_t& v) {
        const uint8_t* p = nullptr;
        if (!Take(1, &p)) return false;
        v = *p;
        return true;
    }
    bool U16(uint16_t& v) {
        const uint8_t* p = nullptr;
        if (!Take(2, &p)) return false;
        v = ReadU16(p);
        return true;
    }
    bool I16(int16_t& v) {
        const uint8_t* p = nullptr;
        if (!Take(2, &p)) return false;
        v = ReadI16(p);
        return true;
    }
    bool I32(int32_t& v) {
        const uint8_t* p = nullptr;
        if (!Take(4, &p)) return false;
        v = ReadI32(p);
        return true;
    }
};

struct CcuiNode final {
    uint8_t kind{};
    uint8_t flags{};
    uint16_t size_value{};
    uint16_t child_count{};
    uint16_t children[kCcuiMaxChildren]{};
    // Text
    uint16_t font_size{16U};
    uint8_t text_align{};
    const uint8_t* text{};
    uint16_t text_len{};
    // Container
    uint16_t gap{};
    uint16_t padding{};
    uint8_t main_align{};
    uint8_t cross_align{3U};
    // Gauge
    int32_t gauge_val{};
    int32_t gauge_min{};
    int32_t gauge_max{100};
    const uint8_t* gauge_label{};
    uint16_t gauge_label_len{};
    // Canvas
    uint16_t canvas_w{};
    uint16_t canvas_h{};
    uint16_t cmd_count{};
    const uint8_t* cmd_bytes{};
    size_t cmd_bytes_len{};
    // Layout
    int32_t rx{};
    int32_t ry{};
    int32_t rw{};
    int32_t rh{};
};

struct CcuiTree final {
    CcuiNode nodes[kCcuiMaxNodes]{};
    uint16_t count{};
};

uint16_t ParseCcuiNode(CcuiTree& tree, CcuiReader& r, size_t depth) {
    if (depth > kCcuiMaxDepth || tree.count >= kCcuiMaxNodes) return UINT16_MAX;
    uint8_t kind = 0, flags = 0;
    uint16_t payload_size = 0, child_count = 0, size_value = 0;
    if (!r.U8(kind) || !r.U8(flags) || !r.U16(payload_size) || !r.U16(child_count) || !r.U16(size_value) ||
        child_count > kCcuiMaxChildren) {
        return UINT16_MAX;
    }
    const uint8_t* payload = nullptr;
    if (!r.Take(payload_size, &payload)) return UINT16_MAX;

    const uint16_t idx = tree.count++;
    CcuiNode& n = tree.nodes[idx];
    n = CcuiNode{};
    n.kind = kind;
    n.flags = flags;
    n.size_value = size_value;
    n.child_count = child_count;
    n.cross_align = 3U;

    CcuiReader pr{payload, payload_size, 0U};
    if (kind == kCcuiText) {
        uint8_t bold = 0, ov = 0, res = 0;
        uint16_t max_lines = 0;
        if (!pr.U16(n.font_size) || !pr.U8(bold) || !pr.U8(n.text_align) || !pr.U16(max_lines) || !pr.U8(ov) ||
            !pr.U8(res) || !pr.U16(n.text_len) || !pr.Take(n.text_len, &n.text)) {
            return UINT16_MAX;
        }
    } else if (kind == kCcuiRow || kind == kCcuiColumn || kind == kCcuiList) {
        if (!pr.U16(n.gap) || !pr.U16(n.padding) || !pr.U8(n.main_align) || !pr.U8(n.cross_align)) {
            return UINT16_MAX;
        }
    } else if (kind == kCcuiStack) {
        if (!pr.U16(n.padding) || !pr.U8(n.main_align) || !pr.U8(n.cross_align)) {
            return UINT16_MAX;
        }
    } else if (kind == kCcuiGauge) {
        if (!pr.I32(n.gauge_val) || !pr.I32(n.gauge_min) || !pr.I32(n.gauge_max) || !pr.U16(n.gauge_label_len) ||
            !pr.Take(n.gauge_label_len, &n.gauge_label)) {
            return UINT16_MAX;
        }
    } else if (kind == kCcuiCanvas) {
        if (!pr.U16(n.canvas_w) || !pr.U16(n.canvas_h) || !pr.U16(n.cmd_count)) {
            return UINT16_MAX;
        }
        n.cmd_bytes = pr.data + pr.offset;
        n.cmd_bytes_len = pr.size - pr.offset;
    }

    for (uint16_t i = 0; i < child_count; ++i) {
        const uint16_t cidx = ParseCcuiNode(tree, r, depth + 1U);
        if (cidx == UINT16_MAX) return UINT16_MAX;
        n.children[i] = cidx;
    }
    return idx;
}

struct Measured final {
    int32_t w{};
    int32_t h{};
};

Measured MeasureCcuiText(device::GraphicsService& gfx, const uint8_t* text, uint16_t len, uint16_t font_size) {
    if (!text || len == 0U) return {0, static_cast<int32_t>(font_size ? font_size : 16U)};
    const auto font = FontForRequestedPx(font_size);
    if (auto m = gfx.MeasureText(font, reinterpret_cast<const char*>(text), len); m && m->width > 0U && m->height > 0U) {
        return {static_cast<int32_t>(m->width), static_cast<int32_t>(m->height)};
    }
    return {static_cast<int32_t>(len * 9U), static_cast<int32_t>(font_size ? font_size : 18U)};
}

Measured MeasureCcuiNode(const CcuiTree& tree, uint16_t idx, int32_t avail_w, int32_t avail_h,
                         device::GraphicsService& gfx, size_t depth) {
    if (idx >= tree.count || depth > kCcuiMaxDepth || avail_w <= 0 || avail_h <= 0) return {0, 0};
    const CcuiNode& n = tree.nodes[idx];
    if (n.kind == kCcuiText) {
        auto m = MeasureCcuiText(gfx, n.text, n.text_len, n.font_size);
        return {std::min(m.w, avail_w), std::min(m.h, avail_h)};
    }
    if (n.kind == kCcuiSpace) {
        const int32_t v = n.flags == 1U ? static_cast<int32_t>(n.size_value) : 0;
        return {v, v};
    }
    if (n.kind == kCcuiGauge) {
        return {avail_w, std::min<int32_t>(56, avail_h)};
    }
    if (n.kind == kCcuiCanvas) {
        return {std::min<int32_t>(n.canvas_w ? n.canvas_w : avail_w, avail_w),
                std::min<int32_t>(n.canvas_h ? n.canvas_h : avail_h, avail_h)};
    }
    const int32_t pad = static_cast<int32_t>(n.padding);
    const int32_t gap = static_cast<int32_t>(n.gap);
    const int32_t iw = std::max<int32_t>(0, avail_w - pad * 2);
    const int32_t ih = std::max<int32_t>(0, avail_h - pad * 2);
    if (n.kind == kCcuiStack) {
        int32_t mw = 0, mh = 0;
        for (uint16_t i = 0; i < n.child_count; ++i) {
            auto cm = MeasureCcuiNode(tree, n.children[i], iw, ih, gfx, depth + 1U);
            mw = std::max(mw, cm.w);
            mh = std::max(mh, cm.h);
        }
        return {std::min(avail_w, mw + pad * 2), std::min(avail_h, mh + pad * 2)};
    }
    const bool is_row = n.kind == kCcuiRow;
    int32_t sum_main = 0, max_cross = 0;
    for (uint16_t i = 0; i < n.child_count; ++i) {
        const CcuiNode& c = tree.nodes[n.children[i]];
        auto cm = MeasureCcuiNode(tree, n.children[i], iw, ih, gfx, depth + 1U);
        if (is_row) {
            sum_main += (c.flags == 1U) ? static_cast<int32_t>(c.size_value) : cm.w;
            max_cross = std::max(max_cross, cm.h);
        } else {
            sum_main += (c.flags == 1U) ? static_cast<int32_t>(c.size_value) : cm.h;
            max_cross = std::max(max_cross, cm.w);
        }
    }
    const int32_t gaps = n.child_count > 1U ? static_cast<int32_t>(n.child_count - 1U) * gap : 0;
    if (is_row) {
        return {std::min(avail_w, sum_main + gaps + pad * 2), std::min(avail_h, max_cross + pad * 2)};
    }
    return {std::min(avail_w, max_cross + pad * 2), std::min(avail_h, sum_main + gaps + pad * 2)};
}

void LayoutCcuiNode(CcuiTree& tree, uint16_t idx, int32_t x, int32_t y, int32_t w, int32_t h,
                    device::GraphicsService& gfx, size_t depth) {
    if (idx >= tree.count || depth > kCcuiMaxDepth) return;
    CcuiNode& n = tree.nodes[idx];
    n.rx = x;
    n.ry = y;
    n.rw = std::max<int32_t>(0, w);
    n.rh = std::max<int32_t>(0, h);

    if (n.kind == kCcuiStack) {
        const int32_t pad = static_cast<int32_t>(n.padding);
        for (uint16_t i = 0; i < n.child_count; ++i) {
            LayoutCcuiNode(tree, n.children[i], x + pad, y + pad, std::max<int32_t>(0, w - pad * 2),
                           std::max<int32_t>(0, h - pad * 2), gfx, depth + 1U);
        }
        return;
    }
    if (n.kind != kCcuiRow && n.kind != kCcuiColumn && n.kind != kCcuiList) return;

    const bool is_row = n.kind == kCcuiRow;
    const int32_t pad = static_cast<int32_t>(n.padding);
    const int32_t gap = static_cast<int32_t>(n.gap);
    const int32_t ix = x + pad;
    const int32_t iy = y + pad;
    const int32_t iw = std::max<int32_t>(0, w - pad * 2);
    const int32_t ih = std::max<int32_t>(0, h - pad * 2);
    const int32_t total_main = is_row ? iw : ih;
    const int32_t total_cross = is_row ? ih : iw;
    const int32_t gaps = n.child_count > 1U ? static_cast<int32_t>(n.child_count - 1U) * gap : 0;

    int32_t mains[kCcuiMaxChildren]{};
    Measured measured[kCcuiMaxChildren]{};
    int32_t fixed_sum = 0;
    int32_t weight_sum = 0;

    for (uint16_t i = 0; i < n.child_count; ++i) {
        const CcuiNode& c = tree.nodes[n.children[i]];
        measured[i] = MeasureCcuiNode(tree, n.children[i], iw, ih, gfx, depth + 1U);
        const bool container_fill = c.flags == 2U && (c.kind == kCcuiCanvas || c.kind == kCcuiColumn ||
                                                      c.kind == kCcuiRow || c.kind == kCcuiStack || c.kind == kCcuiList);
        if (c.flags == 1U) {
            mains[i] = static_cast<int32_t>(c.size_value);
            fixed_sum += mains[i];
        } else if (c.flags == 3U) {
            weight_sum += std::max<int32_t>(1, static_cast<int32_t>(c.size_value));
        } else if (container_fill) {
            weight_sum += 1;
        } else {
            mains[i] = is_row ? measured[i].w : measured[i].h;
            fixed_sum += mains[i];
        }
    }

    const int32_t remain = std::max<int32_t>(0, total_main - fixed_sum - gaps);
    if (weight_sum > 0) {
        for (uint16_t i = 0; i < n.child_count; ++i) {
            const CcuiNode& c = tree.nodes[n.children[i]];
            const bool container_fill = c.flags == 2U &&
                                        (c.kind == kCcuiCanvas || c.kind == kCcuiColumn || c.kind == kCcuiRow ||
                                         c.kind == kCcuiStack || c.kind == kCcuiList);
            if (c.flags == 3U) {
                mains[i] = (remain * std::max<int32_t>(1, static_cast<int32_t>(c.size_value))) / weight_sum;
            } else if (container_fill) {
                mains[i] = remain / weight_sum;
            }
        }
    }

    int32_t cursor = is_row ? ix : iy;
    for (uint16_t i = 0; i < n.child_count; ++i) {
        const CcuiNode& c = tree.nodes[n.children[i]];
        const int32_t cw = is_row ? mains[i] : ((c.flags == 2U || n.cross_align == 3U) ? total_cross : std::min(measured[i].w, total_cross));
        const int32_t ch = is_row ? ((c.flags == 2U || n.cross_align == 3U) ? total_cross : std::min(measured[i].h, total_cross)) : mains[i];
        int32_t cx = is_row ? cursor : ix;
        int32_t cy = is_row ? iy : cursor;
        if (!is_row && cw < total_cross) {
            if (n.cross_align == 1U) cx = ix + (total_cross - cw) / 2;
            else if (n.cross_align == 2U) cx = ix + (total_cross - cw);
        } else if (is_row && ch < total_cross) {
            if (n.cross_align == 1U) cy = iy + (total_cross - ch) / 2;
            else if (n.cross_align == 2U) cy = iy + (total_cross - ch);
        }
        LayoutCcuiNode(tree, n.children[i], cx, cy, cw, ch, gfx, depth + 1U);
        cursor += mains[i] + gap;
    }
}

void PaintCcuiNode(const CcuiTree& tree, uint16_t idx, Rgb565Canvas& canvas, device::GraphicsService& gfx,
                   size_t depth) {
    if (idx >= tree.count || depth > kCcuiMaxDepth) return;
    const CcuiNode& n = tree.nodes[idx];
    const device::TextTarget target{
        .pixels = reinterpret_cast<uint8_t*>(canvas.pixels),
        .width = canvas.width,
        .height = canvas.height,
        .pitch = canvas.width * 2U,
        .byte_swapped = canvas.byte_swapped,
    };

    if (n.kind == kCcuiText && n.text && n.text_len > 0U) {
        const auto font = FontForRequestedPx(n.font_size);
        const auto m = MeasureCcuiText(gfx, n.text, n.text_len, n.font_size);
        int32_t tx = n.rx;
        if (n.text_align == 1U && n.rw > m.w) tx = n.rx + (n.rw - m.w) / 2;
        else if (n.text_align == 2U && n.rw > m.w) tx = n.rx + (n.rw - m.w);
        (void)gfx.DrawText(target, tx, n.ry, 0xf2f6faU, font, reinterpret_cast<const char*>(n.text), n.text_len);
        return;
    }
    if (n.kind == kCcuiGauge) {
        const float ratio = n.gauge_max > n.gauge_min
                                ? std::clamp(static_cast<float>(n.gauge_val - n.gauge_min) /
                                                 static_cast<float>(n.gauge_max - n.gauge_min),
                                             0.0f, 1.0f)
                                : 0.0f;
        const int32_t bar_h = 18;
        const int32_t bar_y = n.ry + 4;
        canvas.FillRect(n.rx, bar_y, n.rw, bar_h, EncodeRgb565(38, 46, 56, canvas.byte_swapped));
        canvas.FillRect(n.rx + 2, bar_y + 2, static_cast<int32_t>((n.rw - 4) * ratio), bar_h - 4,
                        EncodeRgb565(46, 204, 152, canvas.byte_swapped));
        if (n.gauge_label && n.gauge_label_len > 0U) {
            const auto m = MeasureCcuiText(gfx, n.gauge_label, n.gauge_label_len, 14U);
            const int32_t tx = n.rw > m.w ? n.rx + (n.rw - m.w) / 2 : n.rx;
            (void)gfx.DrawText(target, tx, bar_y + bar_h + 6, 0xb2beccU, MICROPIXEL_SYSTEM_FONT_SMALL,
                               reinterpret_cast<const char*>(n.gauge_label), n.gauge_label_len);
        }
        return;
    }
    if (n.kind == kCcuiCanvas && n.cmd_bytes) {
        CcuiReader cr{n.cmd_bytes, n.cmd_bytes_len, 0U};
        for (uint16_t i = 0; i < n.cmd_count; ++i) {
            uint8_t ckind = 0, cflags = 0;
            uint16_t clen = 0;
            const uint8_t* cdata = nullptr;
            if (!cr.U8(ckind) || !cr.U8(cflags) || !cr.U16(clen) || !cr.Take(clen, &cdata)) break;
            CcuiReader sub{cdata, clen, 0U};
            const bool has_color = (cflags & 0x02U) != 0U;
            const bool has_key = (cflags & 0x04U) != 0U;
            if (ckind == kCanvasLine) {
                int16_t x1 = 0, y1 = 0, x2 = 0, y2 = 0;
                uint16_t c565 = 0xffffU;
                if (sub.I16(x1) && sub.I16(y1) && sub.I16(x2) && sub.I16(y2)) {
                    if (has_color) (void)sub.U16(c565);
                    canvas.DrawLine(n.rx + x1, n.ry + y1, n.rx + x2, n.ry + y2,
                                    ConvertRgb565Order(c565, canvas.byte_swapped));
                }
            } else if (ckind == kCanvasRect) {
                int16_t x = 0, y = 0;
                uint16_t w = 0, h = 0, c565 = 0xffffU;
                if (sub.I16(x) && sub.I16(y) && sub.U16(w) && sub.U16(h)) {
                    if (has_color) (void)sub.U16(c565);
                    const uint16_t col = ConvertRgb565Order(c565, canvas.byte_swapped);
                    if ((cflags & 0x01U) != 0U) canvas.FillRect(n.rx + x, n.ry + y, w, h, col);
                    else canvas.StrokeRect(n.rx + x, n.ry + y, w, h, col);
                }
            } else if (ckind == kCanvasText) {
                int16_t x = 0, y = 0;
                uint16_t fsz = 16U, tlen = 0, c565 = 0xffffU;
                const uint8_t* tptr = nullptr;
                if (sub.I16(x) && sub.I16(y) && sub.U16(fsz) && sub.U16(tlen) && sub.Take(tlen, &tptr)) {
                    if (has_color) (void)sub.U16(c565);
                    (void)gfx.DrawText(target, n.rx + x, n.ry + y, Rgb565ToRgb888(c565), FontForRequestedPx(fsz),
                                       reinterpret_cast<const char*>(tptr), tlen);
                }
            } else if (ckind == kCanvasSprite) {
                int16_t x = 0, y = 0;
                uint16_t w = 0, h = 0, key = 0;
                const uint8_t* pix = nullptr;
                if (sub.I16(x) && sub.I16(y) && sub.U16(w) && sub.U16(h) && (!has_key || sub.U16(key)) &&
                    sub.Take(static_cast<size_t>(w) * h * 2U, &pix)) {
                    for (uint16_t py = 0; py < h; ++py) {
                        for (uint16_t px = 0; px < w; ++px) {
                            const uint16_t p = ReadU16(pix + (static_cast<size_t>(py) * w + px) * 2U);
                            if (has_key && p == key) continue;
                            canvas.SetPixel(n.rx + x + px, n.ry + y + py, ConvertRgb565Order(p, canvas.byte_swapped));
                        }
                    }
                }
            } else if (ckind == kCanvasFrame) {
                // External blob frames reserved for future JPEG/PNG blob decode hook
            }
        }
        return;
    }

    for (uint16_t i = 0; i < n.child_count; ++i) {
        PaintCcuiNode(tree, n.children[i], canvas, gfx, depth + 1U);
    }
}

bool IsD1001SupportedCapability(std::string_view cap) {
    return cap == "display.surface@1" || cap == "network.status@1" || cap == "environment@2" ||
           cap == "power.status@1" || cap == "clock@1" || cap == "storage.kv@1" || cap == "imu.sample@1" ||
           cap == "audio.playback@1" || cap == "rtc.time@1" || cap == "device.status@1" ||
           cap == "input.gestures@1" || cap == "device.capabilities@1";
}

void BuildCcevHeader(uint8_t* out, uint16_t kind, uint32_t correlation, uint32_t payload_len) {
    std::memcpy(out, "CCEV", 4U);
    PutU16(out + 4, 1U);
    PutU16(out + 6, kind);
    PutU32(out + 8, correlation);
    PutU32(out + 12, payload_len);
}

void BuildSurfaceSnapshot(uint8_t out[10], uint16_t width, uint16_t height, uint32_t rev) {
    PutU32(out, rev);
    PutU16(out + 4, width);
    PutU16(out + 6, height);
    out[8] = 1U;
    out[9] = 1U;
}

}  // namespace

PocketLuaSession::PocketLuaSession(device::DeviceServices& devices, AotPackage package, GuestLogSink* log_sink)
    : devices_(devices), package_(std::move(package)), log_sink_(log_sink) {}

PocketLuaSession::~PocketLuaSession() { Teardown(); }

const char* PocketLuaSession::app_id() const { return reinterpret_cast<const char*>(package_.raw().app_id); }

void* PocketLuaSession::PsramRealloc(void* context, void* ptr, size_t size) {
    (void)context;
    if (size == 0U) {
        heap_caps_free(ptr);
        return nullptr;
    }
    return heap_caps_realloc(ptr, size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
}

uint64_t PocketLuaSession::MonotonicMs(void* context) {
    (void)context;
    return static_cast<uint64_t>(esp_timer_get_time() / 1000LL);
}

int32_t PocketLuaSession::HostTrampoline(void* context, uint32_t op, const uint8_t* req, size_t req_len,
                                         uint8_t* resp, size_t resp_cap) {
    auto* self = static_cast<PocketLuaSession*>(context);
    return self ? self->HandleHostCall(op, req, req_len, resp, resp_cap) : -7;
}

bool PocketLuaSession::TouchSinkTrampoline(void* context, const device::TouchSample& sample) {
    auto* self = static_cast<PocketLuaSession*>(context);
    if (!self || !self->touch_queue_) return false;
    return xQueueSend(self->touch_queue_, &sample, 0) == pdTRUE;
}

void PocketLuaSession::SurfaceReleaseTrampoline(void* context, uint8_t buffer_index, uint64_t timestamp_us) {
    (void)buffer_index;
    (void)timestamp_us;
    auto* self = static_cast<PocketLuaSession*>(context);
    if (self && self->surface_free_sem_) {
        (void)xSemaphoreGive(self->surface_free_sem_);
    }
}

std::expected<std::unique_ptr<PocketLuaSession>, AppSessionFailure> PocketLuaSession::Create(
    device::DeviceServices& devices, AotPackage package, GuestLogSink* log_sink) {
    std::unique_ptr<PocketLuaSession> session(new (std::nothrow) PocketLuaSession(devices, std::move(package), log_sink));
    if (!session) {
        AppSessionFailure f{};
        f.code = AppSessionError::kGuestInstantiation;
        std::snprintf(f.detail.data(), f.detail.size(), "out of memory allocating PocketLuaSession");
        return std::unexpected(f);
    }
    session->touch_queue_ = xQueueCreate(32, sizeof(device::TouchSample));
    session->surface_free_sem_ = xSemaphoreCreateBinary();
    session->state_sem_ = xSemaphoreCreateBinary();
    session->suspended_ack_sem_ = xSemaphoreCreateBinary();
    if (!session->touch_queue_ || !session->surface_free_sem_ || !session->state_sem_ ||
        !session->suspended_ack_sem_) {
        AppSessionFailure f{};
        f.code = AppSessionError::kRuntimeSynchronization;
        std::snprintf(f.detail.data(), f.detail.size(), "failed to allocate PocketLuaSession RTOS sync objects");
        return std::unexpected(f);
    }
    (void)xSemaphoreGive(session->surface_free_sem_);

    if (auto res = session->InitializeVm(); !res) return std::unexpected(res.error());
    if (auto res = session->InitializeSurface(); !res) return std::unexpected(res.error());
    return session;
}

std::expected<void, AppSessionFailure> PocketLuaSession::InitializeVm() {
    auto fail = [this](AppSessionError code, const char* msg) -> std::expected<void, AppSessionFailure> {
        AppSessionFailure f{};
        f.code = code;
        std::snprintf(f.app_id.data(), f.app_id.size(), "%s", app_id());
        std::snprintf(f.detail.data(), f.detail.size(), "%s", msg ? msg : "Pocket Lua error");
        return std::unexpected(f);
    };

    const uint8_t* bytes = package_.raw().payload;
    const size_t size = package_.raw().payload_size;
    if (!bytes || size < 16U || std::memcmp(bytes, "CCLP", 4U) != 0) {
        return fail(AppSessionError::kModuleLoad, "invalid CCLP header");
    }
    const uint16_t version = ReadU16(bytes + 4);
    const size_t count = ReadU16(bytes + 6);
    const size_t index_bytes = ReadU32(bytes + 8);
    const size_t total = ReadU32(bytes + 12);
    const size_t builtin_count = pocket_lua_sdk_module_count();
    if ((version != 1U && version != 2U) || !count || count + builtin_count > kMaxLuaModules || total != size ||
        index_bytes > size - 16U || 16U + index_bytes > size || size > kMaxLuaPackageBytes) {
        return fail(AppSessionError::kModuleLoad, "invalid CCLP index geometry");
    }

    auto* modules = static_cast<cc_lua_module*>(
        heap_caps_calloc(count + builtin_count, sizeof(cc_lua_module), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    auto* paths = static_cast<char (*)[161]>(heap_caps_calloc(count, 161U, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!modules || !paths) {
        heap_caps_free(modules);
        heap_caps_free(paths);
        return fail(AppSessionError::kGuestInstantiation, "PSRAM allocation failed for Lua modules");
    }

    size_t module_count = 0U;
    size_t cursor = 16U;
    size_t source_cursor = 16U + index_bytes;
    bool have_main = false, have_bootstrap = false, have_agent = false;
    const char* err_msg = nullptr;

    for (size_t i = 0; i < count; ++i) {
        if (cursor + 44U > 16U + index_bytes) {
            err_msg = "truncated CCLP record";
            break;
        }
        const uint8_t* record = bytes + cursor;
        const size_t path_size = ReadU16(record);
        if (ReadU16(record + 2) != 0U || !path_size || path_size > 160U ||
            cursor + 44U + path_size > 16U + index_bytes) {
            err_msg = "invalid CCLP path record";
            break;
        }
        std::memcpy(paths[i], record + 44U, path_size);
        paths[i][path_size] = '\0';
        const bool is_asset = (version == 2U) && pocket_asset_path_valid(paths[i]);
        if (std::strlen(paths[i]) != path_size || (!is_asset && !ValidLuaModulePath(paths[i], path_size))) {
            err_msg = "invalid Lua module path";
            break;
        }
        if (i > 0U && std::strcmp(paths[i - 1U], paths[i]) >= 0) {
            err_msg = "CCLP module paths not strictly sorted";
            break;
        }
        const uint32_t offset = ReadU32(record + 4);
        const uint32_t length = ReadU32(record + 8);
        if (!length || offset != source_cursor || length > size - source_cursor) {
            err_msg = "CCLP module extent not contiguous";
            break;
        }
        uint8_t digest[32]{};
        size_t digest_len = 0;
        if (psa_hash_compute(PSA_ALG_SHA_256, bytes + offset, length, digest, sizeof(digest), &digest_len) !=
                PSA_SUCCESS ||
            digest_len != 32U || std::memcmp(digest, record + 12U, 32U) != 0) {
            err_msg = "CCLP module SHA-256 mismatch";
            break;
        }
        if (std::strcmp(paths[i], "lua/main.lua") == 0) have_main = true;
        if (std::strcmp(paths[i], kBootstrapModule) == 0) have_bootstrap = true;
        if (std::strcmp(paths[i], kAgentModule) == 0) have_agent = true;
        if (!is_asset) {
            modules[module_count].name = paths[i];
            modules[module_count].source = bytes + offset;
            modules[module_count].size = length;
            ++module_count;
        }
        source_cursor += length;
        cursor += 44U + path_size;
    }

    if (!err_msg && (cursor != 16U + index_bytes || source_cursor != size || !have_main || !have_bootstrap || !have_agent)) {
        err_msg = "CCLP package incomplete";
    }
    if (err_msg) {
        heap_caps_free(modules);
        heap_caps_free(paths);
        return fail(AppSessionError::kModuleLoad, err_msg);
    }

    const cc_lua_module* builtin = pocket_lua_sdk_modules();
    for (size_t i = 0; i < builtin_count; ++i) {
        modules[module_count + i] = builtin[i];
    }

    cc_lua_config cfg = cc_lua_default_config();
    cfg.heap_limit_bytes = 2U * 1024U * 1024U;
    cfg.module_bytes = kMaxLuaPackageBytes;
    cfg.module_count = kMaxLuaModules;
    cfg.io_bytes = kLuaIoBytes;
    cfg.instruction_budget = 5000000U;
    cfg.timeout_ms = 1500U;
    cfg.host_call_budget = 512U;
    cfg.stack_depth = kLuaStackDepth;
    cfg.reallocate = PsramRealloc;
    cfg.monotonic_ms = MonotonicMs;
    cfg.host = HostTrampoline;
    cfg.context = this;

    cc_lua_status status = CC_LUA_INVALID;
    vm_ = cc_lua_create(&cfg, modules, module_count + builtin_count, &status);
    heap_caps_free(modules);
    heap_caps_free(paths);
    if (!vm_) {
        return fail(AppSessionError::kGuestInstantiation, "cc_lua_create failed");
    }
    status = cc_lua_load(vm_, kBootstrapModule);
    if (status != CC_LUA_OK) {
        const char* lua_err = cc_lua_error(vm_);
        return fail(AppSessionError::kMissingEntry, lua_err && lua_err[0] ? lua_err : "bootstrap load failed");
    }
    ESP_LOGI(kTag, "Pocket Lua VM loaded: app=%s modules=%u", app_id(),
             static_cast<unsigned>(module_count + builtin_count));
    return {};
}

std::expected<void, AppSessionFailure> PocketLuaSession::InitializeSurface() {
    auto info = devices_.graphics().GetInfo();
    if (!info) {
        AppSessionFailure f{};
        f.code = AppSessionError::kGuestServices;
        std::snprintf(f.detail.data(), f.detail.size(), "graphics unavailable");
        return std::unexpected(f);
    }
    phys_width_ = info->width;
    phys_height_ = info->height;

    const uint32_t surface_flag = package_.raw().aot_flags & MICROPIXEL_BUNDLE_LUA_SURFACE_MASK;
    const bool native_full =
        surface_flag == MICROPIXEL_BUNDLE_LUA_SURFACE_PORTRAIT || (phys_width_ == 480U && phys_height_ == 480U);
    if (native_full) {
        compat_centered_ = false;
        logical_width_ = phys_width_;
        logical_height_ = phys_height_;
        view_offset_x_ = 0U;
        view_offset_y_ = 0U;
        view_draw_w_ = phys_width_;
        view_draw_h_ = phys_height_;
    } else {
        compat_centered_ = true;
        logical_width_ = 480U;
        logical_height_ = 480U;
        const uint32_t side = std::min(phys_width_, phys_height_);
        view_draw_w_ = side;
        view_draw_h_ = side;
        view_offset_x_ = (phys_width_ - side) / 2U;
        view_offset_y_ = (phys_height_ - side) / 2U;
    }

    surface_pitch_ = phys_width_ * 2U;
    const size_t bytes = static_cast<size_t>(surface_pitch_) * phys_height_;
    surface_pixels_ = static_cast<uint8_t*>(
        heap_caps_aligned_alloc(MICROPIXEL_SURFACE_BUFFER_ALIGNMENT, bytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!surface_pixels_) {
        AppSessionFailure f{};
        f.code = AppSessionError::kGuestServices;
        std::snprintf(f.detail.data(), f.detail.size(), "out of PSRAM for DirectSurface buffer");
        return std::unexpected(f);
    }
    std::memset(surface_pixels_, 0, bytes);

    if (compat_centered_) {
        const size_t lbytes = static_cast<size_t>(logical_width_) * logical_height_ * 2U;
        logical_pixels_ = static_cast<uint8_t*>(
            heap_caps_aligned_alloc(MICROPIXEL_SURFACE_BUFFER_ALIGNMENT, lbytes, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (!logical_pixels_) {
            AppSessionFailure f{};
            f.code = AppSessionError::kGuestServices;
            std::snprintf(f.detail.data(), f.detail.size(), "out of PSRAM for logical 480x480 buffer");
            return std::unexpected(f);
        }
        std::memset(logical_pixels_, 0, lbytes);
    }

    const device::DirectSurfaceConfig cfg{
        .width = phys_width_,
        .height = phys_height_,
        .pixel_format = MICROPIXEL_PIXEL_FORMAT_RGB565,
        .buffer_count = 1U,
        .flags = 0U,
    };
    const device::DirectSurfaceReleaseSink sink{
        .context = this,
        .release = SurfaceReleaseTrampoline,
    };
    auto ds_info = devices_.graphics().CreateDirectSurface(cfg, sink);
    if (!ds_info) {
        AppSessionFailure f{};
        f.code = AppSessionError::kGuestServices;
        std::snprintf(f.detail.data(), f.detail.size(), "CreateDirectSurface failed (%ld)",
                      static_cast<long>(ds_info.error().status));
        return std::unexpected(f);
    }
    byte_swapped_ = (ds_info->native_flags & MICROPIXEL_SURFACE_NATIVE_RGB565_BYTE_SWAPPED) != 0U;
    surface_created_ = true;
    return {};
}

void PocketLuaSession::Teardown() {
    if (touch_bound_) {
        devices_.input().UnbindTouchSink(this);
        touch_bound_ = false;
    }
    if (imu_started_) {
        if (accel_dev_ != 0U) devices_.sensors().Stop(accel_dev_);
        if (gyro_dev_ != 0U) devices_.sensors().Stop(gyro_dev_);
        imu_started_ = false;
    }
    if (vm_ && initialized_ && !deinitialized_) {
        deinitialized_ = true;
        (void)CallLuaExport("cc_app_deinit", nullptr, 0U);
    }
    if (vm_) {
        cc_lua_destroy(vm_);
        vm_ = nullptr;
    }
    if (surface_created_) {
        (void)devices_.graphics().DestroyDirectSurface();
        surface_created_ = false;
    }
    devices_.graphics().ReleaseGuestResources();
    for (auto& r : responses_) {
        heap_caps_free(r.data);
        r.data = nullptr;
    }
    resp_count_ = resp_head_ = resp_tail_ = 0U;
    heap_caps_free(logical_pixels_);
    logical_pixels_ = nullptr;
    heap_caps_free(surface_pixels_);
    surface_pixels_ = nullptr;
    if (touch_queue_) {
        vQueueDelete(touch_queue_);
        touch_queue_ = nullptr;
    }
    if (surface_free_sem_) {
        vSemaphoreDelete(surface_free_sem_);
        surface_free_sem_ = nullptr;
    }
    if (state_sem_) {
        vSemaphoreDelete(state_sem_);
        state_sem_ = nullptr;
    }
    if (suspended_ack_sem_) {
        vSemaphoreDelete(suspended_ack_sem_);
        suspended_ack_sem_ = nullptr;
    }
}

int32_t PocketLuaSession::CallLuaExport(const char* name, const uint8_t* payload, size_t payload_size) {
    if (!vm_ || !name) return -1;
    size_t out_len = 0U;
    const cc_lua_status st = cc_lua_call(vm_, name, payload, payload_size, nullptr, 0U, &out_len);
    if (st != CC_LUA_OK) {
        const char* err = cc_lua_error(vm_);
        std::snprintf(error_detail_.data(), error_detail_.size(), "%s: %s", name, err ? err : "lua error");
        ESP_LOGE(kTag, "%s", error_detail_.data());
        return static_cast<int32_t>(st);
    }
    return 0;
}

void PocketLuaSession::RenderCcuiAndPresent(const uint8_t* ccui_bytes, size_t ccui_len) {
    if (!surface_created_ || !surface_pixels_ || !ccui_bytes || ccui_len < 8U ||
        std::memcmp(ccui_bytes, "CCUI", 4U) != 0) {
        return;
    }
    auto* tree = static_cast<CcuiTree*>(heap_caps_calloc(1U, sizeof(CcuiTree), MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
    if (!tree) return;

    CcuiReader r{ccui_bytes, ccui_len, 8U};
    const uint16_t root_idx = ParseCcuiNode(*tree, r, 0U);
    if (root_idx == UINT16_MAX) {
        heap_caps_free(tree);
        return;
    }
    LayoutCcuiNode(*tree, root_idx, 0, 0, static_cast<int32_t>(logical_width_), static_cast<int32_t>(logical_height_),
                   devices_.graphics(), 0U);

    // Wait for previous DirectSurface presentation to finish reading surface_pixels_
    (void)xSemaphoreTake(surface_free_sem_, pdMS_TO_TICKS(100));

    if (!compat_centered_) {
        Rgb565Canvas canvas{reinterpret_cast<uint16_t*>(surface_pixels_), phys_width_, phys_height_, byte_swapped_};
        canvas.Clear(EncodeRgb565(13, 17, 23, byte_swapped_));
        PaintCcuiNode(*tree, root_idx, canvas, devices_.graphics(), 0U);
    } else {
        Rgb565Canvas lcanvas{reinterpret_cast<uint16_t*>(logical_pixels_), logical_width_, logical_height_,
                             byte_swapped_};
        lcanvas.Clear(EncodeRgb565(13, 17, 23, byte_swapped_));
        PaintCcuiNode(*tree, root_idx, lcanvas, devices_.graphics(), 0U);

        Rgb565Canvas outer{reinterpret_cast<uint16_t*>(surface_pixels_), phys_width_, phys_height_, byte_swapped_};
        outer.Clear(EncodeRgb565(8, 11, 16, byte_swapped_));
        const device::TextTarget header_target{
            .pixels = surface_pixels_,
            .width = phys_width_,
            .height = phys_height_,
            .pitch = surface_pitch_,
            .byte_swapped = byte_swapped_,
        };
        const char* banner = "POCKET LUA · 480x480 COMPAT";
        (void)devices_.graphics().DrawText(header_target, static_cast<int32_t>(phys_width_ / 2U - 140U),
                                           static_cast<int32_t>(view_offset_y_ / 2U - 10U), 0x6e7e94U,
                                           MICROPIXEL_SYSTEM_FONT_SMALL, banner, std::strlen(banner));

        const uint16_t* src = reinterpret_cast<const uint16_t*>(logical_pixels_);
        uint16_t* dst = reinterpret_cast<uint16_t*>(surface_pixels_);
        for (uint32_t dy = 0U; dy < view_draw_h_; ++dy) {
            const uint32_t sy = (dy * logical_height_) / view_draw_h_;
            const uint16_t* srow = src + static_cast<size_t>(sy) * logical_width_;
            uint16_t* drow = dst + static_cast<size_t>(view_offset_y_ + dy) * phys_width_ + view_offset_x_;
            for (uint32_t dx = 0U; dx < view_draw_w_; ++dx) {
                drow[dx] = srow[(dx * logical_width_) / view_draw_w_];
            }
        }
    }
    heap_caps_free(tree);

    const device::DirectSurfacePresentation pres{
        .pixels = surface_pixels_,
        .length = surface_pitch_ * phys_height_,
        .pitch = surface_pitch_,
        .source_width = phys_width_,
        .source_height = phys_height_,
        .flags = 0U,
        .buffer_index = 0U,
        .byte_swapped = byte_swapped_,
    };
    if (!devices_.graphics().PresentDirectSurface(pres)) {
        (void)xSemaphoreGive(surface_free_sem_);
    } else {
        ++frame_count_;
    }
}

void PocketLuaSession::SendInputEvent(uint8_t input_kind, uint8_t code, int16_t x, int16_t y) {
    uint8_t ev[22]{};
    BuildCcevHeader(ev, 2U, 0U, 6U);
    ev[16] = input_kind;
    ev[17] = code;
    PutU16(ev + 18, static_cast<uint16_t>(x));
    PutU16(ev + 20, static_cast<uint16_t>(y));
    (void)CallLuaExport("cc_app_event", ev, sizeof(ev));
}

void PocketLuaSession::HandleTouchSample(const device::TouchSample& sample) {
    int32_t lx = sample.x;
    int32_t ly = sample.y;
    if (compat_centered_) {
        const int32_t rx = sample.x - static_cast<int32_t>(view_offset_x_);
        const int32_t ry = sample.y - static_cast<int32_t>(view_offset_y_);
        if (rx < 0 || ry < 0 || rx >= static_cast<int32_t>(view_draw_w_) ||
            ry >= static_cast<int32_t>(view_draw_h_)) {
            return;
        }
        lx = (rx * static_cast<int32_t>(logical_width_)) / static_cast<int32_t>(view_draw_w_);
        ly = (ry * static_cast<int32_t>(logical_height_)) / static_cast<int32_t>(view_draw_h_);
    }
    const int16_t cx = static_cast<int16_t>(std::clamp<int32_t>(lx, 0, static_cast<int32_t>(logical_width_ - 1U)));
    const int16_t cy = static_cast<int16_t>(std::clamp<int32_t>(ly, 0, static_cast<int32_t>(logical_height_ - 1U)));

    if (sample.phase == device::TouchPhase::kDown) {
        pointer_down_ = true;
        pointer_start_x_ = pointer_cur_x_ = cx;
        pointer_start_y_ = pointer_cur_y_ = cy;
        SendInputEvent(2U, 0U, cx, cy);
    } else if (sample.phase == device::TouchPhase::kMove && pointer_down_) {
        pointer_cur_x_ = cx;
        pointer_cur_y_ = cy;
        SendInputEvent(2U, 0U, cx, cy);
    } else if ((sample.phase == device::TouchPhase::kUp || sample.phase == device::TouchPhase::kCancel) &&
               pointer_down_) {
        pointer_down_ = false;
        const int32_t dx = cx - pointer_start_x_;
        const int32_t dy = cy - pointer_start_y_;
        if (dx * dx + dy * dy >= 36 * 36) {
            const uint8_t code = std::abs(dx) >= std::abs(dy) ? (dx < 0 ? 1U : 2U) : (dy < 0 ? 3U : 4U);
            SendInputEvent(2U, code, cx, cy);
        } else {
            SendInputEvent(1U, 0U, cx, cy);
        }
    }
}

void PocketLuaSession::QueueCapResponse(uint32_t correlation, const char* capability, uint16_t method, int32_t status,
                                        const uint8_t* data, size_t size, bool telemetry) {
    if (resp_count_ >= kMaxPendingResponses) return;
    PendingResponse& slot = responses_[resp_tail_];
    slot = {};
    slot.correlation = correlation;
    slot.method = method;
    slot.status = status;
    slot.telemetry = telemetry;
    std::snprintf(slot.capability, sizeof(slot.capability), "%s", capability);
    if (data && size > 0U) {
        slot.data = static_cast<uint8_t*>(heap_caps_malloc(size, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (slot.data) {
            std::memcpy(slot.data, data, size);
            slot.size = size;
        } else {
            slot.status = -4;
        }
    }
    resp_tail_ = (resp_tail_ + 1U) % kMaxPendingResponses;
    ++resp_count_;
}

void PocketLuaSession::DrainPendingResponses() {
    size_t guard = 0U;
    while (resp_count_ > 0U && guard++ < 32U && !stop_requested_.load(std::memory_order_acquire)) {
        PendingResponse item = responses_[resp_head_];
        responses_[resp_head_] = {};
        resp_head_ = (resp_head_ + 1U) % kMaxPendingResponses;
        --resp_count_;

        const size_t cap_len = std::strlen(item.capability);
        const size_t payload_len = 8U + cap_len + item.size;
        uint8_t* ev = static_cast<uint8_t*>(heap_caps_malloc(16U + payload_len, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT));
        if (ev) {
            BuildCcevHeader(ev, item.telemetry ? 6U : 4U, item.telemetry ? 0U : item.correlation,
                            static_cast<uint32_t>(payload_len));
            PutU32(ev + 16, static_cast<uint32_t>(item.status));
            PutU16(ev + 20, static_cast<uint16_t>(cap_len));
            PutU16(ev + 22, item.method);
            std::memcpy(ev + 24, item.capability, cap_len);
            if (item.data && item.size > 0U) {
                std::memcpy(ev + 24 + cap_len, item.data, item.size);
            }
            (void)CallLuaExport("cc_app_event", ev, 16U + payload_len);
            heap_caps_free(ev);
        }
        heap_caps_free(item.data);
    }
}

void PocketLuaSession::EnsureImuStarted() {
    if (!imu_probed_) {
        imu_probed_ = true;
        if (auto list = devices_.devices().List(MICROPIXEL_DEVICE_KIND_SENSOR, 0U); list) {
            for (uint32_t i = 0; i < list->count; ++i) {
                const auto dev = list->devices[i];
                if (auto si = devices_.sensors().GetInfo(dev); si) {
                    if (si->kind == MICROPIXEL_SENSOR_ACCELERATION && accel_dev_ == 0U) accel_dev_ = dev;
                    if (si->kind == MICROPIXEL_SENSOR_ANGULAR_VELOCITY && gyro_dev_ == 0U) gyro_dev_ = dev;
                }
            }
        }
    }
    if (!imu_started_) {
        if (accel_dev_ != 0U) (void)devices_.sensors().Start(accel_dev_, 50000U);
        if (gyro_dev_ != 0U) (void)devices_.sensors().Start(gyro_dev_, 50000U);
        imu_started_ = (accel_dev_ != 0U || gyro_dev_ != 0U);
    }
}

void PocketLuaSession::EncodeImuSample(uint8_t out[28]) {
    EnsureImuStarted();
    std::memset(out, 0, 28U);
    float ax = 0.0f, ay = 0.0f, az = 9.80665f;
    float gx = 0.0f, gy = 0.0f, gz = 0.0f;
    if (accel_dev_ != 0U) {
        if (auto v = devices_.sensors().Read(accel_dev_); v) {
            ax = v->values[0];
            ay = v->values[1];
            az = v->values[2];
        }
    }
    if (gyro_dev_ != 0U) {
        if (auto v = devices_.sensors().Read(gyro_dev_); v) {
            gx = v->values[0];
            gy = v->values[1];
            gz = v->values[2];
        }
    }
    PutU16(out + 0, static_cast<uint16_t>(static_cast<int16_t>(std::lround((ax / 9.80665f) * 1000.0f))));
    PutU16(out + 2, static_cast<uint16_t>(static_cast<int16_t>(std::lround((ay / 9.80665f) * 1000.0f))));
    PutU16(out + 4, static_cast<uint16_t>(static_cast<int16_t>(std::lround((az / 9.80665f) * 1000.0f))));
    constexpr float kRadToDeg = 57.2957795f;
    PutU32(out + 6, static_cast<uint32_t>(static_cast<int32_t>(std::lround(gx * kRadToDeg * 1000.0f))));
    PutU32(out + 10, static_cast<uint32_t>(static_cast<int32_t>(std::lround(gy * kRadToDeg * 1000.0f))));
    PutU32(out + 14, static_cast<uint32_t>(static_cast<int32_t>(std::lround(gz * kRadToDeg * 1000.0f))));
    PutU64(out + 18, static_cast<uint64_t>(esp_timer_get_time()));
    PutU16(out + 26, 0U);
}

int32_t PocketLuaSession::HandleCapCall(const char* capability, size_t cap_len, uint16_t method, const uint8_t* body,
                                        size_t body_len, uint32_t correlation) {
    char cap[64]{};
    const size_t copy_len = std::min(cap_len, sizeof(cap) - 1U);
    std::memcpy(cap, capability, copy_len);
    const std::string_view cap_sv(cap, copy_len);

    if (cap_sv == "display.surface@1") {
        if (method == 1U) {
            uint8_t snap[10]{};
            BuildSurfaceSnapshot(snap, static_cast<uint16_t>(logical_width_), static_cast<uint16_t>(logical_height_), 1U);
            QueueCapResponse(correlation, cap, method, 0, snap, sizeof(snap));
            return static_cast<int32_t>(correlation);
        }
        if (method == 2U) {
            uint8_t stats[29]{};
            PutU64(stats + 0, MonotonicMs(this));
            PutU64(stats + 8, frame_count_);
            PutU64(stats + 16, frame_count_);
            PutU32(stats + 24, 1U);
            QueueCapResponse(correlation, cap, method, 0, stats, sizeof(stats));
            return static_cast<int32_t>(correlation);
        }
    } else if (cap_sv == "clock@1" && method == 1U) {
        uint8_t out[8]{};
        PutU64(out, static_cast<uint64_t>(std::time(nullptr)) * 1000ULL);
        QueueCapResponse(correlation, cap, method, 0, out, sizeof(out));
        return static_cast<int32_t>(correlation);
    } else if (cap_sv == "power.status@1" && method == 1U) {
        uint8_t pct = 85U, charging = 0U, avail = 0U;
        if (auto list = devices_.devices().List(MICROPIXEL_DEVICE_KIND_POWER, 0U); list && list->count > 0U) {
            if (auto p = devices_.power_info().Get(list->devices[0]); p) {
                pct = p->battery_percent;
                charging = (p->flags & MICROPIXEL_POWER_STATE_CHARGING) != 0U ? 1U : 0U;
                avail = 1U;
            }
        }
        uint8_t out[8]{};
        PutU32(out, 1U);
        out[4] = pct;
        out[5] = charging;
        out[6] = avail;
        QueueCapResponse(correlation, cap, method, 0, out, sizeof(out));
        return static_cast<int32_t>(correlation);
    } else if (cap_sv == "network.status@1" && method == 1U) {
        uint8_t out[8]{};
        PutU32(out, 1U);
        out[4] = 2U;
        out[5] = 1U;
        out[6] = 1U;
        QueueCapResponse(correlation, cap, method, 0, out, sizeof(out));
        return static_cast<int32_t>(correlation);
    } else if (cap_sv == "environment@2" && method == 1U) {
        uint8_t out[28]{};
        PutU32(out, 0x07U);
        out[4] = 85U;
        out[6] = 1U;
        QueueCapResponse(correlation, cap, method, 0, out, sizeof(out));
        return static_cast<int32_t>(correlation);
    } else if (cap_sv == "imu.sample@1") {
        if (method == 1U) {
            EnsureImuStarted();
            const uint8_t avail[4] = {static_cast<uint8_t>(imu_started_ ? 1U : 0U),
                                      static_cast<uint8_t>(imu_started_ ? 1U : 0U),
                                      static_cast<uint8_t>(imu_started_ ? 1U : 0U), 0U};
            QueueCapResponse(correlation, cap, method, 0, avail, sizeof(avail));
            return static_cast<int32_t>(correlation);
        }
        if (method == 2U) {
            uint8_t sample[28]{};
            EncodeImuSample(sample);
            QueueCapResponse(correlation, cap, method, 0, sample, sizeof(sample));
            return static_cast<int32_t>(correlation);
        }
        if (method == 3U && body_len >= 2U) {
            imu_sub_interval_ms_ = std::clamp<uint32_t>(ReadU16(body), 50U, 1000U);
            imu_next_sample_ms_ = MonotonicMs(this) + imu_sub_interval_ms_;
            QueueCapResponse(correlation, cap, method, 0, nullptr, 0U);
            return static_cast<int32_t>(correlation);
        }
        if (method == 4U) {
            imu_sub_interval_ms_ = 0U;
            QueueCapResponse(correlation, cap, method, 0, nullptr, 0U);
            return static_cast<int32_t>(correlation);
        }
    } else if (cap_sv == "audio.playback@1") {
        if (method == 5U && body_len >= 4U) {
            micropixel_audio_tone_t tone{};
            tone.size = sizeof(tone);
            tone.waveform = 1U;
            tone.volume_per_mille = 600U;
            tone.frequency_millihz = static_cast<uint32_t>(ReadU16(body)) * 1000U;
            tone.duration_ms = ReadU16(body + 2);
            (void)devices_.audio().PlayTone(tone);
            QueueCapResponse(correlation, cap, method, 0, nullptr, 0U);
            return static_cast<int32_t>(correlation);
        }
        if (method == 2U) {
            (void)devices_.audio().StopAll();
            QueueCapResponse(correlation, cap, method, 0, nullptr, 0U);
            return static_cast<int32_t>(correlation);
        }
    } else if (cap_sv == "input.gestures@1") {
        if (method == 1U) {
            const uint8_t mask = 0x03U;
            QueueCapResponse(correlation, cap, method, 0, &mask, 1U);
            return static_cast<int32_t>(correlation);
        }
        if (method == 2U) {
            const uint8_t mask = 0x07U;
            QueueCapResponse(correlation, cap, method, 0, &mask, 1U);
            return static_cast<int32_t>(correlation);
        }
        if (method == 3U) {
            uint8_t out[6]{};
            if (pointer_down_) {
                out[0] = 1U;
                out[1] = 0U;
                PutU16(out + 2, static_cast<uint16_t>(pointer_cur_x_));
                PutU16(out + 4, static_cast<uint16_t>(pointer_cur_y_));
                QueueCapResponse(correlation, cap, method, 0, out, 6U);
            } else {
                QueueCapResponse(correlation, cap, method, 0, out, 1U);
            }
            return static_cast<int32_t>(correlation);
        }
    } else if (cap_sv == "storage.kv@1") {
        nvs_handle_t nvs = 0;
        if (nvs_open("plua_kv", NVS_READWRITE, &nvs) == ESP_OK) {
            if (method == 1U && body_len >= 2U) {
                const uint16_t klen = ReadU16(body);
                if (klen > 0U && klen < 16U && 2U + klen <= body_len) {
                    char key[16]{};
                    std::memcpy(key, body + 2, klen);
                    size_t vlen = 0U;
                    if (nvs_get_blob(nvs, key, nullptr, &vlen) == ESP_OK && vlen <= 512U) {
                        uint8_t out[4U + 512U]{};
                        out[0] = 1U;
                        PutU16(out + 2, static_cast<uint16_t>(vlen));
                        (void)nvs_get_blob(nvs, key, out + 4, &vlen);
                        QueueCapResponse(correlation, cap, method, 0, out, 4U + vlen);
                    } else {
                        const uint8_t empty[4]{};
                        QueueCapResponse(correlation, cap, method, 0, empty, 4U);
                    }
                }
            } else if (method == 2U && body_len >= 4U) {
                const uint16_t klen = ReadU16(body);
                if (klen > 0U && klen < 16U && 4U + klen <= body_len) {
                    const uint16_t vlen = ReadU16(body + 2 + klen);
                    if (4U + klen + vlen <= body_len) {
                        char key[16]{};
                        std::memcpy(key, body + 2, klen);
                        (void)nvs_set_blob(nvs, key, body + 4 + klen, vlen);
                        (void)nvs_commit(nvs);
                    }
                }
                QueueCapResponse(correlation, cap, method, 0, nullptr, 0U);
            } else if (method == 3U && body_len >= 2U) {
                const uint16_t klen = ReadU16(body);
                if (klen > 0U && klen < 16U && 2U + klen <= body_len) {
                    char key[16]{};
                    std::memcpy(key, body + 2, klen);
                    (void)nvs_erase_key(nvs, key);
                    (void)nvs_commit(nvs);
                }
                QueueCapResponse(correlation, cap, method, 0, nullptr, 0U);
            }
            nvs_close(nvs);
            return static_cast<int32_t>(correlation);
        }
    } else if (cap_sv == "device.capabilities@1" && method == 1U) {
        const std::string_view q(reinterpret_cast<const char*>(body), body_len);
        const bool sup = IsD1001SupportedCapability(q);
        uint8_t out[8]{};
        out[0] = sup ? 1U : 0U;
        out[1] = sup ? 1U : 0U;
        out[2] = 1U;
        PutU32(out + 4, sup ? 0xffffU : 0U);
        QueueCapResponse(correlation, cap, method, 0, out, sizeof(out));
        return static_cast<int32_t>(correlation);
    } else if (cap_sv == "device.status@1" && method == 1U) {
        uint8_t out[20]{};
        PutU32(out + 0, 4000U);
        PutU32(out + 4, static_cast<uint32_t>(heap_caps_get_free_size(MALLOC_CAP_SPIRAM)));
        out[12] = 1U;
        out[15] = 80U;
        out[16] = 75U;
        out[17] = 85U;
        QueueCapResponse(correlation, cap, method, 0, out, sizeof(out));
        return static_cast<int32_t>(correlation);
    }

    QueueCapResponse(correlation, cap, method, IsD1001SupportedCapability(cap_sv) ? 0 : -3, nullptr, 0U);
    return static_cast<int32_t>(correlation);
}

int32_t PocketLuaSession::HandleHostCall(uint32_t op, const uint8_t* req, size_t req_len, uint8_t* resp,
                                         size_t resp_cap) {
    auto write_u32 = [&](int32_t v) -> int32_t {
        if (v < 0) return v;
        if (!resp || resp_cap < 4U) return -1;
        PutU32(resp, static_cast<uint32_t>(v));
        return 4;
    };

    switch (op) {
        case 1U: {
            if (req_len != 8U) return -1;
            const uint32_t delay_ms = ReadU32(req);
            const uint32_t period_ms = ReadU32(req + 4);
            for (auto& slot : timers_) {
                if (!slot.active) {
                    slot.active = true;
                    slot.id = next_timer_id_++;
                    slot.period_ms = period_ms;
                    slot.next_ms = MonotonicMs(this) + std::max<uint32_t>(1U, delay_ms);
                    return write_u32(static_cast<int32_t>(slot.id));
                }
            }
            return -4;
        }
        case 2U: {
            if (req_len != 4U) return -1;
            const uint32_t tid = ReadU32(req);
            for (auto& slot : timers_) {
                if (slot.active && slot.id == tid) {
                    slot.active = false;
                }
            }
            return 0;
        }
        case 3U:
            render_requested_ = true;
            return 0;
        case 4U: {
            if (req_len < 12U || ReadU16(req + 2) != 0U) return -1;
            const size_t id_size = ReadU16(req);
            const uint16_t method = ReadU16(req + 4);
            const uint32_t corr = ReadU32(req + 8);
            if (!id_size || id_size >= 64U || 12U + id_size > req_len || corr == 0U) return -1;
            return write_u32(HandleCapCall(reinterpret_cast<const char*>(req + 12), id_size, method,
                                           req + 12 + id_size, req_len - 12U - id_size, corr));
        }
        case 5U:
        case 6U:
        case 10U:
            return 0;
        case 7U: {
            if (req_len < 2U || req_len > kLuaIoBytes) return -1;
            RenderCcuiAndPresent(req + 1, req_len - 1U);
            return write_u32(static_cast<int32_t>(frame_count_));
        }
        case 8U: {
            if (req_len < 2U) return -1;
            const uint8_t level = req[0];
            if (log_sink_) {
                log_sink_->WriteGuestLog(app_id(), static_cast<uint32_t>(level) + 1U, req + 1, req_len - 1U,
                                         static_cast<uint64_t>(esp_timer_get_time()));
            }
            ESP_LOGI(kTag, "[%s] %.*s", app_id(), static_cast<int>(req_len - 1U),
                     reinterpret_cast<const char*>(req + 1));
            return 0;
        }
        case 9U: {
            if (!resp || resp_cap < 8U) return -1;
            PutU64(resp, MonotonicMs(this));
            return 8;
        }
        default:
            return -3;
    }
}

std::expected<void, AppSessionFailure> PocketLuaSession::Run() {
    devices_.input().BindTouchSink(TouchSinkTrampoline, this);
    touch_bound_ = true;

    // Initial display.surface@1 snapshot -> cc_app_init
    uint8_t init_ev[16U + 4U + 17U + 10U]{};
    const char* cap = "display.surface@1";
    const uint16_t cap_len = 17U;
    BuildCcevHeader(init_ev, 3U, 0U, 4U + cap_len + 10U);
    PutU16(init_ev + 16, cap_len);
    PutU16(init_ev + 18, 0U);
    std::memcpy(init_ev + 20, cap, cap_len);
    BuildSurfaceSnapshot(init_ev + 20 + cap_len, static_cast<uint16_t>(logical_width_),
                         static_cast<uint16_t>(logical_height_), 1U);

    if (CallLuaExport("cc_app_init", init_ev, sizeof(init_ev)) < 0) {
        AppSessionFailure f{};
        f.code = AppSessionError::kGuestTrap;
        std::snprintf(f.app_id.data(), f.app_id.size(), "%s", app_id());
        f.detail = error_detail_;
        return std::unexpected(f);
    }
    initialized_ = true;
    render_requested_ = true;

    while (!stop_requested_.load(std::memory_order_acquire)) {
        if (suspend_requested_.load(std::memory_order_acquire)) {
            (void)CallLuaExport("cc_app_suspend", nullptr, 0U);
            devices_.graphics().SuspendDirectSurface();
            (void)xSemaphoreGive(suspended_ack_sem_);
            while (suspend_requested_.load(std::memory_order_acquire) &&
                   !stop_requested_.load(std::memory_order_acquire)) {
                (void)xSemaphoreTake(state_sem_, pdMS_TO_TICKS(50));
            }
            if (stop_requested_.load(std::memory_order_acquire)) break;
            devices_.graphics().ResumeDirectSurface();
            (void)CallLuaExport("cc_app_resume", nullptr, 0U);
            render_requested_ = true;
        }

        // Drain touch samples
        device::TouchSample sample{};
        while (xQueueReceive(touch_queue_, &sample, 0) == pdTRUE) {
            HandleTouchSample(sample);
            if (stop_requested_.load(std::memory_order_acquire)) break;
        }

        // Fire due timers
        const uint64_t now = MonotonicMs(this);
        for (auto& slot : timers_) {
            if (!slot.active || now < slot.next_ms) continue;
            const uint32_t tid = slot.id;
            if (slot.period_ms > 0U) {
                slot.next_ms = now + slot.period_ms;
            } else {
                slot.active = false;
            }
            uint8_t ev[20]{};
            BuildCcevHeader(ev, 1U, 0U, 4U);
            PutU32(ev + 16, tid);
            if (CallLuaExport("cc_app_event", ev, sizeof(ev)) < 0) {
                AppSessionFailure f{};
                f.code = AppSessionError::kGuestTrap;
                std::snprintf(f.app_id.data(), f.app_id.size(), "%s", app_id());
                f.detail = error_detail_;
                return std::unexpected(f);
            }
        }

        if (imu_sub_interval_ms_ > 0U && now >= imu_next_sample_ms_) {
            imu_next_sample_ms_ = now + imu_sub_interval_ms_;
            uint8_t sample_bytes[28]{};
            EncodeImuSample(sample_bytes);
            QueueCapResponse(0U, "imu.sample@1", 3U, 0, sample_bytes, sizeof(sample_bytes), true);
        }

        DrainPendingResponses();

        if (render_requested_ && !stop_requested_.load(std::memory_order_acquire)) {
            render_requested_ = false;
            if (CallLuaExport("cc_app_render", nullptr, 0U) < 0) {
                AppSessionFailure f{};
                f.code = AppSessionError::kGuestTrap;
                std::snprintf(f.app_id.data(), f.app_id.size(), "%s", app_id());
                f.detail = error_detail_;
                return std::unexpected(f);
            }
        }

        // Wait briefly for next touch event or timer tick
        if (xQueuePeek(touch_queue_, &sample, pdMS_TO_TICKS(16)) == pdTRUE) {
            continue;
        }
    }

    return {};
}

bool PocketLuaSession::Suspend(TickType_t timeout) {
    suspend_requested_.store(true, std::memory_order_release);
    if (state_sem_) (void)xSemaphoreGive(state_sem_);
    return suspended_ack_sem_ && xSemaphoreTake(suspended_ack_sem_, timeout) == pdTRUE;
}

bool PocketLuaSession::Resume() {
    suspend_requested_.store(false, std::memory_order_release);
    resumed_flag_.store(true, std::memory_order_release);
    if (state_sem_) (void)xSemaphoreGive(state_sem_);
    return true;
}

void PocketLuaSession::RequestStop() {
    stop_requested_.store(true, std::memory_order_release);
    if (state_sem_) (void)xSemaphoreGive(state_sem_);
}

void PocketLuaSession::ForceStop() {
    stop_requested_.store(true, std::memory_order_release);
    if (vm_) cc_lua_terminate(vm_);
    if (state_sem_) (void)xSemaphoreGive(state_sem_);
}

}  // namespace micropixel::runtime
