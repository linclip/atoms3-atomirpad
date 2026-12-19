// Atomirpad v0.5.4 - layers + NVS config + WebHID page + Chain RGB/Mono displays
//
// ATOMS3 / ATOMS3 Lite + Atomic ToChain Base as a configurable
// USB keyboard for Chain units. One binary for both boards: the
// board is detected at runtime via M5Unified (M5.getBoard());
// the display model shows the layer on its screen, the Lite
// shows it on its RGB LED (GPIO35) in the layer colour.
//
// Step 3 is a port of the Kagiya (Chain DualKey custom firmware)
// core: 4 layers, an action table keyed by each unit's 12-byte
// UID, NVS storage (own format, magic "A3K1"), and the WebHID
// config protocol (vendor HID, 32-byte reports, Report ID 6),
// so the ported config page works the same way.
//
// Differences from Kagiya:
//   - one Chain bus (ToChain, TX = GPIO5, RX = GPIO6)
//   - one body key (BtnA) instead of two; BtnA hold 2 s = re-scan
//     (system gesture, not configurable)
//   - no Chain Mono/RGB/Puzzle display support (the body shows
//     the layer instead); those units are enumerated and logged
//     but get no config entries
//   - orientation is a pure per-unit relative value (no bus
//     compensation on a single bus)
//   - the config header carries one "body brightness" byte:
//     screen brightness on ATOMS3, LED brightness on the Lite
//
// Config format v1 (little endian, 1568 bytes):
//   0..3 magic "A3K1", 4..5 version=1, 6 userConfigured, 7 sysFlags
//        (bit7 init, bits1-2 cycle limit, bit3 limit valid, bit0 unused=1),
//   8 ledDevIdle, 9 ledDevPress, 10 bodyBri,
//   11 bodyRot (body orientation in 90-degree steps: how far the
//      body is rotated clockwise from its standard position - USB
//      connector on the left - with the same rotational direction
//      as the unit orientation; the screen counter-rotates.
//      setRotation value = (3 + bodyRot) & 3, so 0deg -> 3,
//      90 -> 0, 180 -> 1, 270 -> 2; hardware-verified 2026-12-06),
//   12.. body actions: layer * 4 bytes (BtnA only),
//   28.. unit entries, 96 bytes each x 16: uid[12], type u16,
//        used u8, flags u8 (bits0-1 orientation, bits3-4 Angle role,
//        bits 2/5/6/7 Joystick mouse mode for layers 1-4),
//        actions (layer*5+ev) * 4 bytes.
//   Each action = [code lo, code hi, type, mods].
//   Last 4 bytes: CRC32 (IEEE) over all preceding bytes.
// Stored via Preferences, namespace "atoms3kb", key "cfg".

#include <Arduino.h>
#include <Preferences.h>
#include <M5Unified.h>
#include <M5Chain.h>
#include <Adafruit_NeoPixel.h>
#include "USB.h"
#include "USBHIDKeyboard.h"
#include "USBHIDConsumerControl.h"
#include "USBHIDVendor.h"
#include "USBHIDMouse.h"
#include "tusb.h"  // tud_mounted() for the USB status line

// ---------------------------------------------------------------- pins
static const int8_t CHAIN_RX_PIN = GPIO_NUM_6;
static const int8_t CHAIN_TX_PIN = GPIO_NUM_5;
static const int LITE_LED_PIN = 35;  // ATOMS3 Lite RGB LED (WS2812)

// ------------------------------------------------------- tuning values
static const uint8_t BTN_PRESSED_LEVEL = 1;  // confirmed on hardware (Kagiya)
static const int JOY_THRESHOLD = 70;         // Kagiya final calibration
static const int JOY_X_SIGN = 1;             // raw right = +x
static const int JOY_UP_IS_NEGATIVE = 0;     // raw up = +y
static const int ENC_CW_SIGN = 1;
static const int MAX_DEVICES = 16;
static const int MAX_ACTIVE = 16;
static const unsigned long BTNA_LONG_PRESS_MS = 2000;

// ------------------------------------------------------------ HID codes
static const uint8_t MOD_LCTRL = 0x01;
static const uint8_t MOD_LSHIFT = 0x02;
static const uint8_t MOD_LALT = 0x04;

// ------------------------------------------------------------- actions
// One assignment. Serialized layout (4 bytes): code lo, code hi, type, mods.
enum ActionType : uint8_t {
    ACT_NONE = 0,
    ACT_KEY = 1,             // code = HID keyboard keycode, mods = modifier bits
    ACT_CONSUMER = 2,        // code = consumer control usage (16 bit)
    ACT_LAYER_TOGGLE = 3,    // code = layer index (0..3)
    ACT_LAYER_MOMENTARY = 4, // code = layer index (0..3)
    ACT_LAYER_CYCLE = 5,
    ACT_MOUSE_CLICK = 6,     // code = button mask (1=left, 2=right, 4=middle), held
    ACT_MOUSE_WHEEL = 7,     // code = wheel steps as int8 (+ = up), fires on press
    ACT_ROTATE = 8,          // rotate the whole setup by +90 deg, fires on press
};
struct Action {
    uint16_t code = 0;
    uint8_t type = ACT_NONE;
    uint8_t mods = 0;
};
static_assert(sizeof(Action) == 4, "Action must stay 4 bytes");

// ------------------------------------------------------------ config
static const int NUM_LAYERS = 4;
static const int EVENTS_PER_DEV = 5;
static const int MAX_UNITS = 16;  // registered units in the config table

struct UnitConfig {
    uint8_t uid[12];
    uint16_t type;
    uint8_t used;
    uint8_t flags;  // bits0-1 orientation, bits3-4 Angle role,
                    // bits 2/5/6/7 Joystick mouse mode for layers 1-4
    Action actions[NUM_LAYERS][EVENTS_PER_DEV];
};

struct Config {
    uint32_t magic;          // 'A3K1'
    uint16_t version;        // 1
    uint8_t userConfigured;  // 0 = factory dynamic defaults, 1 = user table
    uint8_t sysFlags;        // bit7 = initialized, bits 1-2 = cycle limit
                             // (max layer index), bit3 = limit valid,
                             // bits 4-5 = face display mode (0=off,
                             // 1=after 60 s idle, 2=face + value peek,
                             // 3=always face, reacts to input)
    uint8_t ledDevIdle;      // Chain unit LED brightness (0-255)
    uint8_t ledDevPress;
    uint8_t bodyBri;         // screen brightness (ATOMS3) / LED brightness (Lite)
    uint8_t bodyRot;         // body orientation, 90-degree steps clockwise (0-3)
    Action body[NUM_LAYERS][1];  // BtnA
    UnitConfig units[MAX_UNITS];
    uint32_t crc32;          // CRC32 (IEEE) over all preceding bytes
};
static const uint32_t CFG_MAGIC = 0x314B3341;  // "A3K1"
static const uint16_t CFG_VERSION = 1;
static_assert(sizeof(Config) == 1568, "Config layout must stay 1568 bytes");

// Joystick mouse-move mode is stored per layer in the unit flags.
static const uint8_t JOY_MOUSE_BIT[NUM_LAYERS] = {0x04, 0x20, 0x40, 0x80};

static Config g_cfg;
static Config g_staging;  // WebHID write target
static bool g_stagingValid = false;
static unsigned long g_lastVendorMs = 0;  // last config-page report (rescan deferral)

static uint32_t crc32Update(uint32_t crc, const uint8_t *data, size_t len)
{
    crc = ~crc;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int k = 0; k < 8; k++) crc = (crc & 1) ? (crc >> 1) ^ 0xEDB88320 : (crc >> 1);
    }
    return ~crc;
}
static uint32_t configCrc(const Config &c)
{
    return crc32Update(0, (const uint8_t *)&c, sizeof(Config) - sizeof(uint32_t));
}
static bool configHeaderOk(const Config &c)
{
    return c.magic == CFG_MAGIC && c.version == CFG_VERSION && c.crc32 == configCrc(c);
}

static int findUnit(const Config &cfg, const uint8_t *uid)
{
    for (int i = 0; i < MAX_UNITS; i++) {
        if (cfg.units[i].used && memcmp(cfg.units[i].uid, uid, 12) == 0) return i;
    }
    return -1;
}

static void configSetDefaults()
{
    memset(&g_cfg, 0, sizeof(g_cfg));
    g_cfg.magic = CFG_MAGIC;
    g_cfg.version = CFG_VERSION;
    g_cfg.userConfigured = 0;
    g_cfg.sysFlags = 0x8F;  // initialized, cycle limit = layer 4
    g_cfg.ledDevIdle = 6;
    g_cfg.ledDevPress = 40;
    g_cfg.bodyBri = 128;
    g_cfg.crc32 = configCrc(g_cfg);
}

static void configSave()
{
    g_cfg.crc32 = configCrc(g_cfg);
    Preferences prefs;
    prefs.begin("atoms3kb", false);
    prefs.putBytes("cfg", &g_cfg, sizeof(g_cfg));
    prefs.end();
    Serial.printf("[Cfg] saved (%u bytes, user=%d)\n", (unsigned)sizeof(g_cfg), g_cfg.userConfigured);
}

static void configLoad()
{
    Preferences prefs;
    prefs.begin("atoms3kb", true);
    size_t len = prefs.getBytesLength("cfg");
    if (len == sizeof(Config)) {
        Config tmp;
        prefs.getBytes("cfg", &tmp, sizeof(tmp));
        if (configHeaderOk(tmp)) {
            g_cfg = tmp;
            Serial.printf("[Cfg] loaded from NVS (user=%d)\n", g_cfg.userConfigured);
            prefs.end();
            return;
        }
        Serial.println("[Cfg] NVS data invalid, using factory defaults");
    } else {
        Serial.println("[Cfg] no saved config, using factory defaults");
    }
    prefs.end();
    configSetDefaults();
}

// ------------------------------------------------------- layer names
// Display names for the four layers (printable ASCII, max 16
// chars each), stored separately from the config blob so its
// format and size stay untouched: same Preferences namespace
// "atoms3kb", key "names", 4 x 17 bytes (chars + NUL padding).
static const int NAME_LEN = 17;  // 16 chars + NUL
static char g_layerNames[NUM_LAYERS][NAME_LEN];
static uint8_t g_namesStage[NUM_LAYERS * NAME_LEN];
static bool g_namesStageActive = false;

static bool nameBytesOk(const uint8_t *p)
{
    for (int i = 0; i < NUM_LAYERS; i++) {
        bool ended = false;
        for (int j = 0; j < NAME_LEN; j++) {
            uint8_t c = p[i * NAME_LEN + j];
            if (c == 0) { ended = true; continue; }
            if (ended || c < 0x20 || c > 0x7E) return false;
        }
    }
    return true;
}

static void namesSave()
{
    Preferences prefs;
    prefs.begin("atoms3kb", false);
    prefs.putBytes("names", g_layerNames, sizeof(g_layerNames));
    prefs.end();
}

static void namesLoad()
{
    memset(g_layerNames, 0, sizeof(g_layerNames));
    Preferences prefs;
    prefs.begin("atoms3kb", true);
    if (prefs.getBytesLength("names") == sizeof(g_layerNames)) {
        uint8_t buf[sizeof(g_layerNames)];
        prefs.getBytes("names", buf, sizeof(buf));
        if (nameBytesOk(buf)) memcpy(g_layerNames, buf, sizeof(buf));
    }
    prefs.end();
}

// ------------------------------------------------- display settings
// Brightness for the Chain display units, stored as their own
// NVS blob (namespace "atoms3kb", key "disp"), same approach as
// Kagiya. Caps follow the official guidance: Chain RGB 50%,
// Chain Mono levels 0..7 (no official cap).
static const uint8_t RGB_BRI_MAX = 50, MONO_LVL_MAX = 7;
struct DispSettings {
    uint8_t magic;  // 0xD1
    uint8_t rgb;    // 0..50 (%)
    uint8_t mono;   // 0..7 (level)
    uint8_t globalRot;  // whole-setup rotation, 0..3 (x90 deg, v0.5.0)
};
static DispSettings g_disp = {0xD1, 15, 3, 0};
// Whole-setup rotation in quarter turns (v0.5.0, from Kagiya
// v0.16.0): added on top of every unit's own orientation so the
// whole placement can be rotated without touching per-unit
// settings. Since v0.5.1 it also rotates the body screen (the
// user reversed the earlier keep-them-separate call). Stored in
// the disp blob, synced here at load.
static int g_globalRot = 0;

static void dispSettingsLoad()
{
    Preferences prefs;
    prefs.begin("atoms3kb", true);
    DispSettings tmp = g_disp;
    size_t len = prefs.getBytesLength("disp");
    if ((len == sizeof(tmp) || len == 3) &&  // 3 = pre-v0.5.0 blob
        prefs.getBytes("disp", &tmp, len) == len && tmp.magic == 0xD1) {
        g_disp = tmp;
    }
    prefs.end();
    if (g_disp.rgb > RGB_BRI_MAX) g_disp.rgb = RGB_BRI_MAX;
    if (g_disp.mono > MONO_LVL_MAX) g_disp.mono = MONO_LVL_MAX;
    if (g_disp.globalRot > 3) g_disp.globalRot = 0;
    g_globalRot = g_disp.globalRot;
}

static void dispSettingsSave()
{
    Preferences prefs;
    prefs.begin("atoms3kb", false);
    prefs.putBytes("disp", &g_disp, sizeof(g_disp));
    prefs.end();
}

// ------------------------------------------------------- layer state
static int g_baseLayer = 0;
static int g_momentaryLayer = -1;
static int g_momentarySource = -1;
static int effLayer() { return (g_momentaryLayer >= 0) ? g_momentaryLayer : g_baseLayer; }

// Layer indicator colours (R,G,B): 1=white, 2=purple, 3=orange,
// 4=green (order changed in v0.3.0 at the user's request; Kagiya
// follows at its next update)
static const uint8_t LAYER_COLORS[NUM_LAYERS][3] = {
    {255, 255, 255}, {180, 90, 255}, {255, 150, 20}, {60, 230, 90},
};

// ------------------------------------------------------------- USB HID
USBHIDKeyboard Keyboard;
USBHIDConsumerControl Consumer;
USBHIDVendor VendorHID(32, false);  // 32-byte reports, no size prefix
USBHIDMouse Mouse;

struct ActiveEntry {
    bool used = false;
    int source = -1;
    Action act;
    unsigned long releaseAt = 0;  // 0 = held until explicitly released
    uint32_t seq = 0;
};
static ActiveEntry g_active[MAX_ACTIVE];
static uint32_t g_seqCounter = 0;
static uint16_t g_consumerCurrent = 0;
static char g_lastSent[40] = "-";
static bool g_displayDirty = true;
// Off-screen canvas for the status screen (double buffering):
// frames are composed in memory and pushed in one transfer so
// the erase/redraw cycle is never visible on the panel.
static M5Canvas g_canvas(&M5.Display);
static bool g_canvasOk = false;

// Face reaction inputs: written by the poll functions and
// setBaseLayer, read by the face renderer ("always face" mode).
static int g_faceJoyX = 0, g_faceJoyY = 0;  // stick, screen terms (+x right, +y down)
static int g_faceGlanceX = 0;
static unsigned long g_faceGlanceUntilMs = 0;
static unsigned long g_faceHappyUntilMs = 0;
static unsigned long g_smileUntilMs = 0;  // 8x8 display faces smile until this time
static unsigned long g_faceNameUntilMs = 0;  // layer-name caption on the face

// ------------------------------------------------------------ board
static bool g_isLite = false;
static bool g_isS3R = false;
static bool g_hasDisplay = false;
static int g_boardCode = 0;  // for the config page: 1 = ATOMS3, 2 = Lite
static Adafruit_NeoPixel g_liteLed(1, LITE_LED_PIN, NEO_GRB + NEO_KHZ800);

// Master brightness scale (percent) driven by a Chain Angle
// designated as the dimmer unit. 100 = config values as-is.
static int g_briPct = 100;
static uint8_t scaleBri(uint8_t v) { return (uint8_t)((int)v * g_briPct / 100); }

static void refreshIndicator();  // defined after the Chain section

static const char *keyName(uint8_t kc)
{
    static char buf[4];
    if (kc >= 0x04 && kc <= 0x1D) {
        buf[0] = (char)('A' + (kc - 0x04));
        buf[1] = 0;
        return buf;
    }
    switch (kc) {
        case 0x28: return "Enter";
        case 0x29: return "Esc";
        case 0x2A: return "BSpace";
        case 0x2B: return "Tab";
        case 0x2C: return "Space";
        case 0x4B: return "PgUp";
        case 0x4E: return "PgDn";
        case 0x4F: return "Right";
        case 0x50: return "Left";
        case 0x52: return "Up";
        case 0x51: return "Down";
        default: return "?";
    }
}

static void describeAction(const Action &a, char *out, size_t len)
{
    switch (a.type) {
        case ACT_CONSUMER:
            switch (a.code) {
                case 0x00CD: snprintf(out, len, "Play/Pause"); return;
                case 0x00E2: snprintf(out, len, "Mute"); return;
                case 0x00E9: snprintf(out, len, "Vol+"); return;
                case 0x00EA: snprintf(out, len, "Vol-"); return;
                case 0x00B5: snprintf(out, len, "Next"); return;
                case 0x00B6: snprintf(out, len, "Prev"); return;
                case 0x006F: snprintf(out, len, "Bri+"); return;
                case 0x0070: snprintf(out, len, "Bri-"); return;
                default: snprintf(out, len, "Media"); return;
            }
        case ACT_LAYER_TOGGLE: snprintf(out, len, "L-toggle %d", (int)a.code + 1); return;
        case ACT_LAYER_MOMENTARY: snprintf(out, len, "L-mom %d", (int)a.code + 1); return;
        case ACT_LAYER_CYCLE: snprintf(out, len, "L-cycle"); return;
        case ACT_MOUSE_CLICK: snprintf(out, len, "Click"); return;
        case ACT_MOUSE_WHEEL: snprintf(out, len, "Wheel"); return;
        case ACT_ROTATE: snprintf(out, len, "Rotate"); return;
        case ACT_KEY: {
            char mods[24] = "";
            if (a.mods & MOD_LCTRL) strcat(mods, "Ctrl+");
            if (a.mods & MOD_LSHIFT) strcat(mods, "Shift+");
            if (a.mods & MOD_LALT) strcat(mods, "Alt+");
            if (a.mods & 0x08) strcat(mods, "Win+");
            snprintf(out, len, "%s%s", mods, keyName((uint8_t)(a.code & 0xFF)));
            return;
        }
        default: snprintf(out, len, "-"); return;
    }
}

static void sendCombinedReport()
{
    KeyReport r;
    r.modifiers = 0;
    r.reserved = 0;
    for (int i = 0; i < 6; i++) r.keys[i] = 0;
    int n = 0;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (!g_active[i].used || g_active[i].act.type != ACT_KEY) continue;
        r.modifiers |= g_active[i].act.mods;
        uint8_t k = (uint8_t)(g_active[i].act.code & 0xFF);
        if (k == 0) continue;
        bool dup = false;
        for (int j = 0; j < n; j++) if (r.keys[j] == k) dup = true;
        if (!dup && n < 6) r.keys[n++] = k;
    }
    Keyboard.sendReport(&r);
}

static void updateConsumer()
{
    uint16_t want = 0;
    uint32_t bestSeq = 0;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].act.type == ACT_CONSUMER && g_active[i].seq >= bestSeq) {
            bestSeq = g_active[i].seq;
            want = g_active[i].act.code;
        }
    }
    if (want != g_consumerCurrent) {
        if (want != 0) Consumer.press(want);
        else Consumer.release();
        g_consumerCurrent = want;
    }
}

// Mouse buttons come from two contributors: held ACT_MOUSE_CLICK
// actions (recomputed from g_active, like the keyboard report)
// and Joystick pushes in mouse-move mode (counted in
// g_mouseJoyCount). One shared mask goes to the device.
static uint8_t g_mouseActionButtons = 0;
static int g_mouseJoyCount = 0;
static uint8_t g_mouseSent = 0;
static void applyMouseButtons()
{
    uint8_t want = g_mouseActionButtons | (g_mouseJoyCount > 0 ? (uint8_t)MOUSE_LEFT : 0);
    if (want != g_mouseSent) {
        g_mouseSent = want;
        Mouse.buttons(want);
    }
}
static void updateMouseButtons()
{
    uint8_t m = 0;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].act.type == ACT_MOUSE_CLICK) {
            m |= (uint8_t)(g_active[i].act.code & 0xFF);
        }
    }
    g_mouseActionButtons = m;
    applyMouseButtons();
}

static void noteActivity();  // defined with the face display below

static void setBaseLayer(int layer)
{
    if (layer < 0 || layer >= NUM_LAYERS || layer == g_baseLayer) return;
    noteActivity();
    g_faceHappyUntilMs = millis() + 800;  // face smiles on layer change (mode 3)
    g_faceNameUntilMs = millis() + 3000;  // ... and captions the layer name
    g_baseLayer = layer;
    Serial.printf("[Layer] base -> %d (effective %d)\n", g_baseLayer + 1, effLayer() + 1);
    refreshIndicator();
}

// Highest layer the "cycle" operations may reach (config sysFlags
// bits 1-2, set on the config page). Toggle/momentary actions and
// the page's layer buttons are explicit choices and ignore it.
static int cycleMaxLayer() { return (g_cfg.sysFlags >> 1) & 3; }
static void cycleLayer()
{
    int next = g_baseLayer + 1;
    if (next > cycleMaxLayer()) next = 0;
    setBaseLayer(next);
}

static void noteActivity();  // defined with the face display below

static void rotateGlobalStep();  // defined with the display code (v0.5.0)

// Press (or re-press) a source with a resolved action. holdMs > 0 makes
// it a tap that auto releases after holdMs. smile = false for continuous
// controls (stick tilts, encoder turns): they move the 8x8 face's gaze
// instead of making it smile.
static void pressAction(int source, Action a, unsigned long holdMs = 0, bool smile = true)
{
    noteActivity();
    // Any button/click press smiles, assigned or not: a layer
    // with no assignments at all still works as a face-play layer.
    if (smile && millis() + 600 > g_smileUntilMs) g_smileUntilMs = millis() + 600;
    if (a.type == ACT_NONE) return;
    if (a.type == ACT_LAYER_TOGGLE) {
        int target = (int)a.code;
        setBaseLayer((g_baseLayer == target) ? 0 : target);
        return;  // fires on press only; nothing is held
    }
    if (a.type == ACT_LAYER_CYCLE) {
        cycleLayer();
        return;
    }
    if (a.type == ACT_ROTATE) {
        rotateGlobalStep();
        return;  // fires on press only; nothing is held
    }
    if (a.type == ACT_MOUSE_WHEEL) {
        Mouse.move(0, 0, (int8_t)(a.code & 0xFF));
        return;  // fires on press only; nothing is held
    }
    int slot = -1;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].source == source) { slot = i; break; }
    }
    if (slot < 0) {
        for (int i = 0; i < MAX_ACTIVE; i++) {
            if (!g_active[i].used) { slot = i; break; }
        }
    }
    if (slot < 0) return;
    g_active[slot].used = true;
    g_active[slot].source = source;
    g_active[slot].act = a;
    g_active[slot].releaseAt = (holdMs > 0) ? (millis() + holdMs) : 0;
    g_active[slot].seq = ++g_seqCounter;
    if (a.type == ACT_LAYER_MOMENTARY) {
        g_momentaryLayer = (int)a.code;
        g_momentarySource = source;
        Serial.printf("[Layer] momentary -> %d\n", g_momentaryLayer + 1);
        refreshIndicator();
    }
    describeAction(a, g_lastSent, sizeof(g_lastSent));
    Serial.printf("[HID] send %s\n", g_lastSent);
    g_displayDirty = true;
    sendCombinedReport();
    updateConsumer();
    updateMouseButtons();
}

static void releaseSource(int source)
{
    noteActivity();
    bool changed = false;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].source == source) {
            g_active[i].used = false;
            changed = true;
        }
    }
    if (g_momentarySource == source) {
        g_momentaryLayer = -1;
        g_momentarySource = -1;
        Serial.println("[Layer] momentary cleared");
        refreshIndicator();
    }
    if (changed) {
        sendCombinedReport();
        updateConsumer();
        updateMouseButtons();
    }
}

static void serviceTaps()
{
    unsigned long now = millis();
    bool changed = false;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].releaseAt != 0 && now >= g_active[i].releaseAt) {
            if (g_momentarySource == g_active[i].source) {
                g_momentaryLayer = -1;
                g_momentarySource = -1;
                refreshIndicator();
            }
            g_active[i].used = false;
            changed = true;
        }
    }
    if (changed) {
        sendCombinedReport();
        updateConsumer();
        updateMouseButtons();
    }
}

// ------------------------------------------------- factory defaults
// Used while no user configuration is saved (userConfigured == 0).
// kind: 0=body (BtnA), 1=Chain Key, 2=Encoder, 3=Joystick, 6=Angle.
// sub: key order on the bus (Chain Key only). ev: config event number.
static Action factoryDefault(int layer, int kind, int sub, int ev)
{
    Action a;
    auto key = [&](uint8_t mods, uint8_t kc) { a.type = ACT_KEY; a.mods = mods; a.code = kc; };
    auto cons = [&](uint16_t usage) { a.type = ACT_CONSUMER; a.code = usage; };
    if (layer == 0) {
        if (kind == 0) {  // BtnA keeps the Step 2 behaviour
            cons(0x00CD);                                                // Play/Pause
        } else if (kind == 1) {  // Chain Key: C, D, E... in enumeration order
            uint8_t kc = (uint8_t)(0x06 + sub);
            if (kc > 0x1D) kc = 0x1D;
            key(0, kc);
        } else if (kind == 2) {  // Encoder
            if (ev == 1) key(MOD_LCTRL, 0x2B);                           // Ctrl+Tab
            else if (ev == 2) key(MOD_LCTRL | MOD_LSHIFT, 0x2B);         // Ctrl+Shift+Tab
            else if (ev == 0) { a.type = ACT_LAYER_CYCLE; }
        } else if (kind == 3) {  // Joystick
            if (ev == 1) key(0, 0x4B);                                   // PgUp
            else if (ev == 2) key(0, 0x4E);                              // PgDn
            else if (ev == 3) key(MOD_LALT, 0x50);                       // Alt+Left
            else if (ev == 4) key(MOD_LALT, 0x4F);                       // Alt+Right
            else if (ev == 0) { a.type = ACT_LAYER_TOGGLE; a.code = 1; } // -> layer 2
        }
    } else if (layer == 1) {
        if (kind == 0) {  // BtnA
            cons(0x00E2);                                                // Mute
        } else if (kind == 2) {
            if (ev == 1) cons(0x00E9);                                   // Volume +
            else if (ev == 2) cons(0x00EA);                              // Volume -
            else if (ev == 0) { a.type = ACT_LAYER_CYCLE; }
        } else if (kind == 3) {
            if (ev == 1) cons(0x006F);                                   // Brightness +
            else if (ev == 2) cons(0x0070);                              // Brightness -
            else if (ev == 3) cons(0x00B6);                              // Previous track
            else if (ev == 4) cons(0x00B5);                              // Next track
            else if (ev == 0) { a.type = ACT_LAYER_TOGGLE; a.code = 0; } // -> layer 1
        }
    } else {  // layers 3 and 4: only the way back / forward
        if (kind == 2 && ev == 0) { a.type = ACT_LAYER_CYCLE; }
        if (kind == 3 && ev == 0) { a.type = ACT_LAYER_TOGGLE; a.code = 0; }
    }
    return a;
}

// ------------------------------------------------------------ Chain bus
static Chain g_chain;
static device_info_t g_infos[MAX_DEVICES];
static device_list_t g_list;

static const int SRC_BODY = 1;
// Chain source id: 1000 + devIndex*20 + config event
static int chainSource(int devIdx, int ev) { return 1000 + devIdx * 20 + ev; }
// Config event numbers (same order as Kagiya):
//   Key: 0=press | Encoder: 0=push, 1=CW, 2=CCW
//   Joystick: 0=push, 1=up, 2=down, 3=left, 4=right

struct DevState {
    uint16_t id = 0;
    chain_device_type_t type = CHAIN_UNKNOWN_TYPE_CODE;
    uint8_t uid[12] = {0};
    bool uidOk = false;
    int unitIdx = -1;  // index into g_cfg.units, -1 = unregistered
    int keyOrder = -1;  // order among Chain Keys (for C, D, E...)
    bool btnPressed = false;
    int joyDirX = 0;  // active Joystick X direction event (3=left, 4=right, 0=none)
    int joyDirY = 0;  // active Joystick Y direction event (1=up, 2=down, 0=none)
    int joyRot = 0;     // resolved orientation for a Joystick (0/90/180/270)
    bool mouseHeld = false;  // this Joystick is holding the left mouse button
    unsigned long mouseRelMs = 0;  // mouse mode: click release pending (grace timer)
    float mouseAccX = 0, mouseAccY = 0;  // fractional pointer movement
    unsigned long mouseLastMs = 0;
    int angleRole = 0;  // Chain Angle role: 0=none, 1=dimmer, 2=layer select
    int angleZone = -1; // layer-select zone, -1 = not yet read
    int32_t encTotal = 0;
    int8_t joyX = 0, joyY = 0;
    uint16_t angleAdc = 0;
    bool hasValue = false;
    // Encoder push double-click (v0.4.4, ported from Kagiya v0.17.0):
    // while encPend is set, a push is waiting out the double-click
    // window before its single-push action fires (only used when a
    // double-click action is assigned in the current layer).
    bool encPend = false;
    bool encPendFired = false;  // pending single fired while still held
    bool encDblActive = false;  // double-click action fired, until release
    unsigned long encPendMs = 0;
    Action encPendSingle;       // actions captured at the first press
    Action encPendDouble;
    // 8x8 display state (RGB/Mono face, v0.5.0):
    // dispKind 0 = stale/nothing, 1 = layer digit, 2 = face
    int dispKind = 0;
    int dispLayer = -1;
    uint8_t facePrev[8] = {0};
    uint32_t faceVer = 0;
};
static DevState g_devs[MAX_DEVICES];
static int g_count = 0;
static unsigned long g_lastJoyLogMs = 0;
static unsigned long g_lastAngleLogMs = 0;

static const char *typeName(chain_device_type_t t)
{
    switch (t) {
        case CHAIN_KEY_TYPE_CODE: return "Key";
        case CHAIN_ENCODER_TYPE_CODE: return "Encoder";
        case CHAIN_JOYSTICK_TYPE_CODE: return "Joystick";
        case CHAIN_MONO_TYPE_CODE: return "Mono";
        case CHAIN_RGB_TYPE_CODE: return "RGB";
        case CHAIN_ANGLE_TYPE_CODE: return "Angle";
        case CHAIN_TOF_TYPE_CODE: return "ToF";
        case CHAIN_SWITCH_TYPE_CODE: return "Switch";
        default: return "Unknown";
    }
}

// Input units (they get button polling and a status LED).
static bool isSupported(chain_device_type_t t)
{
    return t == CHAIN_KEY_TYPE_CODE || t == CHAIN_ENCODER_TYPE_CODE ||
           t == CHAIN_JOYSTICK_TYPE_CODE || t == CHAIN_ANGLE_TYPE_CODE;
}

// Display units (Chain Mono / RGB): they show the layer number and
// take config entries for their orientation only.
static bool isDisplay(chain_device_type_t t)
{
    return t == CHAIN_MONO_TYPE_CODE || t == CHAIN_RGB_TYPE_CODE;
}

static int kindOf(chain_device_type_t t)
{
    if (t == CHAIN_KEY_TYPE_CODE) return 1;
    if (t == CHAIN_ENCODER_TYPE_CODE) return 2;
    if (t == CHAIN_JOYSTICK_TYPE_CODE) return 3;
    if (t == CHAIN_MONO_TYPE_CODE) return 4;
    if (t == CHAIN_RGB_TYPE_CODE) return 5;
    if (t == CHAIN_ANGLE_TYPE_CODE) return 6;
    return -1;
}

// The stored orientation is a relative rotation from the standard
// mounting (clockwise as seen by the viewer). Single bus, so no
// bus compensation; the whole-setup rotation is always added.
static int resolveRotation(int unitIdx)
{
    int extra = (unitIdx >= 0) ? (g_cfg.units[unitIdx].flags & 0x03) * 90 : 0;
    return (extra + g_globalRot * 90) % 360;
}

// Resolve the action for a device event in the effective layer.
// Registered units (matched by UID) use their table; everything else
// uses the factory defaults.
static Action resolveDevAction(const DevState &dev, int ev)
{
    int layer = effLayer();
    int kind = kindOf(dev.type);
    if (g_cfg.userConfigured && dev.unitIdx >= 0) {
        return g_cfg.units[dev.unitIdx].actions[layer][ev];
    }
    int sub = (kind == 1) ? dev.keyOrder : 0;
    return factoryDefault(layer, kind, sub, ev);
}

static Action resolveBodyAction()
{
    int layer = effLayer();
    if (g_cfg.userConfigured) return g_cfg.body[layer][0];
    return factoryDefault(layer, 0, 0, 0);
}

// Re-match connected devices against the (possibly new) config table.
static void refreshUnitIndexes()
{
    for (int i = 0; i < g_count; i++) {
        DevState &dev = g_devs[i];
        dev.unitIdx = dev.uidOk ? findUnit(g_cfg, dev.uid) : -1;
        dev.joyRot = resolveRotation(dev.unitIdx);
        dev.angleRole = (dev.unitIdx >= 0) ? ((g_cfg.units[dev.unitIdx].flags >> 3) & 3) : 0;
    }
}

// ---- Live preview (PREVIEW command) --------------------------------
// Hardware-only overrides for the body rotation and the brightness
// values, so the config page can show the effect before anything is
// written. g_cfg (and NVS) always keep the saved values; the eff*()
// getters below are the single place that chooses. A preview ends
// on COMMIT, DEFAULTS, an explicit clear, or reboot.
static bool g_prevRotOn = false;
static uint8_t g_prevRot = 0;
static bool g_prevLedOn = false;
static uint8_t g_prevLedIdle = 0, g_prevLedPress = 0, g_prevBodyBri = 0;
static bool g_prevFaceOn = false;
static uint8_t g_prevFaceMode = 0;
// The whole-setup rotation rides on top of the body rotation,
// same as it does for the units (v0.5.1).
static uint8_t effBodyRot()
{
    return (uint8_t)(((g_prevRotOn ? g_prevRot : g_cfg.bodyRot) + g_globalRot) & 3);
}
static uint8_t effLedIdle() { return g_prevLedOn ? g_prevLedIdle : g_cfg.ledDevIdle; }
static uint8_t effLedPress() { return g_prevLedOn ? g_prevLedPress : g_cfg.ledDevPress; }
static uint8_t effBodyBri() { return g_prevLedOn ? g_prevBodyBri : g_cfg.bodyBri; }

static void setDeviceLed(DevState &dev, bool bright)
{
    uint8_t v = scaleBri(bright ? effLedPress() : effLedIdle());
    uint8_t rgb[3] = {v, v, v};
    uint8_t op = 0;
    g_chain.setRGBValue(dev.id, 0, 1, rgb, 3, &op);
}

// Layer indicator: the screen redraws in the main loop (dirty
// flag); the Lite's LED is driven directly here.
static void refreshIndicator()
{
    g_displayDirty = true;
    if (g_isLite) {
        const uint8_t *c = LAYER_COLORS[effLayer()];
        int level = scaleBri(effBodyBri());
        g_liteLed.setPixelColor(0, g_liteLed.Color((uint8_t)(c[0] * level / 255),
                                                   (uint8_t)(c[1] * level / 255),
                                                   (uint8_t)(c[2] * level / 255)));
        g_liteLed.show();
    }
}

// Apply the "body brightness" byte to the hardware.
static void applyBodyBrightness()
{
    if (g_hasDisplay) {
        M5.Display.setBrightness(effBodyBri());
    }
    refreshIndicator();
}

// Apply the body orientation. bodyRot counts clockwise 90-degree
// steps of the BODY from its standard mounting (USB connector on
// the left), in the same rotational direction as the unit
// orientation; the screen counter-rotates so the picture stays
// upright. The standard mounting itself needs setRotation(3),
// hence setRotation = (3 + bodyRot) & 3: 0deg -> 3, 90 -> 0,
// 180 -> 1, 270 -> 2 (hardware-verified). No effect on the Lite.
static void applyBodyRotation()
{
    if (g_hasDisplay) {
        M5.Display.setRotation((3 + (effBodyRot() & 3)) & 3);
    }
    g_displayDirty = true;
}

// Push the current (possibly previewed) brightness out to every
// unit LED.
static void refreshAllUnitLeds()
{
    for (int i = 0; i < g_count; i++) {
        if (isSupported(g_devs[i].type)) setDeviceLed(g_devs[i], g_devs[i].btnPressed);
    }
}

static void reinitDisplays();  // defined with the display units below

// Drop any live preview and re-apply the saved config to the
// hardware (rotation, brightness, unit LEDs, unit orientations).
static void clearPreview()
{
    g_prevRotOn = false;
    g_prevLedOn = false;
    g_prevFaceOn = false;
    applyBodyRotation();
    applyBodyBrightness();
    refreshAllUnitLeds();
    for (int i = 0; i < g_count; i++) {
        g_devs[i].joyRot = resolveRotation(g_devs[i].unitIdx);
    }
    reinitDisplays();
}

// ------------------------------------------------------------ face display
// A Stack-chan-style face on the body screen while the keyboard is
// idle (display models only). Mode lives in config sysFlags bits
// 4-5: 0 = off, 1 = show after 60 s without input, 2 = face +
// value display (input peeks the status screen for 3 s), 3 =
// always face (no status screen; the face reacts to input
// instead). The page can preview the mode via CMD_PREVIEW bit2
// without saving.
static unsigned long g_lastActivityMs = 0;
static unsigned long g_statusPeekUntilMs = 0;

static int cfgFaceMode() { return (g_cfg.sysFlags >> 4) & 3; }
static int effFaceMode() { return g_prevFaceOn ? g_prevFaceMode : cfgFaceMode(); }

static void noteActivity()
{
    g_lastActivityMs = millis();
    if (effFaceMode() == 2) g_statusPeekUntilMs = g_lastActivityMs + 3000;
    g_displayDirty = true;
}

static bool faceVisible()
{
    int m = effFaceMode();
    if (m == 0) return false;
    if (m == 3) return true;
    if (m == 2) return millis() >= g_statusPeekUntilMs;
    if (g_prevFaceOn) return true;  // preview of idle mode: show now
    return millis() - g_lastActivityMs >= 60000UL;
}

// -------------------------------------------------- display units
// Chain Mono / RGB units show the effective layer number. RGB uses
// the layer colour (same palette as the body display / Lite LED).
// Ported from Kagiya, minus the bus compensation (single bus here)
// and minus Puzzle (out of scope on ATOMS3).
static uint16_t layerColor565(int layer)
{
    const uint8_t *c = LAYER_COLORS[layer];
    return (uint16_t)(((c[0] & 0xF8) << 8) | ((c[1] & 0xFC) << 3) | (c[2] >> 3));
}

// Chain Mono brightness is 8 coarse levels; map the configured
// level's percent through the master dimmer scale to the nearest
// level at or below the target (same table as Kagiya).
static const uint8_t MONO_LEVEL_PCT[8] = {0, 3, 6, 13, 25, 44, 69, 97};
static mono_brightness_level_t scaledMonoLevel()
{
    int target = MONO_LEVEL_PCT[g_disp.mono] * g_briPct / 100;
    int lvl = 0;
    for (int i = 0; i < 8; i++) {
        if (MONO_LEVEL_PCT[i] <= target) lvl = i;
    }
    return (mono_brightness_level_t)lvl;
}

static void pushLayerDigit(DevState &dev)
{
    char digit = (char)('1' + effLayer());
    // The 5-wide glyph cell drawn at x=1 centres at dot 3, left of
    // the matrix centre; base x=2 centres all digits. '1' uses only
    // the left 3 columns of its cell, so it gets one extra dot.
    // (Calibration carried over from Kagiya.)
    uint8_t x = (digit == '1') ? 3 : 2;
    uint8_t op = 0;
    if (dev.type == CHAIN_MONO_TYPE_CODE) {
        g_chain.setMonoPrintChar(dev.id, digit, x, 1, &op);
    } else if (dev.type == CHAIN_RGB_TYPE_CODE) {
        g_chain.setRGBPrintChar(dev.id, digit, x, 1, layerColor565(effLayer()), &op);
    }
}

// -------------------------------------------------- 8x8 face (v0.5.0)
// Stack-chan face on the Chain RGB / Mono 8x8 matrix, ported
// from Kagiya v0.15.0 (design: Kagiya's DESIGN_FACE8x8.md). The
// face is drawn in the layer colour (Mono is just on/off). For
// 2 s after a layer change the layer digit takes over, then the
// face returns, smiling for a moment. The face blinks (eyes gone
// for ~130 ms only, so it never reads as a floating mouth),
// glances around, and smiles on key presses and at random.
// A frame is 8 rows; bit x of row y is the pixel at (x, y).
static uint8_t g_faceRows[8] = {0};
static uint32_t g_faceVer = 0;            // bumps when the frame changes
static unsigned long g_digitUntilMs = 0;  // layer digit shown until this time
static unsigned long g_blinkUntilMs = 0;
static unsigned long g_nextBlinkMs = 0;
static unsigned long g_nextGazeMs = 0;
static unsigned long g_gazeUntilMs = 0;
static int g_gazeX = 0, g_gazeY = 0;
static unsigned long g_nextSmileMs = 0;
static int g_inputGazeX = 0, g_inputGazeY = 0;  // gaze override from input devices
static unsigned long g_inputGazeUntilMs = 0;
static uint32_t g_rngState = 0x2545;

static uint32_t faceRnd(uint32_t n)
{
    g_rngState = g_rngState * 1103515245UL + 12345UL;
    return (g_rngState >> 16) % n;
}

static void buildFaceFrame()
{
    unsigned long now = millis();
    if (g_nextBlinkMs == 0) {  // first run: stagger the timers
        g_nextBlinkMs = now + 1800;
        g_nextGazeMs = now + 1200;
        g_nextSmileMs = now + 9000;
    }
    if ((long)(now - g_nextBlinkMs) >= 0) {
        g_blinkUntilMs = now + 130;
        g_nextBlinkMs = now + 2400 + faceRnd(2600);
    }
    if ((long)(now - g_nextGazeMs) >= 0) {
        static const int8_t DIRS[5][2] = {{0, 0}, {1, 0}, {-1, 0}, {0, -1}, {0, 1}};
        int pick = (faceRnd(10) < 5) ? 0 : 1 + (int)faceRnd(4);
        g_gazeX = DIRS[pick][0];
        g_gazeY = DIRS[pick][1];
        g_gazeUntilMs = now + 900 + faceRnd(900);
        g_nextGazeMs = g_gazeUntilMs + 500 + faceRnd(1400);
    }
    if ((long)(now - g_nextSmileMs) >= 0) {
        if (now + 800 > g_smileUntilMs) g_smileUntilMs = now + 800;
        g_nextSmileMs = now + 8000 + faceRnd(9000);
    }
    bool inputGaze = (long)(g_inputGazeUntilMs - now) > 0;
    int gx, gy;
    if (inputGaze) {
        gx = g_inputGazeX;
        gy = g_inputGazeY;
    } else {
        bool gazing = (long)(g_gazeUntilMs - now) > 0;
        gx = gazing ? g_gazeX : 0;
        gy = gazing ? g_gazeY : 0;
    }
    bool blinking = !inputGaze && (long)(g_blinkUntilMs - now) > 0;
    bool smiling = (long)(g_smileUntilMs - now) > 0;
    uint8_t rows[8] = {0};
    if (!blinking) {
        rows[3 + gy] |= (uint8_t)((1 << (2 + gx)) | (1 << (5 + gx)));
    }
    // Looking down puts the eyes one row above the mouth; drop
    // the mouth a dot as well so the two never merge (plan C).
    int mouthDy = (gy > 0) ? 1 : 0;
    if (smiling) {
        // mouth corners stay at the mouth row, the middle dips one more
        rows[5 + mouthDy] |= (uint8_t)((1 << 2) | (1 << 5));
        rows[6 + mouthDy] |= (uint8_t)((1 << 3) | (1 << 4));
    } else {
        rows[5 + mouthDy] |= 0x3C;  // mouth: x=2..5 (one row lower when looking down)
    }
    if (memcmp(rows, g_faceRows, 8) != 0) {
        memcpy(g_faceRows, rows, 8);
        g_faceVer++;
    }
}

// Draw the current face frame on a display unit, writing only
// the pixels that changed (after a clear, when the unit shows
// something else or the layer colour changed).
static void pushFaceFrame(DevState &dev)
{
    uint8_t op = 0;
    if (dev.dispKind != 2 || dev.dispLayer != effLayer()) {
        if (dev.type == CHAIN_MONO_TYPE_CODE) g_chain.setMonoClear(dev.id, &op);
        else g_chain.setRGBClear(dev.id, &op);
        memset(dev.facePrev, 0, sizeof(dev.facePrev));
    }
    uint16_t col = layerColor565(effLayer());
    for (int y = 0; y < 8; y++) {
        uint8_t diff = (uint8_t)(g_faceRows[y] ^ dev.facePrev[y]);
        for (int x = 0; x < 8; x++) {
            if (!((diff >> x) & 1)) continue;
            bool on = (g_faceRows[y] >> x) & 1;
            if (dev.type == CHAIN_MONO_TYPE_CODE) {
                g_chain.setMonoPixel(dev.id, (uint8_t)x, (uint8_t)y, on, &op);
            } else {
                g_chain.setRGBPixel(dev.id, (uint8_t)x, (uint8_t)y, on ? col : 0, &op);
            }
        }
    }
    memcpy(dev.facePrev, g_faceRows, sizeof(dev.facePrev));
    dev.dispKind = 2;
    dev.dispLayer = effLayer();
    dev.faceVer = g_faceVer;
}

static void pushDigitNow(DevState &dev)
{
    uint8_t op = 0;
    if (dev.type == CHAIN_MONO_TYPE_CODE) g_chain.setMonoClear(dev.id, &op);
    else g_chain.setRGBClear(dev.id, &op);
    pushLayerDigit(dev);
    dev.dispKind = 1;
    dev.dispLayer = effLayer();
}

// Show on one display unit what should be on it right now: the
// layer digit during the 2 s window after a layer change, the
// face otherwise. No bus traffic when already up to date.
static void refreshDisplay(DevState &dev)
{
    if ((long)(g_digitUntilMs - millis()) > 0) {
        if (dev.dispKind != 1 || dev.dispLayer != effLayer()) pushDigitNow(dev);
    } else {
        if (dev.dispKind != 2 || dev.faceVer != g_faceVer || dev.dispLayer != effLayer()) {
            pushFaceFrame(dev);
        }
    }
}

static int g_displayLayer = -1;  // layer the digit window last fired for

static void updateDisplays()
{
    int layer = effLayer();
    if (layer == g_displayLayer) return;
    g_displayLayer = layer;
    // Show the digit for 2 s; the face then returns, smiling.
    g_digitUntilMs = millis() + 2000;
    if (g_digitUntilMs + 800 > g_smileUntilMs) g_smileUntilMs = g_digitUntilMs + 800;
    // the drawing itself happens in serviceDisplays()
}

// Advance the face animation and push any display whose content
// is stale (digit window transitions, blinks, gaze, smiles).
static void serviceDisplays()
{
    buildFaceFrame();
    for (int i = 0; i < g_count; i++) {
        if (isDisplay(g_devs[i].type)) refreshDisplay(g_devs[i]);
    }
}

// Set up a display unit found at enumeration. The content
// (digit window or face) is drawn by serviceDisplays().
static void initDisplay(DevState &dev)
{
    uint8_t op = 0;
    int rot = resolveRotation(dev.unitIdx);
    if (dev.type == CHAIN_MONO_TYPE_CODE) {
        g_chain.setMonoMode(dev.id, MONO_PIXEL_MODE, &op);
        g_chain.setMonoBrightness(dev.id, scaledMonoLevel(), &op);
        g_chain.setMonoRotation(dev.id, (mono_rotation_t)(rot / 90), &op);
    } else if (dev.type == CHAIN_RGB_TYPE_CODE) {
        g_chain.setRGBMode(dev.id, RGB_PIXEL_MODE, &op);
        g_chain.setRGBBrightness(dev.id, (uint8_t)(g_disp.rgb * g_briPct / 100), &op);
        g_chain.setRGBRotation(dev.id, (rgb_rotation_t)(rot / 90), &op);
    }
    dev.dispKind = 0;  // force a redraw on the next service pass
}

// Re-send mode/brightness/rotation to all connected displays.
// Needed when a committed config changes their orientation: the
// device-side rotation is otherwise only set at enumeration.
static void reinitDisplays()
{
    for (int i = 0; i < g_count; i++) {
        if (isDisplay(g_devs[i].type)) initDisplay(g_devs[i]);
    }
}

// Brightness only (dimmer moves, DISP_SET): device-side setting,
// the pixels themselves do not need a redraw.
static void applyDispBrightness()
{
    for (int i = 0; i < g_count; i++) {
        DevState &dev = g_devs[i];
        uint8_t op = 0;
        if (dev.type == CHAIN_RGB_TYPE_CODE) {
            g_chain.setRGBBrightness(dev.id, (uint8_t)(g_disp.rgb * g_briPct / 100), &op);
        } else if (dev.type == CHAIN_MONO_TYPE_CODE) {
            g_chain.setMonoBrightness(dev.id, scaledMonoLevel(), &op);
        }
    }
}

// Set the whole-setup rotation (quarter turns), save it with the
// display settings and re-apply it everywhere: display devices
// get the new rotation, Joystick direction rotations are
// re-resolved and the Angle layer knob re-derives its zone
// silently (no layer change).
static void setGlobalRotation(int rot)
{
    g_globalRot = rot & 3;
    g_disp.globalRot = (uint8_t)g_globalRot;
    dispSettingsSave();
    for (int i = 0; i < g_count; i++) {
        DevState &dev = g_devs[i];
        if (dev.type == CHAIN_JOYSTICK_TYPE_CODE) dev.joyRot = resolveRotation(dev.unitIdx);
        if (dev.type == CHAIN_ANGLE_TYPE_CODE) dev.angleZone = -1;
    }
    reinitDisplays();
    applyBodyRotation();  // body screen rotates along (v0.5.1)
    Serial.printf("[Rotate] global rotation -> %d deg\n", g_globalRot * 90);
}

static void rotateGlobalStep() { setGlobalRotation((g_globalRot + 1) & 3); }

// The master dimmer scale changed: push it out to every LED.
static void applyDimmer()
{
    refreshIndicator();
    refreshAllUnitLeds();
    applyDispBrightness();
}

static void releaseChainSources()
{
    // a Joystick unplugged mid-hold must not leave the mouse
    // button stuck down
    for (int i = 0; i < g_count; i++) {
        DevState &dev = g_devs[i];
        if (dev.mouseHeld) {
            dev.mouseHeld = false;
            if (g_mouseJoyCount > 0) g_mouseJoyCount--;
        }
        dev.mouseRelMs = 0;
        dev.encPend = false;  // a pending double-click wait dies with the bus
        dev.encPendFired = false;
        dev.encDblActive = false;
    }
    applyMouseButtons();
    bool changed = false;
    for (int i = 0; i < MAX_ACTIVE; i++) {
        if (g_active[i].used && g_active[i].source >= 1000) {
            if (g_momentarySource == g_active[i].source) {
                g_momentaryLayer = -1;
                g_momentarySource = -1;
                refreshIndicator();
            }
            g_active[i].used = false;
            changed = true;
        }
    }
    if (changed) {
        sendCombinedReport();
        updateConsumer();
        updateMouseButtons();
    }
}

static void enumerateBus()
{
    releaseChainSources();
    g_count = 0;
    g_list.count = 0;
    g_list.devices = g_infos;

    if (!g_chain.isDeviceConnected()) {
        Serial.println("[Chain] no device connected");
        g_displayDirty = true;
        return;
    }
    uint16_t num = 0;
    if (g_chain.getDeviceNum(&num) != CHAIN_OK || num == 0) {
        Serial.println("[Chain] getDeviceNum failed / 0");
        g_displayDirty = true;
        return;
    }
    if (num > MAX_DEVICES) num = MAX_DEVICES;
    g_list.count = num;
    if (!g_chain.getDeviceList(&g_list)) {
        Serial.println("[Chain] getDeviceList failed");
        g_displayDirty = true;
        return;
    }
    g_count = num;
    Serial.printf("[Chain] %d device(s) found\n", g_count);
    int keyOrder = 0;
    for (int i = 0; i < g_count; i++) {
        DevState &dev = g_devs[i];
        dev = DevState();
        dev.id = g_infos[i].id;
        dev.type = g_infos[i].device_type;
        dev.keyOrder = (dev.type == CHAIN_KEY_TYPE_CODE) ? keyOrder++ : -1;
        if (isSupported(dev.type) || isDisplay(dev.type)) {
            uint8_t op = 0;
            if (g_chain.getUID(dev.id, UID_TYPE_12_BYTE, dev.uid, 12, &op, 200) == CHAIN_OK &&
                op == 1) {
                dev.uidOk = true;
            }
        }
        dev.unitIdx = dev.uidOk ? findUnit(g_cfg, dev.uid) : -1;
        dev.joyRot = resolveRotation(dev.unitIdx);
        dev.angleRole = (dev.unitIdx >= 0) ? ((g_cfg.units[dev.unitIdx].flags >> 3) & 3) : 0;
        if (dev.uidOk) {
            char hex[25];
            for (int k = 0; k < 12; k++) sprintf(hex + k * 2, "%02X", dev.uid[k]);
            Serial.printf("[Chain] #%d id=%d type=%s uid=%s tag=-%02X%02X%02X%s\n", i, dev.id,
                          typeName(dev.type), hex, dev.uid[9], dev.uid[10], dev.uid[11],
                          dev.unitIdx >= 0 ? " (registered)" : "");
        } else {
            Serial.printf("[Chain] #%d id=%d type=%s%s\n", i, dev.id, typeName(dev.type),
                          (isSupported(dev.type) || isDisplay(dev.type)) ? " (UID read failed)" : " (not supported here)");
        }
        if (isSupported(dev.type)) {
            uint8_t op = 0;
            g_chain.setRGBLight(dev.id, 50, &op);
            setDeviceLed(dev, false);
            // Pause the unit's own click detection (its LED fade
            // overlay bypasses host brightness settings); button
            // state is polled as a raw pin level instead. The mode
            // is RAM-only in the unit, so send it every time.
            uint8_t mop = 0;
            if (dev.type == CHAIN_KEY_TYPE_CODE) {
                g_chain.setKeyButtonMode(dev.id, CHAIN_BUTTON_NONE_REPORT_MODE, &mop);
            } else if (dev.type == CHAIN_ENCODER_TYPE_CODE) {
                g_chain.setEncoderButtonMode(dev.id, CHAIN_BUTTON_NONE_REPORT_MODE, &mop);
            } else if (dev.type == CHAIN_JOYSTICK_TYPE_CODE) {
                g_chain.setJoystickButtonMode(dev.id, CHAIN_BUTTON_NONE_REPORT_MODE, &mop);
            }
        }
        if (isDisplay(dev.type)) initDisplay(dev);
    }
    g_displayLayer = effLayer();
    g_displayDirty = true;
}

// ------------------------------------------------------------- polling
static void pollKey(int devIdx)
{
    DevState &dev = g_devs[devIdx];
    uint8_t st = 0;
    if (g_chain.getKeyButtonStatus(dev.id, &st, 50) != CHAIN_OK) return;
    bool pressed = (st == BTN_PRESSED_LEVEL);
    if (pressed != dev.btnPressed) {
        dev.btnPressed = pressed;
        Serial.printf("[Chain] Key id=%d %s (raw=%d)\n", dev.id, pressed ? "DOWN" : "UP", st);
        if (pressed) pressAction(chainSource(devIdx, 0), resolveDevAction(dev, 0));
        else releaseSource(chainSource(devIdx, 0));
        setDeviceLed(dev, pressed);
        g_displayDirty = true;
    }
}

// Encoder push with double-click detection (v0.4.4, event 3;
// ported from Kagiya v0.17.0). When a double-click action is
// assigned in the current layer, a push waits out the window
// (300 ms): a second press inside it fires the double-click
// action instead of the single one, and the single action fires
// when the window ends (as a hold if the button is still down,
// as a tap if it was already released). With no double-click
// assignment the push fires immediately, exactly as before.
static const unsigned long ENC_DBLCLICK_MS = 300;

static void encPushDown(int devIdx)
{
    DevState &dev = g_devs[devIdx];
    if (dev.encPend) {
        dev.encPend = false;
        dev.encDblActive = true;
        pressAction(chainSource(devIdx, 3), dev.encPendDouble);
        Serial.printf("[Chain] Encoder id=%d double-click\n", dev.id);
        return;
    }
    Action single = resolveDevAction(dev, 0);
    Action dbl = resolveDevAction(dev, 3);
    if (dbl.type != ACT_NONE) {
        dev.encPend = true;
        dev.encPendFired = false;
        dev.encPendMs = millis();
        dev.encPendSingle = single;
        dev.encPendDouble = dbl;
    } else {
        pressAction(chainSource(devIdx, 0), single);
    }
}

static void encPushUp(int devIdx)
{
    DevState &dev = g_devs[devIdx];
    if (dev.encDblActive) {
        dev.encDblActive = false;
        releaseSource(chainSource(devIdx, 3));
    } else if (dev.encPendFired) {
        dev.encPendFired = false;
        releaseSource(chainSource(devIdx, 0));
    } else if (!dev.encPend) {
        releaseSource(chainSource(devIdx, 0));
    }
    // encPend && !encPendFired: still waiting; the single action
    // fires as a tap when the window ends (see pollEncoder).
}

static void pollEncoder(int devIdx)
{
    DevState &dev = g_devs[devIdx];
    int16_t inc = 0;
    if (g_chain.getEncoderIncValue(dev.id, &inc, 50) == CHAIN_OK && inc != 0) {
        dev.encTotal += inc;
        dev.hasValue = true;
        g_faceGlanceX = ((inc * ENC_CW_SIGN) > 0) ? 5 : -5;  // face glances toward the turn
        g_faceGlanceUntilMs = millis() + 400;
        g_inputGazeX = ((inc * ENC_CW_SIGN) > 0) ? 1 : -1;  // 8x8 face too
        g_inputGazeY = 0;
        g_inputGazeUntilMs = millis() + 350;
        Serial.printf("[Chain] Encoder id=%d inc=%d total=%ld\n", dev.id, inc, (long)dev.encTotal);
        int steps = abs((int)inc);
        if (steps > 4) steps = 4;
        int ev = ((inc * ENC_CW_SIGN) > 0) ? 1 : 2;
        for (int s = 0; s < steps; s++) {
            pressAction(chainSource(devIdx, ev), resolveDevAction(dev, ev), 60, false);
        }
        g_displayDirty = true;
    }
    uint8_t st = 0;
    if (g_chain.getEncoderButtonStatus(dev.id, &st, 50) == CHAIN_OK) {
        bool pressed = (st == BTN_PRESSED_LEVEL);
        if (pressed != dev.btnPressed) {
            dev.btnPressed = pressed;
            Serial.printf("[Chain] Encoder id=%d button %s (raw=%d)\n", dev.id,
                          pressed ? "DOWN" : "UP", st);
            if (pressed) encPushDown(devIdx);
            else encPushUp(devIdx);
            setDeviceLed(dev, pressed);
            g_displayDirty = true;
        }
    }
    if (dev.encPend && millis() - dev.encPendMs >= ENC_DBLCLICK_MS) {
        dev.encPend = false;
        if (dev.btnPressed) {
            dev.encPendFired = true;  // hold starts late; release pairs in encPushUp
            pressAction(chainSource(devIdx, 0), dev.encPendSingle);
        } else {
            pressAction(chainSource(devIdx, 0), dev.encPendSingle);
            releaseSource(chainSource(devIdx, 0));
        }
        g_displayDirty = true;
    }
}

static void pollJoystick(int devIdx)
{
    DevState &dev = g_devs[devIdx];
    // Mouse-move mode is per layer: the current effective
    // layer's bit in the unit's flags decides. Checked every
    // poll, so layer switches and config commits apply at once.
    bool mouseMode = (dev.unitIdx >= 0) &&
                     ((g_cfg.units[dev.unitIdx].flags & JOY_MOUSE_BIT[effLayer()]) != 0);
    if (!mouseMode && dev.mouseHeld) {
        // left mouse mode (layer switch / config change) while held
        dev.mouseHeld = false;
        dev.mouseRelMs = 0;
        if (g_mouseJoyCount > 0) g_mouseJoyCount--;
        applyMouseButtons();
    }
    if (mouseMode && dev.mouseHeld && dev.mouseRelMs != 0 &&
        millis() - dev.mouseRelMs >= 200 && !dev.btnPressed) {
        // The push really ended. The 200 ms grace bridges the
        // switch's mechanical dropouts while the stick is tilted,
        // which used to break drags halfway (Kagiya v0.15.0).
        dev.mouseHeld = false;
        dev.mouseRelMs = 0;
        if (g_mouseJoyCount > 0) g_mouseJoyCount--;
        applyMouseButtons();
    }
    int8_t x = 0, y = 0;
    if (g_chain.getJoystickMappedInt8Value(dev.id, &x, &y, 50) == CHAIN_OK) {
        // Rotate the stick vector by the unit's orientation (the
        // unit is mounted rotated by that much clockwise). Base
        // calibration (Kagiya v0.9.5): raw right = +x, raw up = +y.
        // The 90/270 transforms use the pairing confirmed on
        // Kagiya hardware in v0.14.0.
        if (dev.joyRot == 90) {
            int8_t t = x; x = (int8_t)(-y); y = t;
        } else if (dev.joyRot == 180) {
            x = (int8_t)(-x); y = (int8_t)(-y);
        } else if (dev.joyRot == 270) {
            int8_t t = x; x = y; y = (int8_t)(-t);
        }
        if (x != dev.joyX || y != dev.joyY) {
            dev.joyX = x;
            dev.joyY = y;
            dev.hasValue = true;
            g_displayDirty = true;
        }
        // Face gaze input, in screen terms (+x right, +y down).
        g_faceJoyX = (int)x * JOY_X_SIGN;
        g_faceJoyY = JOY_UP_IS_NEGATIVE ? (int)y : -(int)y;
        // 8x8 face gaze: axes judged independently, so a diagonal
        // tilt aims the eyes diagonally, while tilted past ~40%.
        if (abs(g_faceJoyX) > 50 || abs(g_faceJoyY) > 50) {
            g_inputGazeX = (abs(g_faceJoyX) > 50) ? ((g_faceJoyX > 0) ? 1 : -1) : 0;
            g_inputGazeY = (abs(g_faceJoyY) > 50) ? ((g_faceJoyY > 0) ? 1 : -1) : 0;
            g_inputGazeUntilMs = millis() + 300;
        }
        if ((abs(x) > 30 || abs(y) > 30) && millis() - g_lastJoyLogMs > 300) {
            g_lastJoyLogMs = millis();
            Serial.printf("[Chain] Joystick id=%d x=%d y=%d\n", dev.id, x, y);
        }
        if (mouseMode) {
            // Mouse-move mode: tilt is pointer velocity. The
            // orientation transform above has already been
            // applied, so x/y are in viewer terms here.
            unsigned long nowMs = millis();
            if (nowMs - dev.mouseLastMs >= 8) {
                dev.mouseLastMs = nowMs;
                int vx = (int)x * JOY_X_SIGN;                    // + = right
                int vy = JOY_UP_IS_NEGATIVE ? (int)y : -(int)y;  // screen: + = down
                auto axisStep = [](int v) -> float {
                    const int DZ = 18;
                    int a = abs(v);
                    if (a <= DZ) return 0.0f;
                    float f = (float)(a - DZ) / (float)(127 - DZ);  // 0..1
                    float sp = f * 1.8f + f * f * 16.8f;           // px per step (~1.2x curve, tuned on Kagiya)
                    return (v < 0) ? -sp : sp;
                };
                dev.mouseAccX += axisStep(vx);
                dev.mouseAccY += axisStep(vy);
                int mx = (int)dev.mouseAccX;
                int my = (int)dev.mouseAccY;
                if (mx != 0 || my != 0) {
                    dev.mouseAccX -= mx;
                    dev.mouseAccY -= my;
                    if (mx > 127) mx = 127; else if (mx < -127) mx = -127;
                    if (my > 127) my = 127; else if (my < -127) my = -127;
                    noteActivity();
                    Mouse.move((int8_t)mx, (int8_t)my);
                }
            }
        } else {
            // X and Y axes are judged independently, so a diagonal
            // tilt presses both directions at once (e.g. W+D for
            // diagonal movement in games). Config events for
            // directions are 1..4 (up/down/left/right).
            int ex = (int)x * JOY_X_SIGN;
            int dirX = 0, dirY = 0;
            if (ex >= JOY_THRESHOLD) dirX = 4;
            else if (ex <= -JOY_THRESHOLD) dirX = 3;
            bool up = JOY_UP_IS_NEGATIVE ? (y <= -JOY_THRESHOLD) : (y >= JOY_THRESHOLD);
            bool down = JOY_UP_IS_NEGATIVE ? (y >= JOY_THRESHOLD) : (y <= -JOY_THRESHOLD);
            if (up) dirY = 1;
            else if (down) dirY = 2;
            if (dirX != dev.joyDirX || dirY != dev.joyDirY) {
                if (dev.joyDirX != 0 && dev.joyDirX != dirX)
                    releaseSource(chainSource(devIdx, dev.joyDirX));
                if (dev.joyDirY != 0 && dev.joyDirY != dirY)
                    releaseSource(chainSource(devIdx, dev.joyDirY));
                if (dirX != 0 && dirX != dev.joyDirX)
                    pressAction(chainSource(devIdx, dirX), resolveDevAction(dev, dirX), 0, false);
                if (dirY != 0 && dirY != dev.joyDirY)
                    pressAction(chainSource(devIdx, dirY), resolveDevAction(dev, dirY), 0, false);
                Serial.printf("[Chain] Joystick id=%d dirX=%d dirY=%d\n", dev.id, dirX, dirY);
                dev.joyDirX = dirX;
                dev.joyDirY = dirY;
            }
        }
    }
    uint8_t st = 0;
    if (g_chain.getJoystickButtonStatus(dev.id, &st, 50) == CHAIN_OK) {
        bool pressed = (st == BTN_PRESSED_LEVEL);
        if (pressed != dev.btnPressed) {
            dev.btnPressed = pressed;
            Serial.printf("[Chain] Joystick id=%d button %s (raw=%d)\n", dev.id,
                          pressed ? "DOWN" : "UP", st);
            if (mouseMode) {
                // push = left mouse button (held = drag). A raw
                // release only starts the grace timer; the click
                // is dropped by the expiry check above if the
                // push does not come back within 200 ms.
                if (pressed) {
                    dev.mouseRelMs = 0;
                    if (!dev.mouseHeld) {
                        dev.mouseHeld = true;
                        g_mouseJoyCount++;
                        applyMouseButtons();
                        // a click smiles on the 8x8 face
                        if (millis() + 600 > g_smileUntilMs) g_smileUntilMs = millis() + 600;
                    }
                } else if (dev.mouseHeld && dev.mouseRelMs == 0) {
                    dev.mouseRelMs = millis();
                }
            }
            else if (pressed) pressAction(chainSource(devIdx, 0), resolveDevAction(dev, 0));
            else releaseSource(chainSource(devIdx, 0));
            setDeviceLed(dev, pressed);
            g_displayDirty = true;
        }
    }
}

// Lightweight Angle read for the on-screen value / log. The
// system roles (dimmer / layer select) are polled separately.
static void pollAngleValue(int devIdx)
{
    DevState &dev = g_devs[devIdx];
    uint16_t adc = 0;
    if (g_chain.getAngle12BitAdc(dev.id, &adc, 50) != CHAIN_OK) return;
    int diff = (int)adc - (int)dev.angleAdc;
    if (diff < 0) diff = -diff;
    if (!dev.hasValue || diff > 8) {
        dev.angleAdc = adc;
        dev.hasValue = true;
        g_displayDirty = true;
        if (millis() - g_lastAngleLogMs > 300) {
            g_lastAngleLogMs = millis();
            Serial.printf("[Chain] Angle id=%d adc=%u (%u%%)\n", dev.id, adc, adc * 100 / 4095);
        }
    }
}

// Poll the Chain Angle units that hold a system role (config
// flags bits 3-4): role 1 = brightness dimmer, role 2 = layer
// select. Both read the same absolute knob position; neither
// stores anything. Ported from Kagiya v0.14.x.
// - Dimmer: the position IS the scale; with no dimmer unit
//   connected the scale falls back to 100%.
// - Layer select: zones split the range 40:20:20:40 with
//   hysteresis. The first read only records the zone (the layer
//   still boots at 1); afterwards crossing into a new zone sets
//   the base layer, so key-based layer actions keep working.
static const uint16_t ANGLE_ZONE_BOUNDS[3] = {1365, 2048, 2730};
static const int ANGLE_ZONE_HYST = 120;
static unsigned long g_lastAnglePollMs = 0;
static void pollAngleRoles()
{
    int dDev = -1, lDev = -1;
    for (int i = 0; i < g_count; i++) {
        DevState &dev = g_devs[i];
        if (dev.type != CHAIN_ANGLE_TYPE_CODE) continue;
        if (dev.angleRole == 1 && dDev < 0) dDev = i;
        if (dev.angleRole == 2 && lDev < 0) lDev = i;
    }
    if (dDev < 0 && g_briPct != 100) {
        g_briPct = 100;
        applyDimmer();
        Serial.println("[Dimmer] unit gone -> scale 100%");
    }
    if (millis() - g_lastAnglePollMs < 30) return;
    g_lastAnglePollMs = millis();
    if (dDev >= 0) {
        DevState &dev = g_devs[dDev];
        uint16_t adc = 0;
        if (g_chain.getAngle12BitAdc(dev.id, &adc, 50) == CHAIN_OK) {
            int pct = (int)adc * 100 / 4095;
            if (pct <= 2) pct = 0;
            else if (pct >= 98) pct = 100;
            if (pct != g_briPct) {
                g_briPct = pct;
                noteActivity();
                applyDimmer();
                Serial.printf("[Dimmer] scale %d%%\n", pct);
            }
        }
    }
    if (lDev >= 0) {
        DevState &dev = g_devs[lDev];
        uint16_t adc = 0;
        if (g_chain.getAngle12BitAdc(dev.id, &adc, 50) == CHAIN_OK) {
            // The whole-setup rotation shifts the zone pattern by
            // the same quarter turns, so a remembered knob position
            // keeps its layer after the setup is rotated. This is
            // approximate (the knob travels ~280 deg, not a full
            // circle) and the sign is a best guess until it is
            // checked on hardware (same as Kagiya).
            int adcZ = g_globalRot ? ((int)adc + 4096 - g_globalRot * 1024) & 4095 : (int)adc;
            // Zone count follows the cycle limit: with fewer layers
            // in use the knob splits into that many zones (the ends
            // stay wider: L2 = 50%, L3 = 40:20:40, L4 = 40:20:20:40).
            static const uint16_t BOUNDS_L2[1] = {2048};
            static const uint16_t BOUNDS_L3[2] = {1638, 2458};
            int maxZ = cycleMaxLayer();
            const uint16_t *bounds = (maxZ == 1) ? BOUNDS_L2 : (maxZ == 2) ? BOUNDS_L3 : ANGLE_ZONE_BOUNDS;
            if (dev.angleZone < 0) {
                int z = 0;
                while (z < maxZ && adcZ >= bounds[z]) z++;
                dev.angleZone = z;
                Serial.printf("[LayerKnob] initial zone %d (layer stays %d)\n", z + 1, g_baseLayer + 1);
            } else {
                int z = dev.angleZone;
                if (z > maxZ) z = maxZ;  // limit was lowered since
                while (z < maxZ && adcZ >= (int)bounds[z] + ANGLE_ZONE_HYST) z++;
                while (z > 0 && adcZ < (int)bounds[z - 1] - ANGLE_ZONE_HYST) z--;
                if (z != dev.angleZone) {
                    dev.angleZone = z;
                    Serial.printf("[LayerKnob] zone -> %d\n", z + 1);
                    setBaseLayer(z);
                }
            }
        }
    }
}

// ------------------------------------------- WebHID config protocol
// 32-byte reports. Byte 0 = command. Same command set as Kagiya.
// 0x0A is PREVIEW here (Kagiya used it for ORIENT_PREVIEW).
//   0x08 DISP_GET -> resp[2]=RGB brightness %, resp[3]=Mono level
//   0x09 DISP_SET req[1]=RGB %, req[2]=Mono level (apply + save)
//   0x01 INFO     -> proto/fw versions, layers, slots, config size,
//                    user flag, board code at [10] (1=ATOMS3, 2=Lite)
//   0x02 LIST     req[2]=start index -> devices (type + UID each)
//   0x03 READ     req[1..2]=offset -> config bytes (materialized)
//   0x04 WRITE    req[1..2]=offset, req[3]=len, data at req[4..]
//   0x05 COMMIT   validate staging (magic/version/CRC) -> apply + save
//   0x06 DEFAULTS factory defaults (dynamic) + save
//   0x07 GET_LAYER-> base layer, effective layer
//   0x0A PREVIEW  req[1]=mask (bit0 rotation, bit1 brightness set;
//                    0 clears), req[2]=bodyRot, req[3]=ledDevIdle,
//                    req[4]=ledDevPress, req[5]=bodyBri. Applies to
//                    the hardware only; NVS is never touched.
//   0x0B SET_LAYER req[1] = base layer (0..3)
//   0x0C NAMES    req[1]=0 read / 1 stage, req[2]=offset into the
//                    68-byte layer-names image (see namesLoad); a
//                    staged image is saved by COMMIT, cleared by
//                    DEFAULTS
static const uint8_t CMD_INFO = 0x01, CMD_LIST = 0x02, CMD_READ = 0x03, CMD_WRITE = 0x04,
                     CMD_COMMIT = 0x05, CMD_DEFAULTS = 0x06, CMD_GET_LAYER = 0x07,
                     CMD_DISP_GET = 0x08, CMD_DISP_SET = 0x09,
                     CMD_PREVIEW = 0x0A, CMD_SET_LAYER = 0x0B, CMD_NAMES = 0x0C,
                     CMD_ORIENT = 0x0D, CMD_ROT_SET = 0x0E;

// Build the config image the page should see: the live table, with
// factory defaults materialized for connected units that have no
// stored (or no non-empty) actions, and for the body key while no
// user configuration exists. Newly seen units claim a free table
// slot in the image only (they become permanent when the page
// writes it back).
static void buildReadImage(uint8_t *out)
{
    memcpy(out, &g_cfg, sizeof(Config));
    Config *img = (Config *)out;
    if (!g_cfg.userConfigured) {
        for (int layer = 0; layer < NUM_LAYERS; layer++) {
            Action &slot = img->body[layer][0];
            if (slot.type == ACT_NONE) slot = factoryDefault(layer, 0, 0, 0);
        }
    }
    for (int d = 0; d < g_count; d++) {
        DevState &dev = g_devs[d];
        int kind = kindOf(dev.type);
        if (kind < 0 || !dev.uidOk) continue;
        int ui = findUnit(*img, dev.uid);
        bool fresh = false;
        if (ui < 0) {
            for (int i = 0; i < MAX_UNITS; i++) {
                if (!img->units[i].used) { ui = i; break; }
            }
            if (ui < 0) continue;  // table full
            memset(&img->units[ui], 0, sizeof(UnitConfig));
            memcpy(img->units[ui].uid, dev.uid, 12);
            img->units[ui].type = (uint16_t)dev.type;
            img->units[ui].used = 1;
            fresh = true;
        }
        bool inLive = findUnit(g_cfg, dev.uid) >= 0;
        if (!g_cfg.userConfigured || (fresh && !inLive)) {
            int sub = (kind == 1) ? dev.keyOrder : 0;
            for (int layer = 0; layer < NUM_LAYERS; layer++) {
                for (int ev = 0; ev < EVENTS_PER_DEV; ev++) {
                    Action &slot = img->units[ui].actions[layer][ev];
                    if (slot.type == ACT_NONE) slot = factoryDefault(layer, kind, sub, ev);
                }
            }
        }
    }
    img->crc32 = configCrc(*img);
}

static void sendVendorResponse(const uint8_t *resp)
{
    VendorHID.write(resp, 32);
    VendorHID.flush();
}

static void handleVendorReport(const uint8_t *req)
{
    uint8_t resp[32];
    memset(resp, 0, sizeof(resp));
    resp[0] = req[0];
    switch (req[0]) {
        case CMD_INFO: {
            resp[1] = 2;  // protocol version
            resp[2] = 0;  // fw major
            resp[3] = 5;  // fw minor
            resp[4] = NUM_LAYERS;
            resp[5] = MAX_UNITS;
            uint16_t sz = sizeof(Config);
            resp[6] = sz & 0xFF;
            resp[7] = sz >> 8;
            resp[8] = g_cfg.userConfigured;
            resp[9] = 4;  // fw patch level (v0.5.4)
            resp[10] = (uint8_t)g_boardCode;
            break;
        }
        case CMD_LIST: {
            // req[2]=start index. Up to 2 devices per report:
            // per device: type (2 bytes) + UID (12 bytes).
            int startIdx = req[2];
            resp[1] = 0;
            resp[2] = g_count;
            int n = 0;
            for (int i = startIdx; i < g_count && n < 2; i++, n++) {
                uint16_t t = (uint16_t)g_devs[i].type;
                resp[4 + n * 14] = t & 0xFF;
                resp[5 + n * 14] = t >> 8;
                memcpy(&resp[6 + n * 14], g_devs[i].uid, 12);
            }
            resp[3] = n;
            break;
        }
        case CMD_READ: {
            static uint8_t img[sizeof(Config)];
            buildReadImage(img);
            uint16_t off = req[1] | (req[2] << 8);
            resp[1] = 0;
            resp[2] = req[1];
            resp[3] = req[2];
            int len = 0;
            if (off < sizeof(Config)) {
                len = sizeof(Config) - off;
                if (len > 27) len = 27;
                memcpy(&resp[5], img + off, len);
            }
            resp[4] = len;
            break;
        }
        case CMD_WRITE: {
            if (!g_stagingValid) {
                memcpy(&g_staging, &g_cfg, sizeof(Config));
                g_stagingValid = true;
            }
            uint16_t off = req[1] | (req[2] << 8);
            int len = req[3];
            if (len > 28) len = 28;
            if (off + len <= sizeof(Config)) {
                memcpy((uint8_t *)&g_staging + off, &req[4], len);
                resp[1] = 0;
            } else {
                resp[1] = 1;
            }
            break;
        }
        case CMD_COMMIT: {
            if (g_stagingValid && configHeaderOk(g_staging)) {
                g_cfg = g_staging;
                configSave();
                if (g_namesStageActive) {
                    if (nameBytesOk(g_namesStage)) {
                        memcpy(g_layerNames, g_namesStage, sizeof(g_layerNames));
                        namesSave();
                    }
                    g_namesStageActive = false;
                }
                refreshUnitIndexes();
                clearPreview();
                reinitDisplays();
                g_displayDirty = true;
                resp[1] = 0;
                Serial.println("[Cfg] committed via WebHID");
            } else {
                resp[1] = 1;
                Serial.println("[Cfg] commit rejected (bad header/CRC)");
            }
            g_stagingValid = false;
            break;
        }
        case CMD_DEFAULTS: {
            configSetDefaults();
            configSave();
            memset(g_layerNames, 0, sizeof(g_layerNames));
            namesSave();
            g_namesStageActive = false;
            refreshUnitIndexes();
            clearPreview();
            reinitDisplays();
            g_displayDirty = true;
            resp[1] = 0;
            Serial.println("[Cfg] reset to factory defaults via WebHID");
            break;
        }
        case CMD_GET_LAYER: {
            resp[1] = g_baseLayer;
            resp[2] = effLayer();
            break;
        }
        case CMD_SET_LAYER: {
            // req[1] = base layer (0..3). Page-side layer switch.
            if (req[1] < NUM_LAYERS) {
                setBaseLayer(req[1]);
                resp[1] = 0;
            } else {
                resp[1] = 1;
            }
            break;
        }
        case CMD_PREVIEW: {
            // req[1]=mask: bit0 rotation (req[2]=bodyRot), bit1
            // brightness (req[3..5]=ledDevIdle/ledDevPress/bodyBri),
            // bit2 face mode (req[6]=mode). Mask 0 clears. Hardware
            // only; NVS is never touched.
            uint8_t mask = req[1];
            if (mask == 0) {
                clearPreview();
            } else {
                if (mask & 1) {
                    g_prevRotOn = true;
                    g_prevRot = req[2] & 3;
                    applyBodyRotation();
                }
                if (mask & 2) {
                    g_prevLedOn = true;
                    g_prevLedIdle = req[3];
                    g_prevLedPress = req[4];
                    g_prevBodyBri = req[5];
                    applyBodyBrightness();
                    refreshAllUnitLeds();
                }
                if (mask & 4) {
                    g_prevFaceOn = true;
                    g_prevFaceMode = req[6] & 3;
                }
            }
            resp[1] = 0;
            break;
        }
        case CMD_NAMES: {
            if (req[1] == 0) {
                // read: req[2]=offset -> resp[2]=total, resp[3]=len,
                // data at resp[4..]
                int off = req[2];
                int total = (int)sizeof(g_layerNames);
                if (off >= total) { resp[1] = 1; break; }
                int n = total - off;
                if (n > 28) n = 28;
                resp[1] = 0;
                resp[2] = (uint8_t)total;
                resp[3] = (uint8_t)n;
                memcpy(&resp[4], (const uint8_t *)g_layerNames + off, n);
            } else if (req[1] == 1) {
                // stage: req[2]=offset, req[3]=len, data at req[4..]
                int off = req[2];
                int n = req[3];
                if (n > 28 || off + n > (int)sizeof(g_namesStage)) { resp[1] = 1; break; }
                if (!g_namesStageActive) {
                    memcpy(g_namesStage, g_layerNames, sizeof(g_namesStage));
                    g_namesStageActive = true;
                }
                memcpy(&g_namesStage[off], &req[4], n);
                resp[1] = 0;
            } else {
                resp[1] = 1;
            }
            break;
        }
        case CMD_ORIENT: {
            // req[1..12]=UID, req[13]=rotation steps (0..3).
            // Orientation preview (Kagiya's ORIENT_PREVIEW role):
            // displays get the device-side rotation immediately, a
            // Joystick's interpreted rotation changes in RAM. Never
            // saved; COMMIT / re-read / reboot restores the config.
            resp[1] = 1;
            for (int i = 0; i < g_count; i++) {
                DevState &dev = g_devs[i];
                if (!dev.uidOk || memcmp(dev.uid, &req[1], 12) != 0) continue;
                int steps = req[13] & 3;
                // the whole-setup rotation rides on top, as in
                // resolveRotation
                int effSteps = (steps + g_globalRot) & 3;
                uint8_t op = 0;
                if (dev.type == CHAIN_MONO_TYPE_CODE) {
                    g_chain.setMonoRotation(dev.id, (mono_rotation_t)effSteps, &op);
                    dev.dispKind = 0;  // redraw (digit or face) next pass
                    resp[1] = 0;
                } else if (dev.type == CHAIN_RGB_TYPE_CODE) {
                    g_chain.setRGBRotation(dev.id, (rgb_rotation_t)effSteps, &op);
                    dev.dispKind = 0;
                    resp[1] = 0;
                } else if (dev.type == CHAIN_JOYSTICK_TYPE_CODE) {
                    dev.joyRot = effSteps * 90;
                    resp[1] = 0;
                }
                break;
            }
            break;
        }
        case CMD_DISP_GET: {
            resp[1] = 0;
            resp[2] = g_disp.rgb;
            resp[3] = g_disp.mono;
            resp[4] = (uint8_t)g_globalRot;
            break;
        }
        case CMD_ROT_SET: {
            // req[1] = whole-setup rotation (0..3 = x90 deg), or
            // 0xFF to step +90 deg. Applied and saved immediately,
            // like the other display settings.
            if (req[1] == 0xFF) rotateGlobalStep();
            else setGlobalRotation(req[1] & 3);
            resp[1] = 0;
            resp[2] = (uint8_t)g_globalRot;
            break;
        }
        case CMD_DISP_SET: {
            // req[1]=RGB brightness %, req[2]=Mono level. Applies
            // and saves immediately (Kagiya semantics).
            g_disp.rgb = req[1] > RGB_BRI_MAX ? RGB_BRI_MAX : req[1];
            g_disp.mono = req[2] > MONO_LVL_MAX ? MONO_LVL_MAX : req[2];
            dispSettingsSave();
            applyDispBrightness();
            resp[1] = 0;
            break;
        }
        default:
            return;  // unknown command: no response
    }
    sendVendorResponse(resp);
}

static void pollVendor()
{
    static uint8_t buf[32];
    static int have = 0;
    while (VendorHID.available() > 0) {
        int c = VendorHID.read();
        if (c < 0) break;
        buf[have++] = (uint8_t)c;
        if (have == 32) {
            g_lastVendorMs = millis();
            handleVendorReport(buf);
            have = 0;
        }
    }
}

// ------------------------------------------------------------ display
static void drawDisplay()
{
    lgfx::LGFXBase &d = g_canvasOk ? (lgfx::LGFXBase &)g_canvas
                                   : (lgfx::LGFXBase &)M5.Display;
    d.fillScreen(TFT_BLACK);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    // "Atomirpad" is one character longer than the old header;
    // 1.75x keeps it clear of the layer digit at x=102.
    d.setTextSize(1.75f);
    d.setCursor(4, 4);
    d.print("Atomirpad");
    // current layer: big digit in the layer colour, top right
    int layer = effLayer();
    const uint8_t *c = LAYER_COLORS[layer];
    d.setTextColor(d.color565(c[0], c[1], c[2]), TFT_BLACK);
    d.setTextSize(4);
    d.setCursor(102, 2);
    d.printf("%d", layer + 1);
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.setTextSize(1);
    // Layer name line: the name of the effective layer, or a
    // "LAYER n" fallback when none is set.
    d.setCursor(4, 26);
    if (g_layerNames[layer][0]) d.print(g_layerNames[layer]);
    else d.printf("LAYER %d", layer + 1);
    d.drawLine(0, 38, d.width() - 1, 38, TFT_DARKGREY);
    d.setCursor(4, 42);
    d.printf("USB:%s DEV:%d", tud_mounted() ? "OK" : "--", g_count);

    if (g_count == 0) {
        d.setCursor(4, 52);
        d.print("no device");
    }
    int shown = g_count < 3 ? g_count : 3;
    for (int i = 0; i < shown; i++) {
        DevState &dev = g_devs[i];
        int y = 52 + i * 18;
        d.setCursor(4, y);
        if (dev.uidOk) {
            d.printf("#%d %s -%02X%02X%02X", dev.id, typeName(dev.type),
                     dev.uid[9], dev.uid[10], dev.uid[11]);
        } else {
            d.printf("#%d %s", dev.id, typeName(dev.type));
        }
        d.setCursor(10, y + 9);
        switch (dev.type) {
            case CHAIN_KEY_TYPE_CODE:
                d.printf("BTN:%s", dev.btnPressed ? "DOWN" : "UP");
                break;
            case CHAIN_ENCODER_TYPE_CODE:
                d.printf("ENC:%ld B:%s", (long)dev.encTotal,
                         dev.btnPressed ? "DOWN" : "UP");
                break;
            case CHAIN_JOYSTICK_TYPE_CODE:
                d.printf("X:%d Y:%d B:%s", dev.joyX, dev.joyY,
                         dev.btnPressed ? "DOWN" : "UP");
                break;
            case CHAIN_ANGLE_TYPE_CODE:
                d.printf("ADC:%u (%u%%)", dev.angleAdc, dev.angleAdc * 100 / 4095);
                break;
            case CHAIN_MONO_TYPE_CODE:
            case CHAIN_RGB_TYPE_CODE:
                d.printf("DISP L%d", effLayer() + 1);
                break;
            default:
                d.print("(enumerate only)");
                break;
        }
    }
    if (g_count > shown) {
        d.setCursor(4, 52 + shown * 18);
        d.printf("+%d more: see serial", g_count - shown);
    }
    d.drawLine(0, 116, d.width() - 1, 116, TFT_DARKGREY);
    d.setCursor(4, 119);
    d.printf("LAST:%s", g_lastSent);
    if (g_canvasOk) g_canvas.pushSprite(0, 0);
    g_displayDirty = false;
}

// ------------------------------------------------------------ face drawing
// Proportions measured from the real Stack-chan product photo
// (128x128 space): eye centres at x=29%/73%, y=40%, dot diameter
// ~3% of the width; the mouth is a short line spanning x=38..64%
// at y=56%. Expressions change only the eyes and mouth. In the
// "always face" mode the face also reacts to input: eyes close
// while a key is held, the gaze follows the Joystick and flicks
// toward an Encoder turn, and a layer change flashes a smile.
static bool g_faceShown = false;
static int g_faceExpr = 0;       // idle expression: 0 normal, 1 happy, 2 sleepy
static bool g_faceBlink = false;
static int g_faceGaze = 0;       // idle wander offset (x)
static unsigned long g_faceNextBlinkMs = 0, g_faceBlinkEndMs = 0;
static unsigned long g_faceNextExprMs = 0, g_faceNextGazeMs = 0;

// The frame that should be on screen; redrawn when it changes.
struct FaceFrame {
    bool eyesClosed;
    int gazeX, gazeY, expr, layer;
    bool name;  // layer-name caption (mode 3, after a layer change)
};
static FaceFrame g_faceLast = {false, 0, 0, -1, -1, false};

static bool anyPressed()
{
    for (int i = 0; i < MAX_ACTIVE; i++) if (g_active[i].used) return true;
    for (int i = 0; i < g_count; i++) if (g_devs[i].btnPressed) return true;
    return false;
}

static int faceQuant2(int v) { return (v >= 0) ? (v + 1) / 2 * 2 : (v - 1) / 2 * 2; }

static bool faceFrameUpdate()
{
    unsigned long now = millis();
    if (!g_faceShown) {
        g_faceShown = true;
        g_faceExpr = 0;
        g_faceBlink = false;
        g_faceGaze = 0;
        g_faceNextBlinkMs = now + 2000;
        g_faceNextExprMs = now + random(9000, 18000);
        g_faceNextGazeMs = now + random(3500, 8000);
        g_faceLast.expr = -1;  // force the first draw
    }
    if (g_faceExpr != 2) {  // sleepy eyes stay shut
        if (!g_faceBlink && now >= g_faceNextBlinkMs) {
            g_faceBlink = true;
            g_faceBlinkEndMs = now + 140;
        } else if (g_faceBlink && now >= g_faceBlinkEndMs) {
            g_faceBlink = false;
            g_faceNextBlinkMs = now + random(2600, 5200);
        }
    }
    if (now >= g_faceNextGazeMs) {
        static const int GAZES[3] = {-4, 0, 4};
        g_faceGaze = GAZES[random(0, 3)];
        g_faceNextGazeMs = now + random(3500, 8000);
    }
    if (now >= g_faceNextExprMs) {
        int r = random(0, 100);
        g_faceExpr = (r < 55) ? 0 : (r < 80) ? 1 : 2;
        g_faceBlink = false;
        g_faceNextExprMs = now + random(9000, 18000);
    }
    bool react = (effFaceMode() == 3);
    bool stickActive = react && (abs(g_faceJoyX) > 25 || abs(g_faceJoyY) > 25);
    bool glanceActive = react && now < g_faceGlanceUntilMs;
    FaceFrame f;
    f.layer = effLayer();
    f.expr = (react && now < g_faceHappyUntilMs) ? 1 : g_faceExpr;
    f.name = react && now < g_faceNameUntilMs;
    // Eyes that are tracking input are open eyes: a face with its
    // eyes shut (sleepy, or a key held down) does not slide the
    // shut eyes around -- tracking opens them (dots, not lines).
    f.eyesClosed = (g_faceBlink || f.expr == 2 || (react && anyPressed())) &&
                   !stickActive && !glanceActive;
    if (stickActive) {
        int gx = g_faceJoyX * 6 / 127;
        if (gx > 6) gx = 6; else if (gx < -6) gx = -6;
        int gy = g_faceJoyY * 4 / 127;
        if (gy > 4) gy = 4; else if (gy < -4) gy = -4;
        f.gazeX = faceQuant2(gx);
        f.gazeY = faceQuant2(gy);
    } else if (glanceActive) {
        f.gazeX = g_faceGlanceX;
        f.gazeY = 0;
    } else {
        f.gazeX = (f.expr == 2) ? 0 : g_faceGaze;  // asleep: no wandering
        f.gazeY = 0;
    }
    bool changed = f.eyesClosed != g_faceLast.eyesClosed ||
                   f.gazeX != g_faceLast.gazeX || f.gazeY != g_faceLast.gazeY ||
                   f.expr != g_faceLast.expr || f.layer != g_faceLast.layer ||
                   f.name != g_faceLast.name;
    if (changed) g_faceLast = f;
    return changed;
}

static void drawFace()
{
    lgfx::LGFXBase &d = g_canvasOk ? (lgfx::LGFXBase &)g_canvas
                                   : (lgfx::LGFXBase &)M5.Display;
    uint16_t bg = d.color565(8, 8, 14);
    d.fillScreen(bg);
    for (int i = 0; i < 2; i++) {
        int cx = (i == 0 ? 37 : 94) + g_faceLast.gazeX;
        int cy = 51 + g_faceLast.gazeY;
        if (g_faceLast.eyesClosed) d.fillRoundRect(cx - 6, cy - 1, 12, 3, 1, TFT_WHITE);
        else d.fillCircle(cx, cy, 3, TFT_WHITE);
    }
    if (g_faceLast.expr == 1) {          // happy: open smile
        d.fillEllipse(65, 69, 12, 10, TFT_WHITE);
        d.fillRect(53, 59, 24, 10, bg);
    } else if (g_faceLast.expr == 2) {   // sleepy: small ring mouth
        d.fillCircle(65, 73, 3, TFT_WHITE);
        d.fillCircle(65, 73, 1, bg);
    } else {                             // normal: short line
        d.fillRoundRect(48, 70, 34, 4, 2, TFT_WHITE);
    }
    // Layer digit in the layer colour, top right (design A).
    const uint8_t *c = LAYER_COLORS[g_faceLast.layer];
    d.setTextColor(d.color565(c[0], c[1], c[2]), bg);
    d.setTextSize(2);
    d.setCursor(110, 4);
    d.printf("%d", g_faceLast.layer + 1);
    // After a layer change, caption the layer name at the bottom
    // for a few seconds (mode 3 only; set in faceFrameUpdate).
    if (g_faceLast.name) {
        const char *nm = g_layerNames[g_faceLast.layer];
        char buf[20];
        if (!nm[0]) {
            snprintf(buf, sizeof(buf), "LAYER %d", g_faceLast.layer + 1);
            nm = buf;
        }
        d.setTextSize(1);
        d.setCursor((128 - (int)strlen(nm) * 6) / 2, 112);
        d.printf("%s", nm);
    }
    if (g_canvasOk) g_canvas.pushSprite(0, 0);
}

// --------------------------------------------------------------- BtnA
// BtnA is the (single) body key: its action comes from the config
// table like any unit. Holding it for 2 s is a system gesture
// (re-scan) and cancels the held action.
static bool g_btnADown = false;
static bool g_btnAConsumed = false;
static unsigned long g_btnADownMs = 0;

static void pollBtnA()
{
    bool down = M5.BtnA.isPressed();
    if (down && !g_btnADown) {
        g_btnADown = true;
        g_btnAConsumed = false;
        g_btnADownMs = millis();
        Serial.println("[BtnA] DOWN");
        pressAction(SRC_BODY, resolveBodyAction());
    } else if (down && g_btnADown && !g_btnAConsumed &&
               millis() - g_btnADownMs >= BTNA_LONG_PRESS_MS) {
        g_btnAConsumed = true;
        releaseSource(SRC_BODY);
        Serial.println("[BtnA] long press: re-enumerating");
        enumerateBus();
    } else if (!down && g_btnADown) {
        g_btnADown = false;
        Serial.println("[BtnA] UP");
        if (!g_btnAConsumed) releaseSource(SRC_BODY);
    }
}

// ---------------------------------------------------------------- main
void setup()
{
    auto cfg = M5.config();
    M5.begin(cfg);

    // One binary for ATOMS3 (display) and ATOMS3 Lite (RGB LED):
    // M5Unified detects the board at runtime.
    auto board = M5.getBoard();
    g_isLite = (board == m5::board_t::board_M5AtomS3Lite);
    g_isS3R = (board == m5::board_t::board_M5AtomS3R);
    g_hasDisplay = !g_isLite && (M5.Display.width() > 0);
    // Board codes for the config page: 1=ATOMS3, 2=Lite, 3=ATOMS3R.
    g_boardCode = g_isLite ? 2 : (g_isS3R ? 3 : (g_hasDisplay ? 1 : 0));
    if (g_isLite) g_liteLed.begin();

    configLoad();
    namesLoad();
    dispSettingsLoad();
    applyBodyRotation();
    if (g_hasDisplay) M5.Display.setBrightness(g_cfg.bodyBri);
    refreshIndicator();

    USB.productName("Atomirpad");
    USB.manufacturerName("M5Stack");
    Keyboard.begin();
    Consumer.begin();
    Mouse.begin();
    VendorHID.begin();
    USB.begin();
    Serial.begin(115200);
    delay(1500);

    Serial.println();
    Serial.println("=== Atomirpad v0.5.4 (layers + config + RGB/Mono) ===");
    Serial.printf("Board: %s (code %d)\n",
                  g_isLite ? "ATOMS3 Lite" : (g_isS3R ? "ATOMS3R" : "ATOMS3"), g_boardCode);
    Serial.println("Chain bus: TX=G5 RX=G6 (via ToChain Base)");

    if (g_hasDisplay) {
        // 128x128 x 16bpp = 32 KB off-screen canvas.
        g_canvasOk = g_canvas.createSprite(M5.Display.width(), M5.Display.height()) != nullptr;
        Serial.printf("[Disp] canvas: %s\n", g_canvasOk ? "ok" : "unavailable (direct draw)");
    }

    g_chain.begin(&Serial2, 115200, CHAIN_RX_PIN, CHAIN_TX_PIN);
    enumerateBus();
    refreshIndicator();
    Serial.println("setup done. BtnA hold 2s = re-scan.");
}

void loop()
{
    M5.update();
    pollBtnA();

    for (int i = 0; i < g_count; i++) {
        switch (g_devs[i].type) {
            case CHAIN_KEY_TYPE_CODE: pollKey(i); break;
            case CHAIN_ENCODER_TYPE_CODE: pollEncoder(i); break;
            case CHAIN_JOYSTICK_TYPE_CODE: pollJoystick(i); break;
            case CHAIN_ANGLE_TYPE_CODE: pollAngleValue(i); break;
            default: break;
        }
    }
    pollAngleRoles();
    pollVendor();
    serviceTaps();

    // Chain display units: layer digit for 2 s after a layer
    // change, the 8x8 face otherwise.
    updateDisplays();
    serviceDisplays();

    static unsigned long lastCheckMs = 0;
    if (millis() - lastCheckMs > 2000) {
        lastCheckMs = millis();
        // While the config page is talking (a full read/write is
        // ~120 round trips), a re-enumeration would starve the
        // vendor replies for seconds and the page reports a
        // timeout. Defer the rescan until the page has been
        // quiet for a while (Kagiya v0.15.0).
        bool pageBusy = g_stagingValid || millis() - g_lastVendorMs < 8000;
        if (pageBusy) {
            // skip this round; the next check is 2 s later
        } else if (g_chain.isDeviceConnected()) {
            uint16_t num = 0;
            chain_status_t st = g_chain.getDeviceNum(&num);
            int known = (st == CHAIN_OK) ? (int)num : 0;
            if (known != g_count) {
                Serial.printf("[Chain] device count changed: %d -> %d, re-enumerating\n",
                              g_count, known);
                enumerateBus();
            }
        } else if (g_count != 0) {
            Serial.println("[Chain] all devices removed, re-enumerating");
            enumerateBus();
        }
        g_displayDirty = true;  // refresh the USB status line too
    }

    if (g_hasDisplay) {
        static unsigned long lastDrawMs = 0;
        if (faceVisible()) {
            // Honour g_displayDirty too: a body-rotation preview
            // from the page must show at once, not at the next blink.
            if (faceFrameUpdate() || g_displayDirty) {
                drawFace();
                g_displayDirty = false;
            }
        } else {
            if (g_faceShown) { g_faceShown = false; g_displayDirty = true; }
            if (g_displayDirty && millis() - lastDrawMs > 200) {
                lastDrawMs = millis();
                drawDisplay();
            }
        }
    }
    delay(4);
}
