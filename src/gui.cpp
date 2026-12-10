#include "gui.hpp"
#include "nearby.hpp"
#include "robot-config.hpp"
#include "liblvgl/lvgl.h"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace gui {
namespace {
using namespace robot_config;
constexpr unsigned background = 0x101522, panel = 0x242D41, white = 0xFFFFFF;
constexpr unsigned gray = 0xAAB8CE, red = 0xFF6478, blue = 0x70ABFF, mint = 0x61E4CA;
constexpr unsigned gold = 0xFFC36B;

// The LVGL task owns widgets. Only the driver loop starts a chassis motion.
// Positive requests are inches, negative requests encode clockwise degrees.
std::atomic<int> request{0};
std::atomic<float> measured{0};
enum class Result { Ready, Running, Finished, Stopped, Timeout };
std::atomic<Result> result{Result::Ready};
std::atomic<bool> moving{false};
constexpr float radians = 0.01745329252f;

bool available() {
    return !pros::competition::is_connected() && !pros::competition::is_disabled()
        && !pros::competition::is_autonomous() && controller.is_connected()
        && !imu.is_calibrating() && std::isfinite(imu.get_heading());
}
}

void cancelDriveTest() {
    if (request.exchange(0) != 0) result = Result::Stopped;
    if (moving.exchange(false)) {
        chassis.cancelAllMotions();
        leftDrive.brake();
        rightDrive.brake();
    }
}

bool updateDriveTest(int throttle, int turn) {
    static lemlib::Pose origin(0, 0, 0);
    static uint32_t started = 0;
    constexpr int timeout = 4000;
    int goal = request.load();
    if (!goal || std::abs(throttle) > 10 || std::abs(turn) > 10 || !available()) {
        cancelDriveTest();
        return false;
    }
    auto pose = chassis.getPose();
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta)) {
        cancelDriveTest();
        return false;
    }
    if (!moving) {
        origin = pose;
        started = pros::millis();
        moving = true;
        if (goal < 0) {
            chassis.turnToHeading(std::fmod(origin.theta - goal + 360, 360), timeout, {.maxSpeed = 75});
        } else {
            chassis.moveToPoint(origin.x + goal * std::sin(origin.theta * radians),
                                origin.y + goal * std::cos(origin.theta * radians),
                                timeout, {.maxSpeed = 75});
        }
    }
    float angle = origin.theta * radians;
    measured = goal < 0 ? std::remainder(pose.theta - origin.theta, 360.0f)
                        : (pose.x - origin.x) * std::sin(angle) + (pose.y - origin.y) * std::cos(angle);
    auto elapsed = pros::millis() - started;
    if (elapsed >= timeout || (elapsed > 100 && !chassis.isInMotion())) {
        cancelDriveTest();
        result = elapsed >= timeout - 20 ? Result::Timeout : Result::Finished;
    }
    return true;
}

namespace {
lv_obj_t *pages[4], *tabs[4], *bars[4], *alliances[2], *choices[7], *badge;
lv_obj_t *temps[10], *battery, *heading, *position;
lv_obj_t *modes[2], *target, *actual, *error, *status, *run, *adjust[2];
int page = 0, mode = 0, goals[] = {24, 90};
constexpr Auton routines[] = {Auton::Driverwall, Auton::Sidewall, Auton::ToggleOnly, Auton::None, Auton::Classic, Auton::Skills, Auton::GrabTest};

void paint(lv_obj_t* obj, unsigned color) {
    lv_obj_set_style_bg_color(obj, lv_color_hex(color), 0);
}
void ink(lv_obj_t* obj, unsigned color) {
    lv_obj_set_style_text_color(obj, lv_color_hex(color), 0);
}
lv_obj_t* box(lv_obj_t* parent, int x, int y, int w, int h, unsigned color, int radius = 8) {
    auto obj = lv_obj_create(parent);
    lv_obj_remove_style_all(obj);
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_SCROLLABLE);
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_size(obj, w, h);
    lv_obj_set_pos(obj, x, y);
    lv_obj_set_style_bg_opa(obj, LV_OPA_COVER, 0);
    lv_obj_set_style_radius(obj, radius, 0);
    paint(obj, color);
    return obj;
}
lv_obj_t* label(lv_obj_t* parent, int x, int y, const char* value,
                unsigned color = white, const lv_font_t* font = &lv_font_montserrat_16) {
    auto obj = lv_label_create(parent);
    lv_obj_remove_flag(obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_text_font(obj, font, 0);
    ink(obj, color);
    lv_label_set_text(obj, value);
    lv_obj_set_pos(obj, x, y);
    return obj;
}
void refresh(lv_timer_t*);
void clicked(lv_event_t*);
lv_obj_t* button(lv_obj_t* parent, int x, int y, int w, int h, const char* title) {
    auto obj = box(parent, x, y, w, h, panel);
    lv_obj_add_flag(obj, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_opa(obj, LV_OPA_70, LV_STATE_PRESSED);
    lv_obj_add_event_cb(obj, clicked, LV_EVENT_CLICKED, nullptr);
    lv_obj_center(label(obj, 0, 0, title));
    return obj;
}
lv_obj_t* caption(lv_obj_t* obj) { return lv_obj_get_child(obj, 0); }
void visible(lv_obj_t* obj, bool show) {
    if (show) lv_obj_remove_flag(obj, LV_OBJ_FLAG_HIDDEN);
    else lv_obj_add_flag(obj, LV_OBJ_FLAG_HIDDEN);
}

void rocket(lv_obj_t* parent) {
    // Edit the 15 x 15 CSV using these palette indices. Zero is transparent.
    constexpr unsigned palette[] = {0, white, mint, gold, 0x3587BF};
    constexpr unsigned char pixels[] = {
#include "rocket.csv"
    };
    static_assert(sizeof(pixels) == 225);
    auto tile = box(parent, 14, 9, 40, 40, panel);
    for (int i = 0; i < 225;) {
        int end = i + 1;
        while (end % 15 && pixels[end] == pixels[i]) ++end;
        if (pixels[i] && pixels[i] < 5)
            box(tile, 5 + i % 15 * 2, 5 + i / 15 * 2, (end - i) * 2, 2, palette[pixels[i]], 0);
        i = end;
    }
}

void clicked(lv_event_t* event) {
    auto obj = lv_event_get_target(event);
    for (int i = 0; i < 4; ++i) {
        if (obj == tabs[i]) {
            page = i;
            if (page != 2 && request.exchange(0)) result = Result::Stopped;
        }
    }
    if (!pros::competition::is_connected() || pros::competition::is_disabled()) {
        if (obj == alliances[0]) currentAlliance = ToggleColor::RED;
        if (obj == alliances[1]) currentAlliance = ToggleColor::BLUE;
        for (int i = 0; i < 7; ++i)
            if (obj == choices[i]) selectedAuton = routines[i];
    }
    if (obj == run) {
        if (request || moving) {
            request = 0;
            result = Result::Stopped;
        } else if (available()) {
            measured = 0;
            result = Result::Running;
            request = mode ? -goals[mode] : goals[mode];
        }
    } else if (!request && !moving && page == 2) {
        if (obj == modes[0] || obj == modes[1]) mode = obj == modes[1];
        int step = mode ? 15 : 6;
        if (obj == adjust[0]) goals[mode] = std::max(step, goals[mode] - step);
        if (obj == adjust[1]) goals[mode] = std::min(mode ? 165 : 72, goals[mode] + step);
        measured = 0;
        result = Result::Ready;
    }
    refresh(nullptr);
}

void diagnostics() {
    // Same order as the five rows on screen.
    double readings[] = {leftDrive.get_temperature(0), leftDrive.get_temperature(1),
                         rightDrive.get_temperature(0), rightDrive.get_temperature(1),
                         intakeFull.get_temperature(), intakeHalf.get_temperature(),
                         lift.get_temperature(0), lift.get_temperature(1),
                         toggle.get_temperature(0), toggle.get_temperature(1)};
    char buf[48];
    for (int i = 0; i < 10; ++i) {
        double value = readings[i];
        bool valid = std::isfinite(value) && value != PROS_ERR;
        if (valid) std::snprintf(buf, sizeof buf, "%.0f C", value);
        lv_label_set_text(temps[i], valid ? buf : "--");
        ink(temps[i], !valid ? gray : value >= 55 ? red : value >= 45 ? gold : mint);
    }
    double charge = pros::battery::get_capacity();
    int mv = pros::battery::get_voltage();
    std::snprintf(buf, sizeof buf, "%.0f%%   %.1f V", charge, mv / 1000.0);
    lv_label_set_text(battery, std::isfinite(charge) && mv != PROS_ERR ? buf : "--");
    double degrees = imu.get_heading();
    std::snprintf(buf, sizeof buf, "%.1f deg", degrees);
    lv_label_set_text(heading, !std::isfinite(degrees) ? "Offline" : imu.is_calibrating() ? "Calibrating" : buf);
    auto pose = chassis.getPose();
    std::snprintf(buf, sizeof buf, "X %.1f   Y %.1f", pose.x, pose.y);
    lv_label_set_text(position, buf);
}

lv_obj_t* visionRows[5];

void showVision() {
    auto frame = nearby::read();
    char buf[100];
    std::snprintf(buf, sizeof buf, "Camera %d    %s", cameraPort, frame.online ? "Online" : "Offline");
    lv_label_set_text(visionRows[0], buf);
    if (frame.raw) {
        const auto& t = *frame.raw;
        std::snprintf(buf, sizeof buf, "%.14s #%d   %dx%d   score %d", frame.label, t.classId,
                      t.width, t.height, t.score);
    }
    lv_label_set_text(visionRows[1], frame.raw ? buf : "No AI box");
    if (frame.distance > 0 && frame.distance < 9999)
        std::snprintf(buf, sizeof buf, "%d mm", frame.distance);
    else std::snprintf(buf, sizeof buf, "No range");
    lv_label_set_text(visionRows[2], buf);
    std::snprintf(buf, sizeof buf, "Pin X %s     Cup X %s",
                  frame.pin ? std::to_string(frame.pin->x).c_str() : "--",
                  frame.cup ? std::to_string(frame.cup->x).c_str() : "--");
    lv_label_set_text(visionRows[3], buf);
    std::snprintf(buf, sizeof buf, "ID %d     %+.1f deg", frame.tagId, frame.tagDegrees.value_or(0));
    lv_label_set_text(visionRows[4], frame.tagDegrees ? buf : "No tag");
}

void refresh(lv_timer_t* timer) {
    // The home page changes only on touch or a competition state transition.
    static bool previousLock = false;
    bool locked = pros::competition::is_connected() && !pros::competition::is_disabled();
    if (timer && page == 0 && locked == previousLock) return;
    previousLock = locked;
    bool isRed = currentAlliance == ToggleColor::RED;
    unsigned accent = isRed ? red : blue;
    for (int i = 0; i < 4; ++i) {
        visible(pages[i], page == i);
        visible(bars[i], page == i);
        ink(caption(tabs[i]), page == i ? mint : gray);
    }
    visible(badge, page != 0);
    lv_label_set_text(badge, isRed ? "RED" : "BLUE");
    ink(badge, accent);
    if (page == 3) return showVision();
    if (page == 1) return diagnostics();
    if (page == 0) {
        for (int i = 0; i < 2; ++i) {
            bool active = i == (isRed ? 0 : 1);
            paint(alliances[i], active ? accent : panel);
            ink(caption(alliances[i]), active ? background : i ? blue : red);
            lv_label_set_text(caption(alliances[i]), i ? (active ? LV_SYMBOL_OK " Blue" : "Blue")
                                                      : (active ? LV_SYMBOL_OK " Red" : "Red"));
        }
        for (int i = 0; i < 7; ++i) {
            bool active = selectedAuton == routines[i];
            paint(choices[i], active ? (isRed ? 0x482334 : 0x19385B) : panel);
            lv_obj_set_style_border_width(choices[i], active ? 2 : 0, 0);
            lv_obj_set_style_border_color(choices[i], lv_color_hex(accent), 0);
            ink(caption(choices[i]), locked ? gray : white);
            auto tick = lv_obj_get_child(choices[i], 1);
            ink(tick, accent);
            visible(tick, active);
        }
        return;
    }
    bool busy = request || moving;
    for (int i = 0; i < 2; ++i) {
        paint(modes[i], mode == i ? mint : panel);
        ink(caption(modes[i]), mode == i ? background : white);
        ink(caption(adjust[i]), busy ? gray : white);
    }
    float value = measured.load();
    char buf[32];
    std::snprintf(buf, sizeof buf, "%d %s", goals[mode], mode ? "deg" : "in");
    lv_label_set_text(target, buf);
    std::snprintf(buf, sizeof buf, "%.1f", value);
    lv_label_set_text(actual, buf);
    std::snprintf(buf, sizeof buf, "%.1f", goals[mode] - value);
    lv_label_set_text(error, buf);
    constexpr const char* messages[] = {"Ready", "Running", "Finished", "Stopped", "Timed out"};
    bool ready = available();
    lv_label_set_text(status, ready ? messages[static_cast<int>(result.load())] :
                      pros::competition::is_connected() ? "Field control active" :
                      !controller.is_connected() ? "Connect controller" : "Check IMU / enable");
    paint(run, busy ? red : ready ? mint : panel);
    ink(caption(run), busy || ready ? background : gray);
    lv_label_set_text(caption(run), busy ? "Stop test" : "Start test");
}

void build(lv_timer_t* timer) {
    lv_timer_delete(timer);
    auto screen = lv_screen_active();
    paint(screen, background);
    rocket(screen);
    const char* titles[] = {"NextRobot", "Diagnostics", "PID tuning", "AI Vision"};
    const char* names[] = {"Auton", "Diagnostics", "Tuning", "Vision"};
    for (int i = 0; i < 4; ++i) {
        pages[i] = box(screen, 0, 0, 480, 198, background, 0);
        lv_obj_set_style_bg_opa(pages[i], LV_OPA_TRANSP, 0);
        label(pages[i], 65, 15, titles[i], white, &lv_font_montserrat_24);
        tabs[i] = button(screen, i * 120, 198, 120, 42, names[i]);
        lv_obj_set_style_radius(tabs[i], 0, 0);
        bars[i] = box(tabs[i], 10, 0, 100, 3, mint, 0);
    }
    badge = label(screen, 412, 19, "");
    auto home = pages[0];
    alliances[0] = button(home, 274, 9, 94, 40, "Red");
    alliances[1] = button(home, 374, 9, 92, 40, "Blue");
    const char* routinesText[] = {"Driverwall", "Sidewall", "Toggle only", "No auton", "Wall classic", "Skills", "Grab test"};
    for (int i = 0; i < 7; ++i) {
        if (i < 4)
            choices[i] = button(home, 14 + i % 2 * 230, 55 + i / 2 * 47, 222, 42, routinesText[i]);
        else
            choices[i] = button(home, 14 + (i - 4) * 153, 149, 146, 42, routinesText[i]);
        auto title = caption(choices[i]);
        lv_obj_set_style_text_font(title, i < 4 ? &lv_font_montserrat_20 : &lv_font_montserrat_14, 0);
        lv_obj_align(title, LV_ALIGN_LEFT_MID, 12, 0);
        auto tick = label(choices[i], 0, 0, LV_SYMBOL_OK);
        lv_obj_align(tick, LV_ALIGN_RIGHT_MID, -16, 0);
    }


    auto info = pages[1];
    label(info, 16, 59, "MOTOR TEMPERATURES", gray, &lv_font_montserrat_12);
    const char* groups[] = {"Left drive", "Right drive", "Intake", "Lift", "Toggle"};
    for (int i = 0; i < 5; ++i) {
        int y = 79 + i * 23;
        label(info, 16, y, groups[i]);
        temps[2*i] = label(info, 125, y, "--");
        temps[2*i+1] = label(info, 197, y, "--");
    }
    auto power = box(info, 270, 59, 196, 55, panel);
    label(power, 12, 7, "BRAIN BATTERY", gray, &lv_font_montserrat_12);
    battery = label(power, 12, 26, "--", white, &lv_font_montserrat_18);
    auto pose = box(info, 270, 121, 196, 70, panel);
    label(pose, 12, 6, "IMU / POSITION (in)", gray, &lv_font_montserrat_12);
    heading = label(pose, 12, 23, "--", mint);
    position = label(pose, 12, 46, "--", white, &lv_font_montserrat_14);

    const char* fields[] = {"Sensor", "Largest box", "Claw range", "Accepted", "AprilTag"};
    for (int i = 0; i < 5; ++i) {
        label(pages[3], 16, 58 + 27 * i, fields[i], gray);
        visionRows[i] = label(pages[3], 138, 58 + 27 * i, "--", i == 3 ? mint : white);
    }
    auto tuning = pages[2];
    modes[0] = button(tuning, 14, 55, 222, 40, "Lateral PID");
    modes[1] = button(tuning, 244, 55, 222, 40, "Angular PID");
    adjust[0] = button(tuning, 14, 104, 44, 42, "-");
    adjust[1] = button(tuning, 192, 104, 44, 42, "+");
    label(tuning, 92, 103, "TARGET", gray, &lv_font_montserrat_12);
    label(tuning, 258, 103, "ACTUAL", gray, &lv_font_montserrat_12);
    label(tuning, 375, 103, "ERROR", gray, &lv_font_montserrat_12);
    target = label(tuning, 89, 122, "", white, &lv_font_montserrat_20);
    actual = label(tuning, 258, 122, "", white, &lv_font_montserrat_20);
    error = label(tuning, 375, 122, "", mint, &lv_font_montserrat_20);
    status = label(tuning, 16, 164, "", gray);
    run = button(tuning, 244, 151, 222, 40, "Start test");
    refresh(nullptr);
    lv_timer_create(refresh, 150, nullptr);
}
}

void initialize() {
    // Build widgets on the LVGL daemon, which also handles touch and refresh.
    auto task = pros::c::task_get_current();
    auto priority = pros::c::task_get_priority(task);
    if (priority <= 3) pros::c::task_set_priority(task, 4);
    lv_timer_create(build, 1, nullptr);
    if (priority <= 3) pros::c::task_set_priority(task, priority);
}
}
