#include "nearby.hpp"
#include "robot-config.hpp"
#include "pros/ai_vision.hpp"
#include <cctype>
#include <mutex>
#include <cstdio>
#include <algorithm>

namespace nearby {
namespace {
// Starting values for a forward-facing camera aligned with the distance beam.
// Measure each object's apparent height at the desired cutoff on the robot.

constexpr int maxRangeMm = 350;
constexpr int minPinHeight = 55;
constexpr int minCupHeight = 48;
pros::Mutex lock;
Frame latest;
uint32_t updated = 0;

struct Track {
    std::optional<Target> previous;
    int peakHeight = 0;
    int samples = 0;
    int lockedHeight = 0;
    int missing = 0;

    std::optional<Target> update(std::optional<Target> candidate) {
        if (!candidate) {
            // Hide immediately, but keep the size reference across brief dropouts.
            samples = 0;
            if (++missing >= 6) *this = {};
            return {};
        }
        missing = 0;
        const auto& next = *candidate;
        // A smaller background object must not become the new track just by
        // staying visible. Require the view to clear or the object to come close.
        if (next.height * 10 < lockedHeight * 7) {
            samples = 0;
            return {};
        }
        if (!previous || previous->classId != next.classId ||
            std::abs(previous->x - next.x) > 40 ||
            std::abs(previous->y - next.y) > 40 ||
            next.height * 10 < peakHeight * 7 ||
            std::abs(previous->rangeMm - next.rangeMm) > 100) {
            samples = 0;
            peakHeight = 0;
        }
        previous = next;
        peakHeight = std::max(peakHeight, next.height);
        samples = std::min(3, samples + 1);
        if (samples < 3) return {};
        lockedHeight = peakHeight;
        return previous;
    }
};

Frame scan(pros::AIVision& camera) {
    Frame frame;
    int mm = robot_config::clawdistance.get_distance();
    frame.distance = mm;
    int widest = 0;
    int count = camera.get_object_count();
    frame.online = count >= 0 && count <= 24;
    if (count <= 0 || count > 24) return frame;
    for (int i = 0; i < count; ++i) {
        auto obj = camera.get_object(i);
        if (obj.type == static_cast<int>(pros::AivisionDetectType::tag)) {
            const auto& t = obj.object.tag;
            const int left = std::min({t.x0, t.x1, t.x2, t.x3});
            const int right = std::max({t.x0, t.x1, t.x2, t.x3});
            if (right - left > widest) {
                widest = right - left;
                frame.tagId = obj.id;
                frame.tagDegrees = ((t.x0 + t.x1 + t.x2 + t.x3) / 4.0 - 160) * 74 / 320;
            }
            continue;
        }

        if (obj.type != static_cast<int>(pros::AivisionDetectType::object)) continue;
        auto box = obj.object.element;
        Target target{box.xoffset + box.width / 2, box.yoffset + box.height / 2,
                      box.width, box.height, mm, obj.id, box.score};
        auto label = camera.get_class_name(obj.id);
        if (!frame.raw || target.height > frame.raw->height) {
            frame.raw = target;
            std::snprintf(frame.label, sizeof frame.label, "%s", label ? label->c_str() : "Unknown");
        }
        if (mm <= 0 || mm > maxRangeMm || box.score < 60) continue;
        if (target.width < 14 || std::abs(target.x - 160) > 65 ||
            box.xoffset + box.width > 320 || box.yoffset + box.height > 240) continue;
        if (!label) continue;
        for (char& c : *label) c = std::tolower(static_cast<unsigned char>(c));
        bool pin = label->find("pin") != std::string::npos;
        if (!pin && label->find("cup") == std::string::npos) continue;
        if (target.height < (pin ? minPinHeight : minCupHeight)) continue;
        auto& best = pin ? frame.pin : frame.cup;
        if (!best || target.height > best->height) best = target;
    }
    return frame;
}

void monitor() {
    pros::AIVision camera(robot_config::cameraPort);
    Track pin, cup;
    bool enabled = false;
    while (true) {
        if (!enabled) {
            enabled = camera.set_tag_family(pros::AivisionTagFamily::tag_21H7) != PROS_ERR &&
                      camera.enable_detection_types(pros::AivisionModeType::objects,
                                                    pros::AivisionModeType::tags) != PROS_ERR;
            if (!enabled) {
                pros::delay(500);
                continue;
            }
        }
        auto candidates = scan(camera);
        enabled = camera.is_installed();
        Frame confirmed = candidates;
        confirmed.pin = pin.update(candidates.pin);
        confirmed.cup = cup.update(candidates.cup);
        {
            std::lock_guard<pros::Mutex> guard(lock);
            latest = confirmed;
            updated = pros::millis();
        }
        pros::delay(50);
    }
}
}

void start() {
    static pros::Task task(monitor);
}

Frame read() {
    std::lock_guard<pros::Mutex> guard(lock);
    if (pros::millis() - updated > 150) return {};
    return latest;
}
}
