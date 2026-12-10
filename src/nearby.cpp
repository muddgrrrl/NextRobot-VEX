#include "nearby.hpp"
#include "robot-config.hpp"
#include "pros/ai_vision.hpp"
#include <cctype>
#include <mutex>

namespace nearby {
namespace {
// Starting values for a forward-facing camera aligned with the distance beam.
// Measure each object's apparent height at the desired cutoff on the robot.
constexpr int cameraPort = 16;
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
    if (mm <= 0 || mm > maxRangeMm) return frame;
    int count = camera.get_object_count();
    if (count <= 0 || count > 24) return frame;
    for (int i = 0; i < count; ++i) {
        auto obj = camera.get_object(i);
        if (obj.type != static_cast<int>(pros::AivisionDetectType::object)) continue;
        auto box = obj.object.element;
        Target target{box.xoffset + box.width / 2, box.yoffset + box.height / 2,
                      box.width, box.height, mm, obj.id};
        if (target.width < 14 || std::abs(target.x - 160) > 65 ||
            box.xoffset + box.width > 320 || box.yoffset + box.height > 240) continue;
        auto label = camera.get_class_name(obj.id);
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
    pros::AIVision camera(cameraPort);
    Track pin, cup;
    bool enabled = false;
    while (true) {
        if (!enabled) {
            enabled = camera.enable_detection_types(pros::AivisionModeType::objects) != PROS_ERR;
            if (!enabled) {
                pros::delay(500);
                continue;
            }
        }
        auto candidates = scan(camera);
        Frame confirmed{pin.update(candidates.pin), cup.update(candidates.cup)};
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
