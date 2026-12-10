#pragma once
#include <optional>

namespace nearby {
struct Target {
    int x, y; // Pixel center, measured from top left. Image center is (160, 120).
    int width, height;
    int rangeMm; // Shared forward distance beam, not independent depth.
    int classId;
    int score;
};
struct Frame {
    std::optional<Target> pin, cup, raw;
    char label[32]{};
    bool online = false;
    std::optional<double> tagDegrees;
    int tagId = -1;
    int distance = 0;
};
void start();
Frame read();
}
