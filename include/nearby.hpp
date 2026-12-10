#pragma once
#include <optional>

namespace nearby {
struct Target {
    int x, y; // Pixel center, measured from top left. Image center is (160, 120).
    int width, height;
    int rangeMm; // Shared forward distance beam, not independent depth.
    int classId;
};
struct Frame {
    std::optional<Target> pin, cup;
};
void start();
Frame read();
}
