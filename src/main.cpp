#include <array>
#include <cmath>
#include <format>
#include <fstream>
#include <iostream>
#include <vector>

#include "mats.h"
#include "vecs.h"
#include "world.h"

class Camera {
   public:
    vec3 position;
    vec3 rotation;
};

int main() {
    World world = World{};

    vec3 pos = vec3{0.3, 0.5, 0.2};
    vec3 dir = vec3{1, 1, 1};

    vec3 accel = world.geodesic_accel(pos, dir);
    std::cout << std::format("({}, {}, {})\n", accel.x, accel.y, accel.z);

    return 0;
}
