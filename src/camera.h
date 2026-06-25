#define _USE_MATH_DEFINES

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

    int image_width = 640;
    int image_height = 400;

    double fov = 90;

    vec3 march_ray() {}
    void render() {}

   private:
   // referencing chapter 12 of RTIOW
   // https://raytracing.github.io/books/RayTracingInOneWeekend.html#positionablecamera
   
    vec3 p00;
    vec3 pdu;
    vec3 pdv;

    void init() {
        double th = fov * (M_PI / 180.0);
        h = std::tan(th / 2);

        double vh = 2.0;
        double vw = vh * (static_cast<double>(image_width) / image_height);

        vec3 vu{vw, 0, 0};
        vec3 vv{0, -vh, 0};

        pdu = vu / image_width;
        pdv = vv / image_height;

        vec3 vul = position - vec3{0, 0, 1} - vu / 2 - vv / 2;
        p00 = vul + 0.5 * (pdu + pdv);
    }
};