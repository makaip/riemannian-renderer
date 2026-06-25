#pragma once

#define _USE_MATH_DEFINES

#include <algorithm>
#include <cmath>
#include <ranges>
#include <vector>

#include "mats.h"
#include "shapes.h"
#include "utils.h"
#include "vecs.h"
#include "world.h"

double STEP_SIZE = 1e-1;
double HIT_DIST = 1e-1;
double MAX_DEPTH = 100;

struct Ray {
    vec3 pos;
    vec3 dir;
};

class Camera {
   public:
    vec3 position;
    vec3 rotation;

    int image_width;
    int image_height;

    double fov = 120;


    std::tuple<bool, vec3> march_ray(Manifold& manifold,
                                     std::vector<std::unique_ptr<Shape>>& scene,
                                     vec3 pos, vec3 dir) {
        bool hit = false;
        vec3 norm{0, 0, 0};

        vec3 tmp_pos = pos;
        vec3 tmp_dir = dir;
        int steps = 0;

        while (steps < MAX_DEPTH) {
            double min_dist = 1e10;
            Shape* closest_shape = nullptr;

            for (const std::unique_ptr<Shape>& shape : scene) {
                double dist = shape->sdf(tmp_pos);
                if (dist < min_dist) {
                    min_dist = dist;
                    closest_shape = shape.get();
                }
            }

            if (min_dist < HIT_DIST) {
                std::array<vec4, 3> basis = manifold.basis_vectors(tmp_pos);
                mat<3> g = manifold.metric_tensor(tmp_pos, basis);
                norm = closest_shape->sdf_normal(tmp_pos, inverse(g));
                hit = true;
                break;
            }

            double dt = std::min(min_dist * 0.8, 0.4);
            if (dt < 1e-4) dt = 1e-4;

            auto [new_pos, new_dir] = manifold.step(tmp_pos, tmp_dir, dt);

            tmp_pos = new_pos;
            tmp_dir = new_dir;
            steps++;
        }

        return {hit, norm};
    }

    void render(Manifold& manifold, std::vector<std::unique_ptr<Shape>>& scene,
                std::vector<uint32_t>& pixels) {
        init();

#pragma omp parallel for
        for (int y = 0; y < image_height; y++) {
            for (int x = 0; x < image_width; x++) {
                vec3 rpos = p00 + (x * pdu) + (y * pdv);
                vec3 rdir = normalize(rpos - position);

                int r = 1;
                int g = 1;
                int b = 1;
                int a = 255;

                auto [hit, norm] = march_ray(manifold, scene, rpos, rdir);
                if (hit) {
                    r = std::clamp(static_cast<int>((norm.x * 0.5 + 0.5) * 255),
                                   0, 255);
                    g = std::clamp(static_cast<int>((norm.y * 0.5 + 0.5) * 255),
                                   0, 255);
                    b = std::clamp(static_cast<int>((norm.z * 0.5 + 0.5) * 255),
                                   0, 255);
                }

                uint32_t hexValue = packRGBAasARGB(r, g, b, 255);
                pixels[y * image_width + x] = hexValue;
            }
        }
    }

   private:
    // referencing chapter 12 of RTIOW
    // https://raytracing.github.io/books/RayTracingInOneWeekend.html#positionablecamera

    vec3 p00;
    vec3 pdu;
    vec3 pdv;

    void init() {
        double th = fov * (M_PI / 180.0);
        double h = std::tan(th / 2);

        double vh = 2.0 * h;
        double vw = vh * (static_cast<double>(image_width) / image_height);

        vec3 vu{vw, 0, 0};
        vec3 vv{0, -vh, 0};

        pdu = vu / image_width;
        pdv = vv / image_height;

        vec3 vul = position - vec3{0, 0, 1} - vu / 2 - vv / 2;
        p00 = vul + 0.5 * (pdu + pdv);
    }
};