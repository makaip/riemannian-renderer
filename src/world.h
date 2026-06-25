#pragma once

#include <array>
#include <cmath>
#include <vector>

#include "mats.h"
#include "vecs.h"

class Manifold {
   public:
    double h = 0.0001;

    vec4 ws(double u, double v, double w) {
        // return vec4{
        //     10 * std::cos(u),
        //     10 * std::sin(u) * std::cos(v),
        //     10 * std::sin(u) * std::sin(v) * std::cos(w),
        //     10 * std::sin(u) * std::sin(v) * std::sin(w)
        // };

        return vec4{
            std::cosh(u),
            std::sinh(u) * std::cos(v),
            std::sinh(u) * std::sin(v) * std::cos(w),
            std::sinh(u) * std::sin(v) * std::sin(w)
        };

        // return vec4{
        //     u,
        //     v,
        //     w,
        //     0
        // };
    }

    std::array<vec4, 3> basis_vectors(vec3 pos) {
        vec4 r_u = (ws(pos.x + h, pos.y, pos.z) - ws(pos.x - h, pos.y, pos.z)) / (2 * h);
        vec4 r_v = (ws(pos.x, pos.y + h, pos.z) - ws(pos.x, pos.y - h, pos.z)) / (2 * h);
        vec4 r_w = (ws(pos.x, pos.y, pos.z + h) - ws(pos.x, pos.y, pos.z - h)) / (2 * h);

        return {r_u, r_v, r_w};
    }

    mat<3> metric_tensor(vec3 pos, std::array<vec4, 3> basis) {
        vec4 r_u = basis[0];
        vec4 r_v = basis[1];
        vec4 r_w = basis[2];

        std::array l = {r_u, r_v, r_w};
        mat<3> g_ijk = mat<3>{};

        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                g_ijk[i][j] = dot(l[i], l[j]);

        return g_ijk;
    }

    vec3 proj_manifold(vec3 pos, vec4 target, int iters = 10) {
        for (int i = 0; i < iters; i++) {
            vec4 current = ws(pos.x, pos.y, pos.z);
            vec4 residual = current - target;
            
            if (dot(residual, residual) < 1e-5)
                break;
            
            std::array<vec4, 3> J = basis_vectors(pos);
            vec3 Jtr{};

            mat<3> g = metric_tensor(pos, J);
            mat<3> g_inv = inverse(g);

            for (int j = 0; j < 3; j++)
                Jtr[j] = dot(J[j], residual);
            
            vec3 delta = g_inv * (-Jtr);
            pos = pos + delta;
        }

        return pos;
    }

    std::tuple<vec3, vec3> step(vec3 pos, vec3 vel, double dt) {
        auto [ru, rv, rw] = basis_vectors(pos);
        vec4 pos4 = ws(pos.x, pos.y, pos.z);
        vec4 vel4 = ru * vel.x + rv * vel.y + rw * vel.z;

        vec4 new_pos4 = pos4 + vel4 * dt;
        vec3 new_pos = proj_manifold(pos, new_pos4);

        std::array<vec4, 3> J2 = basis_vectors(new_pos);
        mat<3> g = metric_tensor(new_pos, J2);
        mat<3> g_inv = inverse(g);

        vec3 new_vel{};
        for (int a = 0; a < 3; a++)
            for (int b = 0; b < 3; b++)
                new_vel[a] += g_inv[a][b] * dot(J2[b], vel4);

        return {new_pos, new_vel};
    }
};