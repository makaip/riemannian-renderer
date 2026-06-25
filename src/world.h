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
        //     std::cos(u), 
        //     std::sin(u) * std::cos(v),
        //     std::sin(u) * std::sin(v) * std::cos(w),
        //     std::sin(u) * std::sin(v) * std::sin(w)
        // };

        return vec4{
            u, 
            (1 + (v * v)) / (1 - (v * v)),
            (2 * w) / (1 - (w * w)),
            (1 + (w * w)) / (1 - (w * w))
        };

        // return vec4{
        //     u,
        //     v,
        //     w,
        //     0
        // };
    }

    std::tuple<vec4, vec4, vec4> basis_vectors(double u, double v, double w) {
        vec4 r_u = (ws(u + h, v, w) - ws(u - h, v, w)) / (2 * h);
        vec4 r_v = (ws(u, v + h, w) - ws(u, v - h, w)) / (2 * h);
        vec4 r_w = (ws(u, v, w + h) - ws(u, v, w - h)) / (2 * h);

        return {r_u, r_v, r_w};
    }

    mat<3> metric_tensor(double u, double v, double w) {
        auto [r_u, r_v, r_w] = basis_vectors(u, v, w);

        std::array l = {r_u, r_v, r_w};
        mat<3> g_ijk = mat<3>{};

        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                g_ijk[i][j] = dot(l[i], l[j]);

        return g_ijk;
    }

    // deriv wrt axis at index k
    mat<3> dg(double u, double v, double w, int k) {
        double coords[3] = {u, v, w};

        coords[k] += h;
        mat<3> gp = metric_tensor(coords[0], coords[1], coords[2]);

        coords[k] -= 2 * h;
        mat<3> gm = metric_tensor(coords[0], coords[1], coords[2]);

        mat<3> result{};
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                result[i][j] = (gp[i][j] - gm[i][j]) / (2 * h);

        return result;
    }

    // access gamma^k_ij via gamma[k][i][j]
    std::array<mat<3>, 3> christoffels(double u, double v, double w) {
        mat<3> dgu = dg(u, v, w, 0);
        mat<3> dgv = dg(u, v, w, 1);
        mat<3> dgw = dg(u, v, w, 2);

        mat<3>* dg_k[3] = {&dgu, &dgv, &dgw};

        mat<3> g = metric_tensor(u, v, w);
        mat<3> g_inv = inverse(g);

        std::array<mat<3>, 3> Gamma{};

        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                for (int k = 0; k < 3; k++) {
                    double br = 0.5 * ((*dg_k[i])[j][k] + (*dg_k[j])[i][k] -
                                       (*dg_k[k])[i][j]);

                    for (int l = 0; l < 3; l++)
                        Gamma[k][i][j] += g_inv[k][l] * br;
                }

        return Gamma;
    }

    vec3 geodesic_accel(const vec3& pos, const vec3& vel) {
        auto Gamma = christoffels(pos.x, pos.y, pos.z);
        vec3 accel{0, 0, 0};

        for (int k = 0; k < 3; k++)
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    accel[k] -= Gamma[k][i][j] * vel[i] * vel[j];

        return accel;
    }

    std::tuple<vec3, vec3> rk4_step(vec3 pos, vec3 vel, double dt) {
        auto deriv = [&](const vec3& p, const vec3& v) -> std::tuple<vec3, vec3> {
            return {v, geodesic_accel(p, v)};
        };

        auto [k1p, k1v] = deriv(pos, vel);
        auto [k2p, k2v] = deriv(pos + k1p * (dt / 2), vel + k1v * (dt / 2));
        auto [k3p, k3v] = deriv(pos + k2p * (dt / 2), vel + k2v * (dt / 2));
        auto [k4p, k4v] = deriv(pos + k3p * dt, vel + k3v * dt);

        return {pos + (k1p + k2p * 2 + k3p * 2 + k4p) * (dt / 6),
                vel + (k1v + k2v * 2 + k3v * 2 + k4v) * (dt / 6)};
    }
};