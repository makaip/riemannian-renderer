#include <iostream>
#include <vector>
#include <cmath>
#include <fstream>
#include <array>

#include "vecs.h"
#include "mats.h"

double h = 0.0001;

class Camera
{
public:
    vec3 position;
    vec3 rotation;
};

class World
{
public:
    vec4 ws(double u, double v, double w)
    {
        return vec4{
            u, v, w, 1};
    }

    std::tuple<vec4, vec4, vec4> basis_vectors(double u, double v, double w)
    {
        vec4 r_u = (ws(u + h, v, w) - ws(u - h, v, w)) / (2 * h);
        vec4 r_v = (ws(u, v + h, w) - ws(u, v - h, w)) / (2 * h);
        vec4 r_w = (ws(u, v, w + h) - ws(u, v, w - h)) / (2 * h);

        return {r_u, r_v, r_w};
    }

    mat<3> metric_tensor(double u, double v, double w)
    {
        auto [r_u, r_v, r_w] = basis_vectors(u, v, w);

        std::array l = {r_u, r_v, r_w};
        mat<3> g_ijk = mat<3>{};

        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                g_ijk[i][j] = dot(l[i], l[j]);

        return g_ijk;
    }
};

int main()
{
    std::cout << "hi";
    return 0;
}
