#pragma once

#include "vecs.h"
#include "world.h"

struct Shape {
    int id;

    virtual double sdf(vec3 point) = 0;

    vec3 sdf_normal(vec3 point, mat<3> g_inv, double h = 1e-4) {
        double dx = sdf(vec3{point.x + h, point.y, point.z}) -
                    sdf(vec3{point.x - h, point.y, point.z});
        double dy = sdf(vec3{point.x, point.y + h, point.z}) -
                    sdf(vec3{point.x, point.y - h, point.z});
        double dz = sdf(vec3{point.x, point.y, point.z + h}) -
                    sdf(vec3{point.x, point.y, point.z - h});

        vec3 grad = normalize(vec3{dx, dy, dz});

        vec3 raised{0, 0, 0};
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++) raised[i] += g_inv[i][j] * grad[j];

        return normalize(raised);
    }

    virtual ~Shape() = default;
};

struct Plane : Shape {
    vec4 origin_4d;
    vec4 normal_4d;
    Manifold* m;

    Plane(vec3 origin_uvw, vec3 normal_uvw, Manifold* manifold) {
        m = manifold;
        origin_4d = m->ws(origin_uvw.x, origin_uvw.y, origin_uvw.z);
        
        std::array<vec4, 3> J = m->basis_vectors(origin_uvw);
        vec4 n4 = J[0] * normal_uvw.x + J[1] * normal_uvw.y + J[2] * normal_uvw.z;
        double len = std::sqrt(dot(n4, n4));

        if (len > 1e-8) {
            normal_4d = vec4{n4.x / len, n4.y / len, n4.z / len, n4.w / len};
        } else {
            normal_4d = vec4{0, 1, 0, 0};
        }
    }

    double sdf(vec3 point_uvw) override {
        vec4 point_4d = m->ws(point_uvw.x, point_uvw.y, point_uvw.z);
        vec4 diff = point_4d - origin_4d;
        double dist = dot(diff, normal_4d);
        return dist;
    }
};

struct Sphere : Shape {
    vec4 center_4d;
    double radius;
    Manifold* m;

    Sphere(vec3 center_uvw, double r, Manifold* manifold) {
        m = manifold;
        radius = r;
        center_4d = m->ws(center_uvw.x, center_uvw.y, center_uvw.z);
    }

    double sdf(vec3 point_uvw) override {
        vec4 point_4d = m->ws(point_uvw.x, point_uvw.y, point_uvw.z);
        vec4 diff = point_4d - center_4d;
        double chordal_dist = std::sqrt(dot(diff, diff));   // todo make this generalize to the manifold
        return chordal_dist - radius;
    }
};