#pragma once

#include "vecs.h"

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
            for (int j = 0; j < 3; j++)
                raised[i] += g_inv[i][j] * grad[j];

        return normalize(raised);
    }

    virtual ~Shape() = default;
};

struct Plane : Shape {
    vec3 normal;
    double height;

    double sdf(vec3 point) override {
        return (height + dot(normalize(normal), point));
    }
};

struct Sphere : Shape {
    vec3 position;
    double radius;

    double sdf(vec3 point) override { return norm(position - point) - radius; };
};