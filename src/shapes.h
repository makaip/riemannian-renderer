#include "vecs.h"

struct Shape
{
    int id;

    virtual double sdf(vec3 point) {};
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

    double sdf(vec3 point) override {
        return norm(position - point) - radius;
    };
};