#pragma once
#include <cmath>

struct Vec3 {
    float x, y, z;

    Vec3() : x(0), y(0), z(0) {}
    Vec3(float x_, float y_, float z_) : x(x_), y(y_), z(z_) {}

    Vec3 operator+(const Vec3& o) const {
        return { x + o.x, y + o.y, z + o.z };
    }

    Vec3 operator-(const Vec3& o) const {
        return { x - o.x, y - o.y, z - o.z };
    }

    Vec3 operator*(float s) const {
        return { x * s, y * s, z * s };
    }

    Vec3 operator*(const Vec3& o) const {
        return { x * o.x, y * o.y, z * o.z };
    }

    Vec3 operator/(float s) const {
        return { x / s, y / s, z / s };
    }

    float dot(const Vec3& o) const {
        return x * o.x + y * o.y + z * o.z;
    }

    Vec3 cross(const Vec3& o) const {
        return {
            y * o.z - z * o.y,
            z * o.x - x * o.z,
            x * o.y - y * o.x
        };
    }

    float length() const {
        return sqrtf(dot(*this));
    }

    Vec3 normalized() const {
        float l = length();
        if (l < 1e-6f) return { 0, 0, 0 };
        return *this / l;
    }
};
struct Ray {
    Vec3 origin;
    Vec3 dir;

    Ray(const Vec3& o, const Vec3& d)
        : origin(o), dir(d.normalized()) {
    }
};
