#pragma once

#include <cmath>
#include <string>
#include <sstream>
#include <iomanip>

namespace cnubs {

/**
 * @brief 2D mathematical vector for field and curve calculations.
 *
 * Fully decoupled from Qt GUI classes for reuse in robotics and embedded code.
 */
struct Vec2 {
    double x{0.0};
    double y{0.0};

    constexpr Vec2() = default;
    constexpr Vec2(double x_, double y_) : x(x_), y(y_) {}

    constexpr Vec2 operator+(const Vec2& o) const { return {x + o.x, y + o.y}; }
    constexpr Vec2 operator-(const Vec2& o) const { return {x - o.x, y - o.y}; }
    constexpr Vec2 operator*(double s) const { return {x * s, y * s}; }
    constexpr Vec2 operator/(double s) const { return {x / s, y / s}; }

    Vec2& operator+=(const Vec2& o) { x += o.x; y += o.y; return *this; }
    Vec2& operator-=(const Vec2& o) { x -= o.x; y -= o.y; return *this; }
    Vec2& operator*=(double s) { x *= s; y *= s; return *this; }
    Vec2& operator/=(double s) { x /= s; y /= s; return *this; }

    constexpr bool operator==(const Vec2& o) const {
        return (x == o.x) && (y == o.y);
    }

    constexpr bool operator!=(const Vec2& o) const {
        return !(*this == o);
    }

    [[nodiscard]] double lengthSquared() const { return x * x + y * y; }
    [[nodiscard]] double length() const { return std::sqrt(lengthSquared()); }

    [[nodiscard]] Vec2 normalized(double eps = 1e-12) const {
        double len = length();
        if (len < eps) {
            return {0.0, 0.0};
        }
        return *this / len;
    }

    [[nodiscard]] double dot(const Vec2& o) const { return x * o.x + y * o.y; }
    [[nodiscard]] double cross(const Vec2& o) const { return x * o.y - y * o.x; }
    [[nodiscard]] double distanceTo(const Vec2& o) const { return (*this - o).length(); }

    [[nodiscard]] bool isFinite() const {
        return std::isfinite(x) && std::isfinite(y);
    }

    [[nodiscard]] std::string toString(int precision = 4) const {
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(precision) << "(" << x << ", " << y << ")";
        return oss.str();
    }
};

inline constexpr Vec2 operator*(double s, const Vec2& v) {
    return {v.x * s, v.y * s};
}

} // namespace cnubs
