#include "editor/motion/HeadingProfile.hpp"
#include <cmath>
#include <functional>
#include <numbers>
#include <stdexcept>

namespace cnubs {
namespace {
constexpr double Pi = std::numbers::pi;
constexpr double Deg = Pi / 180.0;
double nearestAngle(double angle, double reference) {
    return reference + std::remainder(angle - reference, 2.0 * Pi);
}

// Quintic Hermite correction: initial value/derivatives, all zero at the end.
HeadingSample correctionAt(HeadingSample c, double t, double length) {
    const double a0 = c.angle, a1 = c.first * length;
    const double a2 = 0.5 * c.second * length * length;
    const double a3 = -10*a0 - 6*a1 - 3*a2;
    const double a4 = 15*a0 + 8*a1 + 3*a2;
    const double a5 = -6*a0 - 3*a1 - a2;
    return {
        a0 + t*(a1 + t*(a2 + t*(a3 + t*(a4 + t*a5)))),
        (a1 + t*(2*a2 + t*(3*a3 + t*(4*a4 + t*5*a5)))) / length,
        (2*a2 + t*(6*a3 + t*(12*a4 + t*20*a5))) / (length*length)
    };
}
}

const char* headingModeName(HeadingMode mode) {
    switch (mode) {
    case HeadingMode::Constant: return "Constant heading";
    case HeadingMode::Tangent: return "Tangent heading";
    case HeadingMode::Linear: return "Linear heading";
    case HeadingMode::Lock: return "Lock heading";
    }
    return "Unknown";
}
const char* headingModeId(HeadingMode mode) {
    switch (mode) {
    case HeadingMode::Constant: return "constant";
    case HeadingMode::Tangent: return "tangent";
    case HeadingMode::Linear: return "linear";
    case HeadingMode::Lock: return "lock";
    }
    return "unknown";
}
bool parseHeadingMode(const std::string& id, HeadingMode& mode) {
    for (auto candidate : {HeadingMode::Constant, HeadingMode::Tangent,
                           HeadingMode::Linear, HeadingMode::Lock}) {
        if (id == headingModeId(candidate)) { mode = candidate; return true; }
    }
    return false;
}

double HeadingProfile::entryBlendEnd(double start, double end) {
    return start + std::min(0.05, 0.25 * (end - start));
}

HeadingProfile::HeadingProfile(const QuarticCNUBS& spline, const HeadingPlan& plan)
    : m_spline(spline) {
    try {
        if (!spline.isValid()) { m_error = "Repair the spline before previewing heading."; return; }
        if (plan.sections.empty() || !std::isfinite(plan.initialHeadingDeg)) {
            m_error = "Heading needs at least one section and a finite initial angle."; return;
        }
        double start = spline.domainMin();
        const double domainEnd = spline.domainMax();
        HeadingSample previous{plan.initialHeadingDeg * Deg, 0.0, 0.0};
        for (size_t i = 0; i < plan.sections.size(); ++i) {
            const auto& section = plan.sections[i];
            if (!std::isfinite(section.endU) || section.endU <= start + 1e-6 ||
                section.endU > domainEnd || !std::isfinite(section.endHeadingDeg) || !std::isfinite(section.tangentOffsetDeg) ||
                !section.target.isFinite() || std::string(headingModeId(section.mode)) == "unknown") {
                m_error = "Heading sections must have finite values and increasing ends within the u domain.";
                return;
            }
            Piece piece;
            piece.start = start;
            piece.end = section.endU;
            const bool blendEntry = i > 0 && (section.mode == HeadingMode::Tangent || section.mode == HeadingMode::Lock);
            piece.blendEnd = blendEntry ? entryBlendEnd(start, piece.end) : start;
            piece.section = section;
            piece.startAngle = previous.angle;
            piece.endAngle = nearestAngle(section.endHeadingDeg * Deg, previous.angle);
            if (section.mode == HeadingMode::Tangent || section.mode == HeadingMode::Lock) {
                if (!buildReferences(piece)) {
                    m_error = "Section " + std::to_string(i + 1) + ": " + m_error;
                    return;
                }
            }
            if (i != 0) {
                const auto base = raw(piece, start);
                if (blendEntry) {
                    piece.correction = {previous.angle - base.angle,
                                        previous.first - base.first, previous.second - base.second};
                } else if (std::abs(previous.first - base.first) > 1e-7) {
                    m_requiredStops.push_back(start);
                }
            }
            previous = evaluatePiece(piece, piece.end);
            m_pieces.push_back(std::move(piece));
            start = section.endU;
        }
        if (start != domainEnd) m_error = "The final heading section must end at the end of the spline.";
    } catch (const std::domain_error& error) {
        m_error = error.what();
    }
}

Vec2 HeadingProfile::direction(const Piece& piece, double u, int order) const {
    if (piece.section.mode == HeadingMode::Tangent) return m_spline.derivative(u, order + 1);
    const Vec2 target{static_cast<float>(piece.section.target.x), static_cast<float>(piece.section.target.y)};
    return order == 0 ? target - m_spline.evaluate(u)
                      : m_spline.derivative(u, order) * -1.0;
}

bool HeadingProfile::buildReferences(Piece& piece) {
    // Adaptive angle unwrapping also catches zero tangents / target crossings.
    // Include every spline knot so short non-uniform spans are never skipped.
    auto append = [&](double u, const Vec2& d) {
        double a = std::atan2(d.y, d.x);
        if (piece.section.mode == HeadingMode::Tangent) a += piece.section.tangentOffsetDeg * Deg;
        a = nearestAngle(a, piece.referenceAngle.empty() ? piece.startAngle : piece.referenceAngle.back());
        piece.referenceU.push_back(u);
        piece.referenceAngle.push_back(a);
    };
    auto good = [](const Vec2& d) { return d.isFinite() && d.length() >= 1e-6; };
    std::function<bool(double, double, int)> refine = [&](double a, double b, int depth) {
        const double mid = (a + b) / 2;
        const Vec2 da = direction(piece, a), dm = direction(piece, mid), db = direction(piece, b);
        if (!good(da) || !good(dm) || !good(db)) return false;
        const double minLength = std::min({da.length(), dm.length(), db.length()});
        const double variation = std::max({direction(piece, a, 1).length(),
            direction(piece, mid, 1).length(), direction(piece, b, 1).length()}) * (b-a);
        if (variation > 0.4 * minLength) {
            if (depth >= 22) return false;
            return refine(a, mid, depth+1) && refine(mid, b, depth+1);
        }
        append(mid, dm);
        append(b, db);
        return true;
    };
    std::vector<double> stops{piece.start, piece.end};
    for (double knot : m_spline.knots()) {
        if (knot > piece.start && knot < piece.end) stops.push_back(knot);
    }
    // A modest initial grid bounds work per interval even on looping paths.
    for (int i = 1; i < 64; ++i) stops.push_back(piece.start + (piece.end-piece.start)*i/64.0);
    std::sort(stops.begin(), stops.end());
    stops.erase(std::unique(stops.begin(), stops.end()), stops.end());
    if (!good(direction(piece, piece.start))) {
        m_error = "Heading is undefined: zero tangent or robot located at its target."; return false;
    }
    append(piece.start, direction(piece, piece.start));
    for (size_t i = 1; i < stops.size(); ++i) {
        // Check both sides of interior knots for discontinuous directions.
        const double leftU = std::nextafter(stops[i], stops[i-1]);
        if (!refine(stops[i-1], leftU, 0)) {
            m_error = "Heading is undefined or singular. Move the target off the path or repair a zero tangent.";
            return false;
        }
        const auto left = direction(piece, leftU), right = direction(piece, stops[i]);
        if (!good(right) || std::abs(std::atan2(left.cross(right), left.dot(right))) > 1e-5) {
            m_error = "Heading direction jumps at a spline knot. Use a smoother path."; return false;
        }
        append(stops[i], right);
    }
    return true;
}

HeadingSample HeadingProfile::raw(const Piece& piece, double u) const {
    if (piece.section.mode == HeadingMode::Constant)
        return {constantHeading({static_cast<float>(piece.startAngle / Deg)}) * Deg, 0, 0};
    if (piece.section.mode == HeadingMode::Linear) {
        const double length = piece.end-piece.start, t = (u-piece.start)/length;
        const LinearHeadingSetting settings{static_cast<float>(piece.startAngle / Deg),
                                            static_cast<float>(piece.endAngle / Deg)};
        return {linearHeading(settings, static_cast<float>(t)) * Deg,
                (piece.endAngle-piece.startAngle)/length, 0.0};
    }
    const auto d = direction(piece, u), d1 = direction(piece, u, 1), d2 = direction(piece, u, 2);
    const double norm2 = d.lengthSquared();
    auto it = std::lower_bound(piece.referenceU.begin(), piece.referenceU.end(), u);
    size_t index = static_cast<size_t>(it-piece.referenceU.begin());
    if (index == piece.referenceU.size()) --index;
    const double offset = piece.section.mode == HeadingMode::Tangent ? piece.section.tangentOffsetDeg * Deg : 0.0;
    // Motion headings are in degrees; the visualizer stores radians and retains
    // its section continuity, unwrapping and entry blending.
    const float degrees = piece.section.mode == HeadingMode::Tangent
        ? tangentHeading({static_cast<float>(offset / Deg)}, static_cast<float>(d.x), static_cast<float>(d.y))
        : lockHeading({{static_cast<float>(piece.section.target.x), static_cast<float>(piece.section.target.y)}},
                      {static_cast<float>(m_spline.evaluate(u).x), static_cast<float>(m_spline.evaluate(u).y)});
    const double angle = nearestAngle(degrees * Deg, piece.referenceAngle[index]);
    return {angle, d.cross(d1)/norm2,
            d.cross(d2)/norm2 - 2*d.dot(d1)*d.cross(d1)/(norm2*norm2)};
}

HeadingSample HeadingProfile::evaluatePiece(const Piece& piece, double u) const {
    auto value = raw(piece, u);
    if (u < piece.blendEnd) {
        const double length = piece.blendEnd-piece.start;
        const auto c = correctionAt(piece.correction, (u-piece.start)/length, length);
        value.angle += c.angle; value.first += c.first; value.second += c.second;
    }
    return value;
}

HeadingSample HeadingProfile::evaluate(double u) const {
    if (!valid() || !std::isfinite(u)) throw std::invalid_argument("Cannot evaluate an invalid heading profile.");
    u = std::clamp(u, m_pieces.front().start, m_pieces.back().end);
    for (const auto& piece : m_pieces) {
        if (u < piece.end) return evaluatePiece(piece, u);
    }
    return evaluatePiece(m_pieces.back(), u);
}

} // namespace cnubs
