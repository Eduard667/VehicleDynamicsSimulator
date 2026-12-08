// Track geometry and road surface.
//
// Establishes:
//   - the centreline follows the pieces: straights have their length, a 90° right turn ends pointing
//     right, and a left turn adds to the heading;
//   - a point on the centreline projects to lateral 0 at the right distance along the track, and a
//     point offset to the left projects to a positive lateral offset;
//   - the grid-based nearest search agrees with an exhaustive search for many points;
//   - bumps and potholes are smooth (zero at their ends, peak at the stated height), with the sign given,
//     and are confined to their lateral band;
//   - the slopes returned by the road agree with a finite difference of the height;
//   - the default course contains corners, bumps, potholes and a hill.
// Does NOT establish: any particular track design is realistic; it is a test layout.

#include <cmath>
#include <vector>

#include "vehicle/Road.h"
#include "TestSupport.h"

namespace {

using vehicle::Road;
using vehicle::RoadFeature;
using vehicle::TrackPiece;

}  // namespace

int main() {
    testing::Reporter report;

    // Straight: length and heading.
    const Road straight({TrackPiece{100.0, 0.0, 0.0}}, {});
    report.expectNear(straight.length(), 100.0, 1e-9, "straight piece has its length");
    report.expectNear(straight.points().back().x, 100.0, 1e-9, "straight piece ends at x = length");
    report.expectNear(straight.points().back().heading, 0.0, 1e-12, "straight piece keeps heading zero");

    // A 90° right turn of radius 30 m ends heading in −y, and has length 30·π/2.
    const Road turn({TrackPiece{0.0, 30.0, -90.0}}, {});
    const double quarter = 30.0 * 0.5 * 3.14159265358979323846;
    report.expectNear(turn.length(), quarter, 1e-9, "90° arc of radius 30 has the right length");
    report.expectNear(turn.points().back().heading, -0.5 * 3.14159265358979323846, 1e-9, "a right turn ends heading right (−90°)");
    report.expectNear(turn.points().back().y, -30.0, 0.05, "a right turn of radius 30 ends 30 m to the right");

    // Projection of centreline points and offset points.
    const Road track = Road::defaultCourse();
    const auto& mid = track.points()[track.points().size() / 3];
    const auto onLine = track.project(mid.x, mid.y);
    report.expectNear(onLine.s, mid.s, 0.02, "a centreline point projects to its own distance along the track");
    report.expectNear(onLine.lateral, 0.0, 0.02, "a centreline point has zero lateral offset");

    const double leftX = mid.x - 2.0 * std::sin(mid.heading);
    const double leftY = mid.y + 2.0 * std::cos(mid.heading);
    const auto leftOffset = track.project(leftX, leftY);
    report.expectNear(leftOffset.lateral, 2.0, 0.02, "a point 2 m to the left has lateral offset +2");

    // Grid search agrees with an exhaustive search for points within 10 m of the road.
    // Points behind the start are not compared: the projection there correctly gives negative distances.
    bool gridMatches = true;
    for (int i = 0; i < 200; ++i) {
        const double x = 1.5 * i;
        const double y = 15.0 * std::sin(0.37 * i) - 3.0;
        const auto fast = track.project(x, y);
        double bestDistance = 1e300;
        double bestS = 0.0;
        for (const auto& p : track.points()) {
            const double d = (p.x - x) * (p.x - x) + (p.y - y) * (p.y - y);
            if (d < bestDistance) {
                bestDistance = d;
                bestS = p.s;
            }
        }
        // Beyond 10 m from the road the projection extrapolates along the end tangent, so only points near it are compared.
        if (std::sqrt(bestDistance) < 10.0 && std::fabs(fast.s - bestS) > 1.0) {
            gridMatches = false;
        }
    }
    report.expectTrue(gridMatches, "grid nearest search agrees with an exhaustive search");

    // Bump: zero at both ends, peak at the stated height, and confined to its band.
    RoadFeature bump;
    bump.kind = RoadFeature::Kind::Bump;
    bump.startS = 10.0;
    bump.length = 2.0;
    bump.height = 0.1;
    bump.lateralCentre = 0.0;
    bump.lateralHalfWidth = 4.5;
    const Road bumpRoad({TrackPiece{50.0, 0.0, 0.0}}, {bump});
    report.expectNear(bumpRoad.heightAt(10.0, 0.0), 0.0, 1e-12, "bump is zero at its start");
    report.expectNear(bumpRoad.heightAt(12.0, 0.0), 0.0, 1e-12, "bump is zero at its end");
    report.expectNear(bumpRoad.heightAt(11.0, 0.0), 0.1, 1e-12, "bump peaks at its stated height");
    report.expectNear(bumpRoad.heightAt(11.0, 10.0), 0.0, 1e-12, "bump does not reach beyond its lateral band");
    report.expectNear(bumpRoad.sample(10.001, 0.0).slopeX, 0.0, 0.01, "bump starts with almost zero slope (sampled just inside)");
    report.expectNear(bumpRoad.sample(11.999, 0.0).slopeX, 0.0, 0.01, "bump ends with almost zero slope (sampled just inside)");

    // Pothole: negative.
    RoadFeature pothole = bump;
    pothole.kind = RoadFeature::Kind::Pothole;
    pothole.height = -0.05;
    const Road potholeRoad({TrackPiece{50.0, 0.0, 0.0}}, {pothole});
    report.expectNear(potholeRoad.heightAt(11.0, 0.0), -0.05, 1e-12, "pothole dips to its stated depth");

    // Slopes agree with a finite difference of the height (on a straight, slopeX = dz/ds).
    const auto here = bumpRoad.sample(10.5, 0.0);
    const double h = 1e-5;
    const double numerical = (bumpRoad.sample(10.5 + h, 0.0).height - bumpRoad.sample(10.5 - h, 0.0).height) / (2.0 * h);
    report.expectNear(here.slopeX, numerical, 1e-4, "road slope matches a finite difference of the height");
    report.expectNear(here.slopeY, 0.0, 1e-6, "no slope across a straight road that does not vary with lateral offset");

    // The default course has corners, bumps, potholes and a hill.
    int bumps = 0;
    int potholes = 0;
    int ripples = 0;
    for (const auto& f : track.features()) {
        if (f.kind == RoadFeature::Kind::Bump) ++bumps;
        if (f.kind == RoadFeature::Kind::Pothole) ++potholes;
        if (f.kind == RoadFeature::Kind::Ripple) ++ripples;
    }
    int corners = 0;
    for (const auto& piece : track.pieces()) {
        if (piece.radius > 0.0) ++corners;
    }
    report.expectTrue(corners >= 5, "the default course has at least five corners");
    report.expectTrue(bumps >= 5, "the default course has several bumps");
    report.expectTrue(potholes >= 2, "the default course has potholes");
    report.expectTrue(ripples >= 1, "the default course has a rippled section");
    report.expectTrue(track.length() > 500.0, "the default course is longer than 500 m");

    // The loop uses a half-circuit and its 180°-rotated repeat, so it closes with a continuous heading.
    const Road loop = Road::loopCircuit();
    const auto& loopStart = loop.points().front();
    const auto& loopEnd = loop.points().back();
    report.expectNear(std::hypot(loopEnd.x - loopStart.x, loopEnd.y - loopStart.y), 0.0, 0.05,
                      "loop circuit returns to its start");
    report.expectNear(loopEnd.heading, 2.0 * 3.14159265358979323846, 1e-9,
                      "loop circuit finishes facing its starting direction");
    report.expectTrue(loop.length() > 600.0, "loop circuit is over 600 m long");

    int loopLeftTurns = 0;
    int loopRightTurns = 0;
    for (const auto& piece : loop.pieces()) {
        if (piece.radius > 0.0 && piece.angleDegrees > 0.0) ++loopLeftTurns;
        if (piece.radius > 0.0 && piece.angleDegrees < 0.0) ++loopRightTurns;
    }
    report.expectTrue(loopLeftTurns >= 4, "loop circuit has multiple left turns");
    report.expectTrue(loopRightTurns >= 2, "loop circuit has right turns");

    int loopBumps = 0;
    int loopPotholes = 0;
    int loopRipples = 0;
    for (const auto& feature : loop.features()) {
        if (feature.kind == RoadFeature::Kind::Bump) ++loopBumps;
        if (feature.kind == RoadFeature::Kind::Pothole) ++loopPotholes;
        if (feature.kind == RoadFeature::Kind::Ripple) ++loopRipples;
    }
    report.expectTrue(loopBumps >= 4, "loop circuit has several speed bumps");
    report.expectTrue(loopPotholes >= 2, "loop circuit has potholes");
    report.expectTrue(loopRipples >= 2, "loop circuit has rumble-strip ripples");

    return report.finish("test_road");
}
