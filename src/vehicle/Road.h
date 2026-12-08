#pragma once

#include <cstddef>
#include <vector>

namespace vehicle
{

    // One piece of the centreline. A straight has radius == 0 and uses `length`.
    // An arc has a radius and a signed angle in degrees: positive turns left, negative turns right.
    struct TrackPiece
    {
        double length = 0.0;
        double radius = 0.0;
        double angleDegrees = 0.0;
    };

    // A bump (positive), pothole (negative), or sinusoidal ripple along the track.
    // Each feature runs from `startS` to `startS + length` along the track, and spans a band across the
    // road: `lateralCentre` (positive = left of the centreline) and `lateralHalfWidth` (its reach).
    struct RoadFeature
    {
        enum class Kind
        {
            Bump,
            Pothole,
            Ripple
        };
        Kind kind = Kind::Bump;
        double startS = 0.0;           // distance along the track where the feature begins [m]
        double length = 1.0;           // [m]
        double height = 0.05;          // peak height (negative for a pothole; ripple amplitude) [m]
        double period = 3.0;           // ripple wavelength [m]; unused for bumps and potholes
        double lateralCentre = 0.0;    // [m]
        double lateralHalfWidth = 4.5; // [m]
    };

    // A point on the centreline: world position, heading (direction of travel), and distance along the track.
    struct TrackPoint
    {
        double x = 0.0;
        double y = 0.0;
        double heading = 0.0;
        double s = 0.0;
    };

    // Surface height and slopes at a world point. slopeX = dz/dx and slopeY = dz/dy.
    struct RoadSample
    {
        double height = 0.0;
        double slopeX = 0.0;
        double slopeY = 0.0;
    };

    // Where a world point lies relative to the track.
    struct RoadProjection
    {
        double s = 0.0;       // distance along the track [m]
        double lateral = 0.0; // signed distance from the centreline, positive = left [m]
    };

    // A road: a centreline built from straights and arcs, with surface features along it.
    //
    // The surface height is z(s, lateral), where s is the distance along the centreline and lateral is
    // the offset from it. For a world point, the nearest centreline sample gives s and lateral (a spatial
    // grid makes the search fast). Slopes come from central differences on the height.
    class Road
    {
    public:
        Road(std::vector<TrackPiece> pieces, std::vector<RoadFeature> features, double halfWidth = 4.5);

        // Presets: a varied course, a closed loop circuit, a flat straight, and a bumpy straight.
        static Road defaultCourse();
        static Road loopCircuit();
        static Road flatStraight(double length);
        static Road bumpyStraight(double length);

        RoadSample sample(double x, double y) const;
        RoadProjection project(double x, double y) const;
        double heightAt(double s, double lateral) const;

        double length() const noexcept { return length_; }
        double halfWidth() const noexcept { return halfWidth_; }
        const std::vector<TrackPoint> &points() const noexcept { return points_; }
        const std::vector<TrackPiece> &pieces() const noexcept { return pieces_; }
        const std::vector<RoadFeature> &features() const noexcept { return features_; }

    private:
        void buildCenterline();
        void buildGrid();
        std::size_t nearestPoint(double x, double y) const;
        std::size_t cellIndex(int column, int row) const;

        std::vector<TrackPiece> pieces_;
        std::vector<RoadFeature> features_;
        double halfWidth_;
        double length_ = 0.0;
        std::vector<TrackPoint> points_;

        // Spatial grid over the centreline, for finding the nearest sample quickly.
        double cellSize_ = 5.0;
        double gridOriginX_ = 0.0;
        double gridOriginY_ = 0.0;
        int gridColumns_ = 0;
        int gridRows_ = 0;
        std::vector<std::vector<std::size_t>> cells_;
    };

} // namespace vehicle
