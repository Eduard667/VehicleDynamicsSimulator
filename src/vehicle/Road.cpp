#include "vehicle/Road.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace vehicle
{
    namespace
    {

        constexpr double kPi = 3.14159265358979323846;
        constexpr double kStep = 0.5;        // centreline sample spacing [m]
        constexpr double kSlopeStep = 0.005; // finite-difference step for slopes [m]

        // Smooth 0→1→0 window over u in [0, 1]: zero at both ends, one in the middle.
        double halfCosineWindow(double u)
        {
            return 0.5 * (1.0 - std::cos(2.0 * kPi * u));
        }

        // Lateral profile: full strength across the inner 60% of the band, tapering smoothly to zero at its edge.
        double lateralProfile(double lateral, double centre, double halfWidth)
        {
            const double distance = std::fabs(lateral - centre);
            if (distance >= halfWidth)
            {
                return 0.0;
            }
            const double flatLimit = 0.6 * halfWidth;
            if (distance <= flatLimit)
            {
                return 1.0;
            }
            return 0.5 * (1.0 + std::cos(kPi * (distance - flatLimit) / (0.4 * halfWidth)));
        }

        // Contribution of one feature at track distance s and lateral offset `lateral`.
        double featureHeight(const RoadFeature &f, double s, double lateral)
        {
            if (s < f.startS || s > f.startS + f.length)
            {
                return 0.0;
            }
            const double u = (s - f.startS) / f.length;
            double along = 0.0;
            if (f.kind == RoadFeature::Kind::Ripple)
            {
                along = f.height * halfCosineWindow(u) * std::sin(2.0 * kPi * (s - f.startS) / f.period);
            }
            else
            {
                // Bump or pothole: height·½(1 − cos 2πu). Zero height and slope at both ends.
                along = f.height * halfCosineWindow(u);
            }
            return along * lateralProfile(lateral, f.lateralCentre, f.lateralHalfWidth);
        }

    } // namespace

    Road::Road(std::vector<TrackPiece> pieces, std::vector<RoadFeature> features, double halfWidth)
        : pieces_(std::move(pieces)), features_(std::move(features)), halfWidth_(halfWidth)
    {
        buildCenterline();
        buildGrid();
    }

    Road Road::defaultCourse()
    {
        std::vector<TrackPiece> pieces = {
            {80.0, 0.0, 0.0},   // straight
            {0.0, 30.0, -90.0}, // right, 90°
            {60.0, 0.0, 0.0},   // straight
            {0.0, 25.0, 100.0}, // left, 100°
            {40.0, 0.0, 0.0},   // straight
            {0.0, 40.0, 45.0},  // left, 45° (chicane)
            {0.0, 40.0, -45.0}, // right, 45°
            {120.0, 0.0, 0.0},  // straight
            {0.0, 50.0, 180.0}, // left hairpin, 180°
        };

        std::vector<RoadFeature> features;
        RoadFeature f;
        f.kind = RoadFeature::Kind::Bump;
        f.startS = 38.0;
        f.length = 1.0;
        f.height = 0.06;
        features.push_back(f); // speed bump at the start

        f.kind = RoadFeature::Kind::Pothole;
        f.startS = 62.0;
        f.length = 1.2;
        f.height = -0.05;
        f.lateralCentre = 1.4;
        f.lateralHalfWidth = 1.0;
        features.push_back(f); // pothole, left side

        f.kind = RoadFeature::Kind::Ripple;
        f.startS = 130.0;
        f.length = 45.0;
        f.height = 0.10;
        f.period = 5.0;
        f.lateralCentre = 0.0;
        f.lateralHalfWidth = 4.5;
        features.push_back(f); // rippled surface on the straight after the first corner

        f.kind = RoadFeature::Kind::Bump;
        f.startS = 240.0;
        f.length = 40.0;
        f.height = 0.35;
        f.period = 0.0;
        features.push_back(f); // long hill

        f.length = 3.0;
        f.height = 1.0;
        f.lateralHalfWidth = 4.5;
        for (double start : {355.0, 385.0, 415.0})
        {
            f.startS = start;
            features.push_back(f); // three speed bumps
        }

        f.kind = RoadFeature::Kind::Pothole;
        f.startS = 470.0;
        f.length = 1.0;
        f.height = -0.04;
        f.lateralCentre = 0.5;
        f.lateralHalfWidth = 1.2;
        features.push_back(f); // pothole on the hairpin

        f.kind = RoadFeature::Kind::Bump;
        f.startS = 520.0;
        f.length = 1.6;
        f.height = 0.07;
        f.lateralCentre = -1.0;
        f.lateralHalfWidth = 1.8;
        features.push_back(f); // kerb-like bump on the hairpin, right side

        return Road(pieces, features);
    }

    Road Road::loopCircuit()
    {
        const std::vector<TrackPiece> halfCircuit = {
            {70.0, 0.0, 0.0},  // opening straight
            {0.0, 32.0, 70.0}, // sweeping left
            {28.0, 0.0, 0.0},
            {0.0, 22.0, -50.0}, // tighter right
            {22.0, 0.0, 0.0},
            {0.0, 28.0, 75.0}, // medium left
            {32.0, 0.0, 0.0},
            {0.0, 38.0, 85.0}, // long final bend
        };

        double halfLength = 0.0;
        for (const TrackPiece &piece : halfCircuit)
        {
            if (piece.radius > 0.0)
            {
                halfLength += piece.radius * std::fabs(piece.angleDegrees) * kPi / 180.0;
            }
            else
            {
                halfLength += piece.length;
            }
        }

        std::vector<TrackPiece> pieces = halfCircuit;
        pieces.insert(pieces.end(), halfCircuit.begin(), halfCircuit.end());

        std::vector<RoadFeature> features;
        RoadFeature bump;
        bump.kind = RoadFeature::Kind::Bump;
        bump.length = 1.8;
        bump.height = 0.065;
        bump.lateralHalfWidth = 4.2;
        for (double start : {36.0, 164.0})
        {
            bump.startS = start;
            features.push_back(bump);
            bump.startS = start + halfLength;
            features.push_back(bump);
        }

        RoadFeature ripple;
        ripple.kind = RoadFeature::Kind::Ripple;
        ripple.startS = 115.0;
        ripple.length = 10.0;
        ripple.height = 0.025;
        ripple.period = 1.8;
        ripple.lateralCentre = -3.2;
        ripple.lateralHalfWidth = 0.8;
        features.push_back(ripple);
        ripple.startS += halfLength;
        features.push_back(ripple);

        RoadFeature pothole;
        pothole.kind = RoadFeature::Kind::Pothole;
        pothole.startS = 224.0;
        pothole.length = 1.2;
        pothole.height = -0.035;
        pothole.lateralCentre = 1.4;
        pothole.lateralHalfWidth = 1.0;
        features.push_back(pothole);
        pothole.startS += halfLength;
        features.push_back(pothole);

        return Road(pieces, features);
    }

    Road Road::flatStraight(double length)
    {
        return Road({TrackPiece{length, 0.0, 0.0}}, {});
    }

    Road Road::bumpyStraight(double length)
    {
        std::vector<RoadFeature> features;
        RoadFeature f;
        f.kind = RoadFeature::Kind::Bump;
        f.length = 1.0;
        f.height = 0.08;
        for (double start : {25.0, 60.0, 100.0})
        {
            f.startS = start;
            features.push_back(f);
        }
        return Road({TrackPiece{length, 0.0, 0.0}}, features);
    }

    void Road::buildCenterline()
    {
        TrackPoint p;
        points_.clear();
        points_.push_back(p);

        double s = 0.0;
        for (const TrackPiece &piece : pieces_)
        {
            const bool straight = piece.radius <= 0.0;
            const double arcAngle = piece.angleDegrees * kPi / 180.0;
            double pieceLength = piece.length;
            double totalHeading = 0.0;
            if (!straight)
            {
                pieceLength = piece.radius * std::fabs(arcAngle);
                totalHeading = arcAngle;
            }
            const int steps = std::max(1, static_cast<int>(std::ceil(pieceLength / kStep)));
            const double ds = pieceLength / steps;
            const double dHeading = totalHeading / steps;

            for (int i = 0; i < steps; ++i)
            {
                // Integrate with the mid-step heading, which is accurate for the small steps used here.
                const double mid = p.heading + 0.5 * dHeading;
                p.x += std::cos(mid) * ds;
                p.y += std::sin(mid) * ds;
                p.heading += dHeading;
                s += ds;
                p.s = s;
                points_.push_back(p);
            }
        }
        length_ = s;
    }

    void Road::buildGrid()
    {
        double minX = std::numeric_limits<double>::max();
        double minY = std::numeric_limits<double>::max();
        double maxX = -std::numeric_limits<double>::max();
        double maxY = -std::numeric_limits<double>::max();
        for (const TrackPoint &p : points_)
        {
            minX = std::min(minX, p.x);
            minY = std::min(minY, p.y);
            maxX = std::max(maxX, p.x);
            maxY = std::max(maxY, p.y);
        }
        const double margin = 2.0 * cellSize_;
        gridOriginX_ = minX - margin;
        gridOriginY_ = minY - margin;
        gridColumns_ = static_cast<int>(std::ceil((maxX - gridOriginX_ + margin) / cellSize_));
        gridRows_ = static_cast<int>(std::ceil((maxY - gridOriginY_ + margin) / cellSize_));

        cells_.assign(static_cast<std::size_t>(gridColumns_) * static_cast<std::size_t>(gridRows_), {});
        for (std::size_t i = 0; i < points_.size(); ++i)
        {
            const int column = static_cast<int>(std::floor((points_[i].x - gridOriginX_) / cellSize_));
            const int row = static_cast<int>(std::floor((points_[i].y - gridOriginY_) / cellSize_));
            cells_[cellIndex(column, row)].push_back(i);
        }
    }

    std::size_t Road::cellIndex(int column, int row) const
    {
        return static_cast<std::size_t>(row) * static_cast<std::size_t>(gridColumns_) + static_cast<std::size_t>(column);
    }

    std::size_t Road::nearestPoint(double x, double y) const
    {
        const int column = static_cast<int>(std::floor((x - gridOriginX_) / cellSize_));
        const int row = static_cast<int>(std::floor((y - gridOriginY_) / cellSize_));
        const int largestRing = std::max(gridColumns_, gridRows_) + 1;

        std::size_t best = 0;
        double bestDistanceSq = std::numeric_limits<double>::max();

        // Scan square rings of cells outwards from the query cell. Every point in ring r + 1 or further is at
        // least r·cellSize away from the query point, so once the best point found is closer than that, it is
        // the true nearest point. This makes the grid search exact, not just approximate.
        for (int ring = 0; ring <= largestRing; ++ring)
        {
            for (int dr = -ring; dr <= ring; ++dr)
            {
                for (int dc = -ring; dc <= ring; ++dc)
                {
                    if (std::max(std::abs(dr), std::abs(dc)) != ring)
                    {
                        continue; // only the cells on this ring
                    }
                    const int c = column + dc;
                    const int r = row + dr;
                    if (c < 0 || r < 0 || c >= gridColumns_ || r >= gridRows_)
                    {
                        continue;
                    }
                    for (std::size_t index : cells_[cellIndex(c, r)])
                    {
                        const double dx = points_[index].x - x;
                        const double dy = points_[index].y - y;
                        const double distanceSq = dx * dx + dy * dy;
                        if (distanceSq < bestDistanceSq)
                        {
                            bestDistanceSq = distanceSq;
                            best = index;
                        }
                    }
                }
            }
            const double safeRadius = static_cast<double>(ring) * cellSize_;
            if (bestDistanceSq <= safeRadius * safeRadius)
            {
                break;
            }
        }
        return best;
    }

    RoadProjection Road::project(double x, double y) const
    {
        const std::size_t index = nearestPoint(x, y);
        const TrackPoint &p = points_[index];
        const double dx = x - p.x;
        const double dy = y - p.y;
        const double tangentX = std::cos(p.heading);
        const double tangentY = std::sin(p.heading);

        RoadProjection result;
        result.s = p.s + dx * tangentX + dy * tangentY;
        result.lateral = -dx * tangentY + dy * tangentX; // left normal is (−sin, cos)
        return result;
    }

    double Road::heightAt(double s, double lateral) const
    {
        double height = 0.0;
        for (const RoadFeature &f : features_)
        {
            height += featureHeight(f, s, lateral);
        }
        return height;
    }

    RoadSample Road::sample(double x, double y) const
    {
        RoadSample result;
        // A road without features is flat everywhere: skip the track lookup entirely.
        if (features_.empty())
        {
            return result;
        }
        const RoadProjection here = project(x, y);
        result.height = heightAt(here.s, here.lateral);

        // Slopes along the world axes. The projection is smooth, so central differences are accurate.
        const RoadProjection east1 = project(x + kSlopeStep, y);
        const RoadProjection east0 = project(x - kSlopeStep, y);
        result.slopeX = (heightAt(east1.s, east1.lateral) - heightAt(east0.s, east0.lateral)) / (2.0 * kSlopeStep);

        const RoadProjection north1 = project(x, y + kSlopeStep);
        const RoadProjection north0 = project(x, y - kSlopeStep);
        result.slopeY = (heightAt(north1.s, north1.lateral) - heightAt(north0.s, north0.lateral)) / (2.0 * kSlopeStep);
        return result;
    }

} // namespace vehicle
