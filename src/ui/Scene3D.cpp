#include "ui/Scene3D.h"

#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <vector>

#include "vehicle/Road.h"

namespace ui
{
    namespace
    {

        using vehicle::Mat3;
        using vehicle::Vec3;
        using vehicle::VehicleModel;
        using vehicle::VehicleState;

        constexpr double kPi = 3.14159265358979323846;
        constexpr double kWheelRadius = 0.31;
        constexpr double kTileSize = 8.0;      // ground tile size [m]
        constexpr double kGroundRange = 110.0; // how far the ground is drawn from the car [m]
        constexpr double kRoadBehind = 60.0;   // road drawn behind the car [m]
        constexpr double kRoadAhead = 200.0;   // road drawn ahead of the car [m]

        const char *kCameraNames[kCameraModeCount] = {"Chase", "Side (left)", "Side (right)", "Top down", "Cabin", "Orbit"};

        struct Camera
        {
            Vec3 position;
            Vec3 forward;
            Vec3 right;
            Vec3 up;
            double focal = 500.0;
            double centreX = 0.0;
            double centreY = 0.0;
            double nearPlane = 0.5;
        };

        struct Face
        {
            std::vector<Vec3> corners;
            ImU32 colour = 0;
        };

        void addFace(std::vector<Face> &faces, std::initializer_list<Vec3> corners, ImU32 colour)
        {
            faces.push_back(Face{std::vector<Vec3>(corners), colour});
        }

        struct ProjectedFace
        {
            std::vector<ImVec2> points;
            double depth = 0.0;
            ImU32 colour = 0;
        };

        Vec3 unitVector(const Vec3 &v)
        {
            const double length = vehicle::norm(v);
            if (length < 1e-12)
            {
                return Vec3{1.0, 0.0, 0.0};
            }
            return (1.0 / length) * v;
        }

        // A camera that looks from `eye` towards `target`. `upHint` decides which way is up on screen.
        Camera lookAt(const Vec3 &eye, const Vec3 &target, const Vec3 &upHint, ImVec2 origin, ImVec2 size, double focalScale)
        {
            Camera cam;
            cam.position = eye;
            cam.forward = unitVector(target - eye);
            cam.right = unitVector(vehicle::cross(cam.forward, upHint));
            cam.up = vehicle::cross(cam.right, cam.forward);
            cam.focal = focalScale * size.y;
            cam.centreX = origin.x + 0.5 * size.x;
            cam.centreY = origin.y + 0.5 * size.y;
            return cam;
        }

        // Builds the camera for the chosen mode. The car's pose defines the reference frame.
        Camera buildCamera(CameraMode mode, const VehicleModel &car, const OrbitView &orbit, ImVec2 origin, ImVec2 size)
        {
            const VehicleState &s = car.state();
            const Vec3 heading{std::cos(s.euler.z), std::sin(s.euler.z), 0.0};
            const Vec3 left{-std::sin(s.euler.z), std::cos(s.euler.z), 0.0};
            const Vec3 up{0.0, 0.0, 1.0};
            const Mat3 r = vehicle::rotationFromEuler(s.euler.x, s.euler.y, s.euler.z);

            Camera cam;
            if (mode == CameraMode::Chase)
            {
                cam = lookAt(s.position - 5.5 * heading + Vec3{0.0, 0.0, 1.6}, s.position + Vec3{0.0, 0.0, 0.7} + 8.0 * heading,
                             up, origin, size, 0.95);
            }
            else if (mode == CameraMode::SideLeft)
            {
                cam = lookAt(s.position + 7.0 * left + Vec3{0.0, 0.0, 1.4}, s.position + Vec3{0.0, 0.0, 0.4}, up, origin, size, 0.95);
            }
            else if (mode == CameraMode::SideRight)
            {
                cam = lookAt(s.position - 7.0 * left + Vec3{0.0, 0.0, 1.4}, s.position + Vec3{0.0, 0.0, 0.4}, up, origin, size, 0.95);
            }
            else if (mode == CameraMode::TopDown)
            {
                // Looking straight down, with the car's heading pointing up the screen.
                cam = lookAt(s.position + Vec3{0.0, 0.0, 5.0}, s.position, heading, origin, size, 0.95);
            }
            else if (mode == CameraMode::Cabin)
            {
                // The driver's eyes: behind and above the front axle, looking along the car, with the car's roll and pitch.
                const Vec3 eye = s.position + vehicle::rotate(r, Vec3{0.35, 0.28, 0.72});
                const Vec3 forwardBody = vehicle::rotate(r, Vec3{1.0, 0.0, 0.0});
                const Vec3 roofBody = vehicle::rotate(r, up);
                cam = lookAt(eye, eye + forwardBody, roofBody, origin, size, 0.85);
                cam.nearPlane = 0.15;
            }
            else
            {
                // Orbit: around the car, at the chosen azimuth relative to its heading, elevation and distance.
                const double azimuth = s.euler.z + orbit.azimuth;
                const Vec3 target = s.position + Vec3{0.0, 0.0, 0.5};
                const Vec3 eye = target + orbit.distance * Vec3{std::cos(orbit.elevation) * std::cos(azimuth),
                                                                std::cos(orbit.elevation) * std::sin(azimuth),
                                                                std::sin(orbit.elevation)};
                cam = lookAt(eye, target, up, origin, size, 0.95);
            }
            return cam;
        }

        // Projects a world point. Returns false when the point is behind (or too close to) the camera.
        bool project(const Camera &cam, const Vec3 &point, ImVec2 &screen, double &depth)
        {
            const Vec3 relative = point - cam.position;
            depth = vehicle::dot(relative, cam.forward);
            if (depth < cam.nearPlane)
            {
                return false;
            }
            screen.x = static_cast<float>(cam.centreX + cam.focal * vehicle::dot(relative, cam.right) / depth);
            screen.y = static_cast<float>(cam.centreY - cam.focal * vehicle::dot(relative, cam.up) / depth);
            return true;
        }

        bool projectFace(const Camera &cam, const Face &face, ProjectedFace &out)
        {
            out.points.clear();
            double depthSum = 0.0;
            for (const Vec3 &corner : face.corners)
            {
                ImVec2 screen;
                double depth = 0.0;
                if (!project(cam, corner, screen, depth))
                {
                    return false; // any corner behind the camera: skip the whole face
                }
                out.points.push_back(screen);
                depthSum += depth;
            }
            out.depth = depthSum / static_cast<double>(face.corners.size());
            out.colour = face.colour;
            return true;
        }

        // Draws faces from the farthest to the nearest.
        void drawSortedFaces(ImDrawList *drawList, const Camera &cam, const std::vector<Face> &faces)
        {
            std::vector<ProjectedFace> projected;
            projected.reserve(faces.size());
            for (const Face &face : faces)
            {
                ProjectedFace pf;
                if (projectFace(cam, face, pf))
                {
                    projected.push_back(pf);
                }
            }
            std::sort(projected.begin(), projected.end(),
                      [](const ProjectedFace &a, const ProjectedFace &b)
                      { return a.depth > b.depth; });
            for (const ProjectedFace &pf : projected)
            {
                drawList->AddConvexPolyFilled(pf.points.data(), static_cast<int>(pf.points.size()), pf.colour);
            }
        }

        // Scales an RGB colour by a brightness factor.
        ImU32 shade(int red, int green, int blue, double brightness, int alpha = 255)
        {
            const double b = std::max(0.0, std::min(brightness, 1.5));
            const int r = std::max(0, std::min(static_cast<int>(red * b), 255));
            const int g = std::max(0, std::min(static_cast<int>(green * b), 255));
            const int bl = std::max(0, std::min(static_cast<int>(blue * b), 255));
            return IM_COL32(r, g, bl, alpha);
        }

        Vec3 lightDirection()
        {
            return unitVector(Vec3{0.35, 0.45, 0.82});
        }

        double faceBrightness(const Vec3 &normalWorld)
        {
            return 0.45 + 0.55 * std::max(0.0, vehicle::dot(normalWorld, lightDirection()));
        }

        // Ground and road.

        // Ground tiles around the car, except those over the track (the road is drawn there instead).
        void addGroundFaces(std::vector<Face> &faces, const VehicleModel &car)
        {
            const vehicle::Road &road = car.road();
            const Vec3 cg = car.state().position;
            const int firstColumn = static_cast<int>(std::floor((cg.x - kGroundRange) / kTileSize));
            const int lastColumn = static_cast<int>(std::floor((cg.x + kGroundRange) / kTileSize));
            const int firstRow = static_cast<int>(std::floor((cg.y - kGroundRange) / kTileSize));
            const int lastRow = static_cast<int>(std::floor((cg.y + kGroundRange) / kTileSize));

            for (int column = firstColumn; column < lastColumn; ++column)
            {
                for (int row = firstRow; row < lastRow; ++row)
                {
                    const double x = column * kTileSize;
                    const double y = row * kTileSize;
                    // Skip tiles whose centre lies over the track, so the road is not covered by grass.
                    const vehicle::RoadProjection here = road.project(x + 0.5 * kTileSize, y + 0.5 * kTileSize);
                    const bool alongTrack = here.s > -20.0 && here.s < road.length() + 20.0;
                    if (alongTrack && std::fabs(here.lateral) < road.halfWidth() + 0.6 * kTileSize)
                    {
                        continue;
                    }
                    const bool even = ((column + row) % 2) == 0;
                    double tone = 0.92;
                    if (even)
                    {
                        tone = 1.0;
                    }
                    addFace(faces, {
                                       Vec3{x, y, 0.0},
                                       Vec3{x + kTileSize, y, 0.0},
                                       Vec3{x + kTileSize, y + kTileSize, 0.0},
                                       Vec3{x, y + kTileSize, 0.0},
                                   },
                            shade(88, 140, 78, tone));
                }
            }
        }

        // Index of the first centreline point at or beyond distance s.
        std::size_t indexAtOrAfter(const std::vector<vehicle::TrackPoint> &points, double s)
        {
            const auto it = std::lower_bound(points.begin(), points.end(), s,
                                             [](const vehicle::TrackPoint &p, double value)
                                             { return p.s < value; });
            if (it == points.end())
            {
                return points.size() - 1;
            }
            return static_cast<std::size_t>(it - points.begin());
        }

        Vec3 roadPointAt(const vehicle::Road &road, const vehicle::TrackPoint &point, double lateral, double heightOffset = 0.0)
        {
            const Vec3 normal{-std::sin(point.heading), std::cos(point.heading), 0.0};
            return Vec3{
                point.x + lateral * normal.x,
                point.y + lateral * normal.y,
                road.heightAt(point.s, lateral) + heightOffset,
            };
        }

        // The road surface, in strips across the track, following the centreline from behind the car to ahead of it.
        // Edge lines and a dashed centre line are added on top.
        void addRoadFaces(std::vector<Face> &faces, const VehicleModel &car)
        {
            const vehicle::Road &road = car.road();
            const auto &points = road.points();
            const vehicle::RoadProjection here = road.project(car.state().position.x, car.state().position.y);
            const std::size_t first = indexAtOrAfter(points, here.s - kRoadBehind);
            const std::size_t last = indexAtOrAfter(points, here.s + kRoadAhead);
            const double halfWidth = road.halfWidth();
            const double bands[4] = {-halfWidth, -1.5, 1.5, halfWidth};

            for (std::size_t k = first; k + 1 <= last && k + 1 < points.size(); ++k)
            {
                const vehicle::TrackPoint &p0 = points[k];
                const vehicle::TrackPoint &p1 = points[k + 1];
                const double ds = p1.s - p0.s;
                if (ds <= 0.0)
                {
                    continue;
                }
                const double slope = (road.heightAt(p1.s, 0.0) - road.heightAt(p0.s, 0.0)) / ds;

                for (int band = 0; band < 3; ++band)
                {
                    const double l0 = bands[band];
                    const double l1 = bands[band + 1];
                    addFace(faces, {
                                       roadPointAt(road, p0, l0),
                                       roadPointAt(road, p0, l1),
                                       roadPointAt(road, p1, l1),
                                       roadPointAt(road, p1, l0),
                                   },
                            shade(66, 68, 74, 1.0 + 0.8 * slope + 1.5 * road.heightAt(p0.s, l0)));
                }

                // White edge lines just inside each edge of the road, raised slightly above the surface.
                for (int side = 0; side < 2; ++side)
                {
                    double outer = halfWidth;
                    double inner = halfWidth - 0.25;
                    if (side == 0)
                    {
                        outer = -halfWidth;
                        inner = -halfWidth + 0.25;
                    }
                    addFace(faces, {
                                       roadPointAt(road, p0, outer, 0.004),
                                       roadPointAt(road, p0, inner, 0.004),
                                       roadPointAt(road, p1, inner, 0.004),
                                       roadPointAt(road, p1, outer, 0.004),
                                   },
                            shade(235, 235, 225, 1.0));
                }

                // Dashed centre line: every other 3 m.
                if (static_cast<int>(std::floor(p0.s / 3.0)) % 2 == 0)
                {
                    addFace(faces, {
                                       roadPointAt(road, p0, -0.12, 0.006),
                                       roadPointAt(road, p0, 0.12, 0.006),
                                       roadPointAt(road, p1, 0.12, 0.006),
                                       roadPointAt(road, p1, -0.12, 0.006),
                                   },
                            shade(240, 240, 232, 1.0));
                }
            }
        }

        // ---------------------------------------------------------------------------------------------
        // Car.
        // ---------------------------------------------------------------------------------------------

        // A box in body coordinates, drawn with its faces shaded by their world normals.
        void addBox(std::vector<Face> &faces, const Mat3 &r, const Vec3 &centre, const Vec3 &low, const Vec3 &high,
                    int red, int green, int blue)
        {
            Vec3 corners[8];
            for (int i = 0; i < 8; ++i)
            {
                Vec3 local = low;
                if ((i & 1) != 0)
                {
                    local.x = high.x;
                }
                if ((i & 2) != 0)
                {
                    local.y = high.y;
                }
                if ((i & 4) != 0)
                {
                    local.z = high.z;
                }
                corners[i] = centre + vehicle::rotate(r, local);
            }

            struct QuadSpec
            {
                int a, b, c, d;
                Vec3 normal;
            };
            const QuadSpec quads[6] = {
                {0, 2, 6, 4, Vec3{-1, 0, 0}},
                {1, 5, 7, 3, Vec3{1, 0, 0}},
                {0, 4, 5, 1, Vec3{0, -1, 0}},
                {2, 3, 7, 6, Vec3{0, 1, 0}},
                {0, 1, 3, 2, Vec3{0, 0, -1}},
                {4, 6, 7, 5, Vec3{0, 0, 1}},
            };
            for (const QuadSpec &quad : quads)
            {
                Face face;
                face.corners = {corners[quad.a], corners[quad.b], corners[quad.c], corners[quad.d]};
                face.colour = shade(red, green, blue, faceBrightness(vehicle::rotate(r, quad.normal)));
                faces.push_back(face);
            }
        }

        // A tyre as a 16-sided disc in the plane of the wheel, turned by the steer angle.
        void addWheel(std::vector<Face> &faces, const Mat3 &r, const vehicle::CornerTelemetry &corner)
        {
            const Vec3 rolling = vehicle::rotate(r, Vec3{std::cos(corner.steerAngle), std::sin(corner.steerAngle), 0.0});
            const Vec3 up = vehicle::rotate(r, Vec3{0.0, 0.0, 1.0});
            const Vec3 centre{corner.attachment.x, corner.attachment.y, corner.wheelHeight};

            Face face;
            const int sides = 16;
            for (int i = 0; i < sides; ++i)
            {
                const double angle = 2.0 * kPi * i / sides;
                face.corners.push_back(centre + kWheelRadius * (std::cos(angle) * rolling + std::sin(angle) * up));
            }
            // A tyre that has left the road is shown in a different colour.
            if (corner.inContact)
            {
                face.colour = shade(38, 38, 42, 1.0);
            }
            else
            {
                face.colour = shade(120, 110, 60, 1.0);
            }
            faces.push_back(face);
        }

        // Spokes on each wheel, turning with the wheel's rotation, so spin is visible.
        void drawWheelSpokes(ImDrawList *drawList, const Camera &cam, const Mat3 &r, const VehicleModel &car)
        {
            for (int c = 0; c < 4; ++c)
            {
                const auto &corner = car.telemetry().corners[c];
                const double spin = car.state().wheelAngle[c];
                const Vec3 rolling = vehicle::rotate(r, Vec3{std::cos(corner.steerAngle), std::sin(corner.steerAngle), 0.0});
                const Vec3 up = vehicle::rotate(r, Vec3{0.0, 0.0, 1.0});
                const Vec3 centre{corner.attachment.x, corner.attachment.y, corner.wheelHeight};
                // The spokes are drawn on the outer face of the tyre, which faces the camera for most views.
                for (int spoke = 0; spoke < 8; ++spoke)
                {
                    const double angle = -spin + spoke * kPi / 4.0;
                    const Vec3 tip = centre + (0.8 * kWheelRadius) * (std::cos(angle) * rolling + std::sin(angle) * up);
                    const Vec3 hubPoint = centre + 0.2 * kWheelRadius * (std::cos(angle) * rolling + std::sin(angle) * up);
                    ImVec2 a;
                    ImVec2 b;
                    double depth = 0.0;
                    if (project(cam, hubPoint, a, depth) && project(cam, tip, b, depth))
                    {
                        drawList->AddLine(a, b, IM_COL32(200, 200, 210, 200), 2.0f);
                    }
                }
            }
        }

        // Shadows under the tyres, drawn after the ground and before the car.
        void drawShadows(ImDrawList *drawList, const Camera &cam, const VehicleModel &car)
        {
            for (const auto &corner : car.telemetry().corners)
            {
                const int sides = 18;
                std::vector<ImVec2> points;
                bool visible = true;
                for (int i = 0; i < sides; ++i)
                {
                    const double angle = 2.0 * kPi * i / sides;
                    const Vec3 p{corner.attachment.x + 0.45 * std::cos(angle), corner.attachment.y + 0.28 * std::sin(angle),
                                 corner.roadHeight + 0.01};
                    ImVec2 screen;
                    double depth = 0.0;
                    if (!project(cam, p, screen, depth))
                    {
                        visible = false;
                        break;
                    }
                    points.push_back(screen);
                }
                if (visible)
                {
                    drawList->AddConvexPolyFilled(points.data(), static_cast<int>(points.size()), IM_COL32(0, 0, 0, 90));
                }
            }
        }

        // Spring and damper between the attachment and the wheel.
        void drawSuspension(ImDrawList *drawList, const Camera &cam, const vehicle::CornerTelemetry &corner)
        {
            ImVec2 top;
            ImVec2 bottom;
            double depth = 0.0;
            const Vec3 wheelTop{corner.attachment.x, corner.attachment.y, corner.wheelHeight + kWheelRadius};
            if (!project(cam, corner.attachment, top, depth) || !project(cam, wheelTop, bottom, depth))
            {
                return;
            }
            const ImVec2 mid((top.x + bottom.x) * 0.5f, (top.y + bottom.y) * 0.5f);
            const ImU32 springColour = IM_COL32(230, 230, 240, 255);
            const ImU32 damperColour = IM_COL32(120, 220, 120, 255);
            drawList->AddLine(top, ImVec2(mid.x - 6.0f, mid.y - 8.0f), springColour, 2.0f);
            drawList->AddLine(ImVec2(mid.x - 6.0f, mid.y - 8.0f), ImVec2(mid.x + 6.0f, mid.y + 8.0f), springColour, 2.0f);
            drawList->AddLine(ImVec2(mid.x + 6.0f, mid.y + 8.0f), bottom, springColour, 2.0f);
            drawList->AddLine(ImVec2(top.x + 9.0f, top.y), ImVec2(bottom.x + 9.0f, bottom.y), damperColour, 3.0f);
        }

        // A roadster body with wheel arches, an open cockpit, a framed windscreen, and the NA's pop-up headlamp lids.
        void addSculptedBody(std::vector<Face> &faces, const VehicleModel &car, const Mat3 &r)
        {
            const Vec3 cg = car.state().position;
            const double sideY = 0.78;
            const bool braking = car.telemetry().braking;

            struct BodyPoint
            {
                double x;
                double z;
            };
            const BodyPoint profile[] = {
                {-1.45, -0.06},
                {-1.28, 0.06},
                {-1.05, 0.14},
                {-0.52, 0.17},
                {-0.18, 0.17},
                {0.40, 0.27},
                {0.68, 0.26},
                {1.12, 0.19},
                {1.40, 0.06},
                {1.48, -0.08},
            };
            const int profileCount = static_cast<int>(sizeof(profile) / sizeof(profile[0]));

            auto body = [&](double x, double y, double z)
            {
                return cg + vehicle::rotate(r, Vec3{x, y, z});
            };

            auto topHeightAt = [&](double x)
            {
                for (int i = 0; i + 1 < profileCount; ++i)
                {
                    if (x <= profile[i + 1].x)
                    {
                        const double fraction = (x - profile[i].x) / (profile[i + 1].x - profile[i].x);
                        return profile[i].z + fraction * (profile[i + 1].z - profile[i].z);
                    }
                }
                return profile[profileCount - 1].z;
            };

            auto wheelCentreInBody = [&](int corner)
            {
                const vehicle::CornerTelemetry &wheel = car.telemetry().corners[corner];
                const Vec3 worldCentre{wheel.attachment.x, wheel.attachment.y, wheel.wheelHeight};
                return vehicle::rotateTransposed(r, worldCentre - cg);
            };

            // Build each side from narrow convex panels, leaving a curved opening above every tyre.
            for (int side = -1; side <= 1; side += 2)
            {
                int frontCorner = 1;
                int rearCorner = 3;
                if (side > 0)
                {
                    frontCorner = 0;
                    rearCorner = 2;
                }
                const Vec3 frontWheel = wheelCentreInBody(frontCorner);
                const Vec3 rearWheel = wheelCentreInBody(rearCorner);
                const double archRadius = kWheelRadius + 0.055;
                constexpr int kSideSegments = 64;

                auto lowerEdgeAt = [&](double x)
                {
                    double lower = -0.22;
                    for (const Vec3 &wheel : {frontWheel, rearWheel})
                    {
                        const double dx = x - wheel.x;
                        if (std::fabs(dx) < archRadius)
                        {
                            const double arch = wheel.z + std::sqrt(archRadius * archRadius - dx * dx);
                            lower = std::max(lower, arch);
                        }
                    }
                    return lower;
                };

                for (int segment = 0; segment < kSideSegments; ++segment)
                {
                    const double x0 = profile[0].x + (profile[profileCount - 1].x - profile[0].x) *
                                                         segment / kSideSegments;
                    const double x1 = profile[0].x + (profile[profileCount - 1].x - profile[0].x) *
                                                         (segment + 1) / kSideSegments;
                    addFace(faces, {
                                       body(x0, side * sideY, lowerEdgeAt(x0)),
                                       body(x1, side * sideY, lowerEdgeAt(x1)),
                                       body(x1, side * sideY, topHeightAt(x1)),
                                       body(x0, side * sideY, topHeightAt(x0)),
                                   },
                            shade(190, 28, 38, faceBrightness(vehicle::rotate(r, Vec3{0.0, static_cast<double>(side), 0.0}))));
                }
            }

            struct TopStation
            {
                double x;
                double z;
                double halfWidth;
            };
            auto addTopSection = [&](const TopStation *stations, int count)
            {
                for (int i = 0; i + 1 < count; ++i)
                {
                    addFace(faces, {
                                       body(stations[i].x, -stations[i].halfWidth, stations[i].z),
                                       body(stations[i].x, stations[i].halfWidth, stations[i].z),
                                       body(stations[i + 1].x, stations[i + 1].halfWidth, stations[i + 1].z),
                                       body(stations[i + 1].x, -stations[i + 1].halfWidth, stations[i + 1].z),
                                   },
                            shade(190, 28, 38, 1.05));
                }
            };

            // Low trunk and long bonnet; the space between them remains open for the cockpit.
            const TopStation trunk[] = {
                {-1.38, -0.02, 0.65},
                {-1.15, 0.10, 0.74},
                {-0.52, 0.15, 0.75},
            };
            const TopStation bonnet[] = {
                {0.40, 0.27, 0.69},
                {0.68, 0.26, 0.75},
                {1.12, 0.19, 0.72},
                {1.40, 0.06, 0.63},
            };
            addTopSection(trunk, static_cast<int>(sizeof(trunk) / sizeof(trunk[0])));
            addTopSection(bonnet, static_cast<int>(sizeof(bonnet) / sizeof(bonnet[0])));

            // Recessed two-seat cockpit, with simple seat cushions and seat backs.
            addFace(faces, {
                               body(-0.48, -0.48, 0.105),
                               body(0.38, -0.48, 0.105),
                               body(0.38, 0.48, 0.105),
                               body(-0.48, 0.48, 0.105),
                           },
                    IM_COL32(24, 27, 32, 255));
            for (int side = -1; side <= 1; side += 2)
            {
                addBox(faces, r, body(0.02, side * 0.23, 0.18),
                       Vec3{-0.19, -0.13, -0.045}, Vec3{0.16, 0.13, 0.045}, 42, 43, 48);
                addBox(faces, r, body(-0.14, side * 0.23, 0.36),
                       Vec3{-0.07, -0.14, -0.17}, Vec3{0.07, 0.14, 0.16}, 34, 36, 41);
            }

            // Tinted windscreen, black surround, and side mirrors. There is deliberately no roof.
            addFace(faces, {
                               body(0.44, -0.66, 0.29),
                               body(0.44, 0.66, 0.29),
                               body(0.10, 0.66, 0.84),
                               body(0.10, -0.66, 0.84),
                           },
                    IM_COL32(74, 112, 137, 220));
            addFace(faces, {
                               body(0.04, -0.69, 0.84),
                               body(0.04, 0.69, 0.84),
                               body(0.10, 0.69, 0.86),
                               body(0.10, -0.69, 0.86),
                           },
                    IM_COL32(30, 32, 36, 255));
            for (int side = -1; side <= 1; side += 2)
            {
                addFace(faces, {
                                   body(0.44, side * 0.69, 0.27),
                                   body(0.38, side * 0.69, 0.34),
                                   body(0.10, side * 0.69, 0.84),
                                   body(0.04, side * 0.69, 0.84),
                               },
                        IM_COL32(30, 32, 36, 255));

                addBox(faces, r, body(0.39, side * 0.80, 0.32),
                       Vec3{-0.07, -0.055, -0.035}, Vec3{0.07, 0.055, 0.035}, 38, 40, 44);

                // Closed pop-up headlamp covers sit flush on the bonnet.
                const double innerY = side * 0.40;
                const double outerY = side * 0.64;
                addFace(faces, {
                                   body(0.91, innerY, topHeightAt(0.91) + 0.006),
                                   body(1.16, innerY, topHeightAt(1.16) + 0.006),
                                   body(1.16, outerY, topHeightAt(1.16) + 0.006),
                                   body(0.91, outerY, topHeightAt(0.91) + 0.006),
                               },
                        IM_COL32(204, 43, 51, 255));

                addFace(faces, {
                                   body(0.93, side * 0.785, 0.035),
                                   body(1.02, side * 0.785, 0.035),
                                   body(1.02, side * 0.785, 0.085),
                                   body(0.93, side * 0.785, 0.085),
                               },
                        IM_COL32(226, 151, 59, 255));

                // Door handle and a fine door shut line on each side.
                addFace(faces, {
                                   body(-0.30, side * 0.785, 0.105),
                                   body(-0.18, side * 0.785, 0.105),
                                   body(-0.18, side * 0.785, 0.125),
                                   body(-0.30, side * 0.785, 0.125),
                               },
                        IM_COL32(55, 57, 61, 255));

                addFace(faces, {
                                   body(-0.43, side * 0.784, -0.18),
                                   body(-0.40, side * 0.784, 0.12),
                                   body(-0.385, side * 0.784, 0.12),
                                   body(-0.415, side * 0.784, -0.18),
                               },
                        IM_COL32(118, 24, 31, 255));
            }

            // Front bumper face and the low central grille.
            addFace(faces, {
                               body(1.48, -0.66, -0.18),
                               body(1.48, 0.66, -0.18),
                               body(1.48, 0.63, -0.055),
                               body(1.48, -0.63, -0.055),
                           },
                    shade(180, 25, 34, 0.9));
            addFace(faces, {
                               body(1.49, -0.29, -0.16),
                               body(1.49, 0.29, -0.16),
                               body(1.49, 0.25, -0.075),
                               body(1.49, -0.25, -0.075),
                           },
                    IM_COL32(25, 27, 30, 255));

            // Rear fascia and rectangular lamps; the lenses brighten under braking.
            addFace(faces, {
                               body(-1.45, -0.64, -0.20),
                               body(-1.45, 0.64, -0.20),
                               body(-1.45, 0.64, 0.02),
                               body(-1.45, -0.64, 0.02),
                           },
                    shade(170, 24, 32, faceBrightness(vehicle::rotate(r, Vec3{-1.0, 0.0, 0.0}))));
            ImU32 tailLamp = IM_COL32(166, 25, 31, 255);
            if (braking)
            {
                tailLamp = IM_COL32(255, 55, 48, 255);
            }
            for (int side = -1; side <= 1; side += 2)
            {
                addFace(faces, {
                                   body(-1.46, side * 0.47, -0.10),
                                   body(-1.46, side * 0.71, -0.10),
                                   body(-1.46, side * 0.71, -0.015),
                                   body(-1.46, side * 0.47, -0.015),
                               },
                        tailLamp);
            }
        }

        void addCarFaces(std::vector<Face> &faces, const VehicleModel &car, const Mat3 &r)
        {
            addSculptedBody(faces, car, r);
            for (int corner = 0; corner < 4; ++corner)
            {
                addWheel(faces, r, car.telemetry().corners[corner]);
            }
        }

        // Cabin view: a dashboard across the bottom and a steering wheel that turns with the steer angle.
        void drawCabinOverlay(ImDrawList *dl, ImVec2 origin, ImVec2 size, const VehicleModel &car)
        {
            const float w = size.x;
            const float h = size.y;
            const ImU32 dashColour = IM_COL32(28, 30, 36, 255);
            const ImVec2 dashTop(origin.x + 0.12f * w, origin.y + 0.78f * h);
            const ImVec2 dashBottom(origin.x + 0.88f * w, origin.y + h);
            dl->AddRectFilled(dashTop, dashBottom, dashColour, 40.0f);
            dl->AddRectFilled(ImVec2(origin.x + 0.2f * w, origin.y + 0.8f * h), ImVec2(origin.x + 0.8f * w, origin.y + 0.84f * h),
                              IM_COL32(50, 56, 66, 255), 6.0f);

            // Steering wheel, seen from the driver's seat, turned by the steer angle of the front wheels.
            const ImVec2 wheelCentre(origin.x + 0.5f * w - 0.12f * w, origin.y + 0.95f * h);
            const float radius = 0.13f * h;
            const double turn = car.telemetry().corners[0].steerAngle * 2.5;
            dl->AddCircle(wheelCentre, radius, IM_COL32(15, 15, 18, 255), 48, 14.0f);
            for (int spoke = 0; spoke < 3; ++spoke)
            {
                const double angle = turn + spoke * 2.0 * kPi / 3.0;
                dl->AddLine(wheelCentre, ImVec2(wheelCentre.x + static_cast<float>(std::cos(angle)) * radius * 0.85f, wheelCentre.y + static_cast<float>(std::sin(angle)) * radius * 0.85f),
                            IM_COL32(15, 15, 18, 255), 8.0f);
            }
            dl->AddCircleFilled(wheelCentre, 0.09f * h * 0.4f, IM_COL32(60, 62, 70, 255));
        }

    } // namespace

    const char *cameraName(CameraMode mode)
    {
        return kCameraNames[static_cast<int>(mode)];
    }

    void drawWorld(ImDrawList *drawList, ImVec2 origin, ImVec2 size, const VehicleModel &car,
                   CameraMode mode, const OrbitView &orbit)
    {
        const VehicleState &state = car.state();
        const Mat3 r = vehicle::rotationFromEuler(state.euler.x, state.euler.y, state.euler.z);
        const Camera cam = buildCamera(mode, car, orbit, origin, size);

        // Sky and distant ground.
        const float horizonY = static_cast<float>(cam.centreY - 0.1 * cam.focal);
        drawList->AddRectFilledMultiColor(origin, ImVec2(origin.x + size.x, horizonY),
                                          IM_COL32(104, 160, 214, 255), IM_COL32(104, 160, 214, 255),
                                          IM_COL32(190, 220, 240, 255), IM_COL32(190, 220, 240, 255));
        drawList->AddRectFilled(ImVec2(origin.x, horizonY), ImVec2(origin.x + size.x, origin.y + size.y),
                                IM_COL32(70, 110, 66, 255));

        // Ground and road, sorted together.
        std::vector<Face> world;
        addGroundFaces(world, car);
        addRoadFaces(world, car);
        drawSortedFaces(drawList, cam, world);

        if (mode != CameraMode::Cabin)
        {
            drawShadows(drawList, cam, car);
            std::vector<Face> carFaces;
            addCarFaces(carFaces, car, r);
            drawSortedFaces(drawList, cam, carFaces);
            drawWheelSpokes(drawList, cam, r, car);
            for (const auto &corner : car.telemetry().corners)
            {
                drawSuspension(drawList, cam, corner);
            }
        }
        else
        {
            drawCabinOverlay(drawList, origin, size, car);
        }
    }

} // namespace ui
