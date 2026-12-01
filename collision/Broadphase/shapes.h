#pragma once
#include "obb.h"
#include <vector>

namespace Engine
{
    enum class ShapeType
    {
        BOX,
        SPHERE
    };

    struct sphere_shape
    {
        Vector3d center;
        double radius;
    };

    struct CollisionShape
    {
        ShapeType type = ShapeType::BOX;
        Vector3d local_center{0.0, 0.0, 0.0};
        _R local_rot = EYE(3);
        Vector3d box_extents{0.0, 0.0, 0.0}; // full extents (x, y, z) for BOX
        double radius = 0.0;                 // radius for SPHERE

        static CollisionShape makeBox(const Vector3d &extents,
                                      const Vector3d &center = Vector3d{0.0, 0.0, 0.0},
                                      const _R &rot = EYE(3))
        {
            CollisionShape s;
            s.type = ShapeType::BOX;
            s.local_center = center;
            s.local_rot = rot;
            s.box_extents = extents;
            s.radius = 0.0;
            return s;
        }

        static CollisionShape makeSphere(double r,
                                         const Vector3d &center = Vector3d{0.0, 0.0, 0.0})
        {
            CollisionShape s;
            s.type = ShapeType::SPHERE;
            s.local_center = center;
            s.local_rot = EYE(3);
            s.box_extents = Vector3d{2.0 * r, 2.0 * r, 2.0 * r};
            s.radius = r;
            return s;
        }
    };

    // All intersection functions follow the same convention as obb_Intersection(shape1, shape2):
    // - contact_results::normal points FROM shape2 TO shape1 (unit vector)
    // - contact_results::depth is signed distance <= 0 (negative means penetration)
    // - contact_results::points is the world-space contact point
    int sphere_sphere_Intersection(const sphere_shape &s1,
                                   const sphere_shape &s2,
                                   std::vector<contact_results> &output);

    int sphere_box_Intersection(const sphere_shape &sphere,
                                const obb_box &box,
                                std::vector<contact_results> &output);

    int box_sphere_Intersection(const obb_box &box,
                                const sphere_shape &sphere,
                                std::vector<contact_results> &output);

    int shape_Intersection(const CollisionShape &s1,
                           const _R &R1,
                           const Vector3d &t1,
                           const CollisionShape &s2,
                           const _R &R2,
                           const Vector3d &t2,
                           int maxc,
                           std::vector<contact_results> &output,
                           int &return_code);
}
