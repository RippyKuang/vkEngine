#include "shapes.h"
#include <algorithm>
#include <cmath>

namespace Engine
{
    namespace
    {
        // Ported from Bullet btSphereBoxCollisionAlgorithm::getSpherePenetration
        double getSpherePenetration(const Vector3d &boxHalfExtent,
                                    const Vector3d &sphereRelPos,
                                    Vector3d &closestPoint,
                                    Vector3d &normal)
        {
            closestPoint = sphereRelPos;

            double faceDist = boxHalfExtent[0] - sphereRelPos[0];
            double minDist = faceDist;
            closestPoint[0] = boxHalfExtent[0];
            normal = Vector3d{1.0, 0.0, 0.0};

            faceDist = boxHalfExtent[0] + sphereRelPos[0];
            if (faceDist < minDist)
            {
                minDist = faceDist;
                closestPoint = sphereRelPos;
                closestPoint[0] = -boxHalfExtent[0];
                normal = Vector3d{-1.0, 0.0, 0.0};
            }

            faceDist = boxHalfExtent[1] - sphereRelPos[1];
            if (faceDist < minDist)
            {
                minDist = faceDist;
                closestPoint = sphereRelPos;
                closestPoint[1] = boxHalfExtent[1];
                normal = Vector3d{0.0, 1.0, 0.0};
            }

            faceDist = boxHalfExtent[1] + sphereRelPos[1];
            if (faceDist < minDist)
            {
                minDist = faceDist;
                closestPoint = sphereRelPos;
                closestPoint[1] = -boxHalfExtent[1];
                normal = Vector3d{0.0, -1.0, 0.0};
            }

            faceDist = boxHalfExtent[2] - sphereRelPos[2];
            if (faceDist < minDist)
            {
                minDist = faceDist;
                closestPoint = sphereRelPos;
                closestPoint[2] = boxHalfExtent[2];
                normal = Vector3d{0.0, 0.0, 1.0};
            }

            faceDist = boxHalfExtent[2] + sphereRelPos[2];
            if (faceDist < minDist)
            {
                minDist = faceDist;
                closestPoint = sphereRelPos;
                closestPoint[2] = -boxHalfExtent[2];
                normal = Vector3d{0.0, 0.0, -1.0};
            }

            return minDist;
        }
    }

    // Ported from Bullet btSphereSphereCollisionAlgorithm::processCollision
    int sphere_sphere_Intersection(const sphere_shape &s1,
                                   const sphere_shape &s2,
                                   std::vector<contact_results> &output)
    {
        Vector3d diff = s1.center - s2.center; // points from s2 to s1
        const double rsum = s1.radius + s2.radius;
        const double len2 = dot(diff, diff);
        if (len2 > rsum * rsum)
            return 0;

        const double len = std::sqrt(len2);
        const double dist = len - rsum; // <= 0 when penetrating

        Vector3d normalOnSurfaceB{1.0, 0.0, 0.0};
        if (len > 1e-12)
        {
            normalOnSurfaceB = diff / len;
        }

        Vector3d posOnSurfaceB = s2.center + normalOnSurfaceB * s2.radius;
        output.push_back(contact_results{normalOnSurfaceB, posOnSurfaceB, dist});
        return 1;
    }

    // Ported from Bullet btSphereBoxCollisionAlgorithm::getSphereDistance
    int sphere_box_Intersection(const sphere_shape &sphere,
                                const obb_box &box,
                                std::vector<contact_results> &output)
    {
        const Vector3d halfExtent = box.e * 0.5;

        // Convert sphere center into box local space: R_box^T * (c_s - c_b)
        const Vector3d sphereRelPos = box.pose ^ (sphere.center - box.center);

        // Closest point on the box in box local space
        Vector3d closestPoint{
            std::clamp(sphereRelPos[0], -halfExtent[0], halfExtent[0]),
            std::clamp(sphereRelPos[1], -halfExtent[1], halfExtent[1]),
            std::clamp(sphereRelPos[2], -halfExtent[2], halfExtent[2])};

        Vector3d localNormal = sphereRelPos - closestPoint; // box -> sphere
        const double dist2 = dot(localNormal, localNormal);
        if (dist2 > sphere.radius * sphere.radius)
            return 0;

        double distance = 0.0;
        if (dist2 <= 1e-12)
        {
            // Sphere center lies inside the box
            distance = -getSpherePenetration(halfExtent, sphereRelPos, closestPoint, localNormal);
        }
        else
        {
            distance = std::sqrt(dist2);
            localNormal = localNormal / distance;
        }

        const double signedDist = distance - sphere.radius; // <= 0

        // Transform contact point and normal back to world space
        Vector3d worldPoint = box.pose * closestPoint + box.center;
        Vector3d worldNormal = box.pose * localNormal; // points from box (shape2) to sphere (shape1)

        output.push_back(contact_results{worldNormal, worldPoint, signedDist});
        return 1;
    }

    int box_sphere_Intersection(const obb_box &box,
                                const sphere_shape &sphere,
                                std::vector<contact_results> &output)
    {
        const size_t before = output.size();
        const int count = sphere_box_Intersection(sphere, box, output);
        for (size_t i = before; i < output.size(); ++i)
        {
            output[i].normal = output[i].normal * (-1.0); // flip to point from sphere (shape2) to box (shape1)
        }
        return count;
    }

    int shape_Intersection(const CollisionShape &s1,
                           const _R &R1,
                           const Vector3d &t1,
                           const CollisionShape &s2,
                           const _R &R2,
                           const Vector3d &t2,
                           int maxc,
                           std::vector<contact_results> &output,
                           int &return_code)
    {
        const Vector3d w_c1 = R1 * s1.local_center + t1;
        const Vector3d w_c2 = R2 * s2.local_center + t2;

        if (s1.type == ShapeType::BOX && s2.type == ShapeType::BOX)
        {
            obb_box b1{w_c1, s1.box_extents, R1 * s1.local_rot};
            obb_box b2{w_c2, s2.box_extents, R2 * s2.local_rot};
            return obb_Intersection(b1, b2, maxc, output, return_code);
        }
        if (s1.type == ShapeType::SPHERE && s2.type == ShapeType::SPHERE)
        {
            return_code = 16;
            sphere_shape sp1{w_c1, s1.radius};
            sphere_shape sp2{w_c2, s2.radius};
            return sphere_sphere_Intersection(sp1, sp2, output);
        }
        if (s1.type == ShapeType::SPHERE && s2.type == ShapeType::BOX)
        {
            return_code = 17;
            sphere_shape sp1{w_c1, s1.radius};
            obb_box b2{w_c2, s2.box_extents, R2 * s2.local_rot};
            return sphere_box_Intersection(sp1, b2, output);
        }
        // s1.type == BOX && s2.type == SPHERE
        return_code = 18;
        obb_box b1{w_c1, s1.box_extents, R1 * s1.local_rot};
        sphere_shape sp2{w_c2, s2.radius};
        return box_sphere_Intersection(b1, sp2, output);
    }
}
