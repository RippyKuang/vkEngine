#include "items.h"

namespace Engine
{
    void Link::transform(_T t)
    {
        this->mesh._transform(t);
        for (auto &sm : this->sub_meshes)
        {
            sm._transform(t);
        }
        _R r;
        Vector3d tvec;
        getRT(t, r, tvec);
        for (auto &cs : this->shapes)
        {
            cs.local_center = r * cs.local_center + tvec;
            cs.local_rot = r * cs.local_rot;
        }
    }

    void Link::set_color(const Vector3f &color)
    {
        this->mesh.color = color;
        for (auto &sm : this->sub_meshes)
        {
            sm.color = color;
        }
    }

    Link &Link::attach(const Link &child, Vector3d rel_rpy, Vector3d rel_xyz)
    {
        _R R_rel = rpy2rot(rel_rpy);
        _T T_rel = getTransformMat(R_rel, rel_xyz);

        // Featherstone spatial inertia additivity in link frame L:
        // I_total^L = I_self^L + X_{P<-L}^T * I_child^P * X_{P<-L}
        ad_se3 X_p_from_l = adjoint(inv(T_rel));
        this->inertia += X_p_from_l.T() * child.inertia * X_p_from_l;
        this->mass += child.mass;
        if (this->mass > 0.0)
        {
            // Upper-right skew block of spatial inertia encodes m * c = {I[16], I[5], I[9]}
            this->center = Vector3d{this->inertia[16] / this->mass,
                                    this->inertia[5] / this->mass,
                                    this->inertia[9] / this->mass};
        }

        for (const CollisionShape &cs : child.shapes)
        {
            CollisionShape transformed = cs;
            transformed.local_center = R_rel * cs.local_center + rel_xyz;
            transformed.local_rot = R_rel * cs.local_rot;
            this->shapes.push_back(transformed);
        }

        for (Mesh sm : child.sub_meshes)
        {
            sm._transform(T_rel);
            this->mesh.merge(sm);
            this->sub_meshes.push_back(std::move(sm));
        }

        return *this;
    }

    void Link::set_name(std::string name)
    {
        this->name = name;
    }

    std::vector<Vector4d> &Link::get_corners()
    {
        return this->mesh.vertices;
    }

    std::vector<Vector3f> Link::fget_corners()
    {
        std::vector<Vector3f> res;
        for (auto vert : this->mesh.vertices)
        {
            res.push_back(vert);
        }
        return res;
    }

    Cube::Cube(Vector3d box, Vector3d rpy, Vector3d xyz, double mass) : Link(cube_mesh(box))
    {
        this->box = box;
        double x = box[0];
        double y = box[1];
        double z = box[2];
        this->mass = mass;
        this->center = xyz;

        _R init_rot = rpy2rot(rpy);
        _T init_pose = getTransformMat(init_rot, xyz);
        this->shapes.push_back(CollisionShape::makeBox(box));
        transform(init_pose);
        j2w = adjoint(inv(init_pose));
        _R I = {this->mass * (y * y + z * z) / 12, 0, 0,
                0, this->mass * (x * x + z * z) / 12, 0,
                0, 0, this->mass * (x * x + y * y) / 12};
        this->inertia = j2w.T() * (catRow(catCol(I, _R()), catCol(_R(), EYE(3) * this->mass))) * j2w;
    }

    Sphere::Sphere(double radius, Vector3d rpy, Vector3d xyz, double mass, int stacks, int slices)
        : Link(sphere_mesh(radius, stacks, slices)), radius(radius)
    {
        this->box = Vector3d{2.0 * radius, 2.0 * radius, 2.0 * radius};
        this->mass = mass;
        this->center = xyz;

        _R init_rot = rpy2rot(rpy);
        _T init_pose = getTransformMat(init_rot, xyz);
        this->shapes.push_back(CollisionShape::makeSphere(radius));
        transform(init_pose);
        j2w = adjoint(inv(init_pose));
        const double I_val = 0.4 * this->mass * radius * radius;
        _R I = {I_val, 0, 0,
                0, I_val, 0,
                0, 0, I_val};
        this->inertia = j2w.T() * (catRow(catCol(I, _R()), catCol(_R(), EYE(3) * this->mass))) * j2w;
    }

    CompoundLink &CompoundLink::add(const Link &part, Vector3d rel_rpy, Vector3d rel_xyz)
    {
        this->attach(part, rel_rpy, rel_xyz);
        return *this;
    }

}
