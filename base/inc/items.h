#pragma once
#include <geometry.h>
#include <shapes.h>
#include <vector>
#include <mesh.h>

namespace Engine
{
    class Link
    {
        friend class World;
        friend class Part;

    protected:
        ad_se3 inertia;
        double mass = 0.0;
        std::string name = "default";
        std::vector<Vector4d> corners;
        Mesh mesh;
        std::vector<Mesh> sub_meshes;
        std::vector<CollisionShape> shapes;

    public:
        Matrix<double, 6, 6> j2w;
        Vector3d box;
        Vector3d center;

        Link() = default;

        Link(Mesh &m) : mesh(m)
        {
            sub_meshes.push_back(m);
        }

        Link(Mesh &&t) : mesh(std::move(t))
        {
            sub_meshes.push_back(mesh);
        }

        Link(const Link &) = default;
        Link(Link &&) = default;
        Link &operator=(const Link &) = default;
        Link &operator=(Link &&) = default;
        virtual ~Link() = default;

        void transform(_T);
        void set_color(const Vector3f &color);
        Link &attach(const Link &child,
                     Vector3d rel_rpy = Vector3d{0, 0, 0},
                     Vector3d rel_xyz = Vector3d{0, 0, 0});

        ad_se3 get_inertia() const
        {
            return this->inertia;
        }
        double get_mass() const
        {
            return this->mass;
        }
        const std::vector<CollisionShape> &get_shapes() const
        {
            return this->shapes;
        }
        const std::vector<Mesh> &get_render_meshes() const
        {
            return this->sub_meshes;
        }
        void set_name(std::string name);
        std::string get_name() const { return this->name; }
        std::vector<Vector4d> &get_corners();
        std::vector<Vector3f> fget_corners();
        friend std::ostream &operator<<(std::ostream &output,
                                        const Link &link)
        {
            for (auto corner : link.corners)
                output << corner.T();
            return output;
        }
    };

    class Cube : public Link
    {
    public:
        Cube(Vector3d box, Vector3d rpy = Vector3d{0, 0, 0}, Vector3d xyz = Vector3d{0, 0, 0}, double mass = 1);
    };

    class Sphere : public Link
    {
    public:
        double radius = 0.0;
        Sphere(double radius,
               Vector3d rpy = Vector3d{0, 0, 0},
               Vector3d xyz = Vector3d{0, 0, 0},
               double mass = 1,
               int stacks = 16,
               int slices = 24);
    };

    class CompoundLink : public Link
    {
    public:
        CompoundLink() = default;
        CompoundLink &add(const Link &part,
                          Vector3d rel_rpy = Vector3d{0, 0, 0},
                          Vector3d rel_xyz = Vector3d{0, 0, 0});
    };
}
