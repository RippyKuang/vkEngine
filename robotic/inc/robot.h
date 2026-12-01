#pragma once
#include <atomic>
#include <chrono>
#include <joint_type.h>
#include <items.h>
#include <functional>
#include <twist.h>
#include <map>
#include <mutex>
#include <solver.h>
#include <timer.h>
#include <dynamic_matrix.h>
#include <obb.h>

namespace Engine
{

    struct ContactPoint
    {
        int body_index;   // index into Robot::bo (>= 1)
        Vector3d point;   // world-frame contact point
        Vector3d normal;  // unit outward normal pointing FROM obstacle TO robot link
        double depth;     // non-negative penetration depth (>= 0)
    };

    struct ContactParams
    {
        double restitution = 0.2;
        double restitution_vel_thresh = 0.05;
        double friction = 0.3;
        double erp = 0.2;
        double slop = 1e-4;
        double cfm = 1e-8;
        int max_iter = 100;
        double tol = 1e-9;
    };

    class Part
    {
        friend class Robot;
        friend class World;
        friend class Joint;

    protected:
        Link *parent_link;
        Link *child_link;
        Vector3d origin;
        BaseJoint *type;
        int id;

    public:
        Part(Link &_pi, Link &_ci, Vector3d _origin, BaseJoint *_type) : parent_link(&_pi), origin(_origin),
                                                                         type(_type)
        {
            this->add_child_link(_ci);
        }
        void add_child_link(Link &);
    };

    struct Joint
    {
        BaseJoint *jtype;
        M66 parent2joint;
        Joint(const Part &part)
        {
            this->jtype = part.type;
            this->parent2joint = xlt(part.origin);
        }
        Joint(BaseJoint *jt, const Vector3d &origin = Vector3d{0.0, 0.0, 0.0})
            : jtype(jt), parent2joint(xlt(origin))
        {
        }
    };

    struct RobotLCPStepState
    {
        int nv = 0;
        std::vector<_T> pose;
        std::vector<Vector6d> vel;
        std::vector<Vector6d> s0_axes; // length nv
        std::vector<double> L;         // nv x nv Cholesky factor of H
        std::vector<double> qdot;      // length nv
        std::vector<double> qdot_free; // length nv
    };

    class Robot
    {
        friend class World;

    private:
        // robot description
        std::vector<int> p;
        std::vector<int> s;
        std::vector<int> lambda;
        std::vector<Joint *> jo;
        std::vector<int> dof_offsets;
        int total_dof = 0;
        bool has_virtual_root = false;
        Link virtual_root_link;

        // simulation thread & synchronization
        std::thread daemon;
        std::atomic<bool> daemon_running{false};
        mutable std::mutex joint_mutex;
        mutable std::mutex tau_mutex;

        // control vector & contact configuration
        std::vector<double> tau;
        std::vector<Vector6d> ext_f;
        ContactParams contact_params;
        double gravity = 9.81;

        // used by Inverse Dynamic
        std::vector<double> zero;
        std::vector<M66> Xw2j;
        std::vector<Vector6d> v;
        std::vector<Vector6d> a;
        std::vector<Vector6d> f;

        // used by Forward Dynamic
        std::vector<M66> X;
        std::vector<M66> Ic;

        void fk_with_axes(std::vector<_T> &T,
                          std::vector<Vector6d> &vel,
                          std::vector<Vector6d> &s0_axes) const;
        void assemble_mass_matrix(std::vector<double> &H_flat);
        void prepare_lcp_step(double dt, RobotLCPStepState &state);
        void apply_lcp_velocities(const double *qdot_new, double dt);
        void fill_body_jacobian_row(int body_index,
                                    const Vector3d &point,
                                    const Vector3d &dir,
                                    const std::vector<Vector6d> &s0_axes,
                                    double sign,
                                    double *row_out) const;

    protected:
        std::vector<Link *> bo;
        std::vector<Link *> objs;

    public:
        Robot(std::vector<int> &p,
              std::vector<int> &s,
              std::vector<Joint *> &jo,
              std::vector<Link *> &bo,
              std::vector<Link *> &objs,
              bool auto_start = true,
              bool has_virtual_root = false)
            : has_virtual_root(has_virtual_root)
        {
            this->p = std::move(p);
            this->s = std::move(s);
            this->jo = std::move(jo);
            this->bo = std::move(bo);
            this->objs = objs;

            if (this->has_virtual_root && !this->bo.empty() && this->bo[0] == nullptr)
            {
                this->virtual_root_link.set_name("world");
                this->bo[0] = &this->virtual_root_link;
            }

            this->ext_f.reserve(this->bo.size());
            for (size_t i = 0; i < this->bo.size(); i++)
            {
                this->ext_f.emplace_back(Vector6d());
            }

            this->dof_offsets.reserve(this->jo.size());
            this->total_dof = 0;
            for (size_t i = 0; i < this->p.size(); i++)
            {
                this->lambda.emplace_back(std::min(this->p[i], this->s[i]));
                this->dof_offsets.push_back(this->total_dof);
                this->total_dof += this->jo[i]->jtype->dof();
            }
            this->tau.assign(this->total_dof, 0.0);
            this->zero.assign(this->total_dof, 0.0);

            v.reserve(this->bo.size());
            a.reserve(this->bo.size());
            X.reserve(this->bo.size());
            Xw2j.reserve(this->bo.size());
            if (this->bo.size() > 1)
            {
                f.reserve(this->bo.size() - 1);
                Ic.reserve(this->bo.size() - 1);
            }

            if (auto_start)
            {
                daemon_running.store(true, std::memory_order_release);
                daemon = std::thread(&Robot::daemon_run, this);
            }
        }
        static double calcHuntCrossleyContactForce(double z,
                                                   double dz,
                                                   double k = 2.5e5,
                                                   double p = 2,
                                                   double beta = 0.8);
        void FK(std::vector<_T> &T, std::vector<Vector6d> &v);
        void ID(std::vector<double> &tau, std::vector<double> &v_dot, std::vector<M66> &X, std::vector<Vector6d> &ext_f);
        void FD(std::vector<double> &tau, std::vector<Vector6d> &ext_f);
        void FK_vulkan(std::vector<Matrix<float, 4, 4>> &T);
        void compute_contact_forces(const std::vector<_T> &pose,
                                    const std::vector<Vector6d> &vel,
                                    std::vector<Vector6d> &out_ext_f) const;
        void collect_contacts(const std::vector<_T> &pose,
                              std::vector<ContactPoint> &contacts) const;
        size_t step_lcp(double dt);

        int get_total_dof() const { return this->total_dof; }
        bool is_floating_base() const { return this->has_virtual_root; }
        BaseJoint *get_joint(size_t idx) const { return (idx < jo.size()) ? jo[idx]->jtype : nullptr; }
        void set_gravity(double g)
        {
            std::lock_guard<std::mutex> lock(tau_mutex);
            this->gravity = g;
        }
        std::vector<Link *> get_render_links() const
        {
            std::vector<Link *> res;
            const size_t start = has_virtual_root ? 1 : 0;
            for (size_t i = start; i < bo.size(); ++i)
                res.push_back(bo[i]);
            return res;
        }

        void daemon_run()
        {
            constexpr double dt = 1e-3;
            constexpr auto step_period = std::chrono::microseconds(1000);
            auto next_tick = std::chrono::steady_clock::now();

            while (daemon_running.load(std::memory_order_acquire))
            {
                this->step_lcp(dt);
                next_tick += step_period;
                auto now = std::chrono::steady_clock::now();
                if (next_tick > now)
                    std::this_thread::sleep_until(next_tick);
                else
                    next_tick = now;
            }
        }

        void set_tau(const std::vector<double> &t)
        {
            std::lock_guard<std::mutex> lock(tau_mutex);
            this->tau = t;
        }
        void set_contact_params(const ContactParams &params)
        {
            std::lock_guard<std::mutex> lock(tau_mutex);
            this->contact_params = params;
        }
        ContactParams get_contact_params() const
        {
            std::lock_guard<std::mutex> lock(tau_mutex);
            return this->contact_params;
        }
        void summary() const;
        void step(double dt = 1e-2)
        {
            std::lock_guard<std::mutex> lock(joint_mutex);
            for (size_t i = 0; i < this->jo.size(); i++)
                this->jo[i]->jtype->step(dt);
        }

        ~Robot()
        {
            daemon_running.store(false, std::memory_order_release);
            if (daemon.joinable())
                daemon.join();
            for (Joint *j : jo)
            {
                if (j)
                {
                    delete j->jtype;
                    delete j;
                }
            }
            jo.clear();
        }
    };

};