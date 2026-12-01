#pragma once
#include <geometry.h>
#include <rmath.h>
#include <cmath>
#include <algorithm>
#include <type_traits>
#include <mutex>

namespace Engine
{

    enum JType
    {
        DEFAULT,
        REVOLUTE,
        PRISMATIC,
        FREE
    };

    struct BaseJoint
    {
        JType type = DEFAULT;
        using space_type = void;
        virtual ~BaseJoint() = default;
        virtual int dof() const { return 1; }
        virtual void jcalc(M66 &, Vector6d &) = 0;
        virtual JType get_type() = 0;
        virtual void step(double) = 0;
        virtual void integrate_velocity(double q_dot_new, double dt) = 0;
        virtual void integrate_velocities(const double *q_dot_new, double dt)
        {
            integrate_velocity(q_dot_new[0], dt);
        }
        virtual void force_set_speed(double) = 0;
        virtual double get_q_dot() = 0;
        virtual void get_q_dot_vec(double *out)
        {
            out[0] = get_q_dot();
        }
        virtual double get_q() const = 0;
        virtual double get_v_dot() const = 0;
        virtual void set_v_dot(double) = 0;
        virtual void set_v_dot_vec(const double *in)
        {
            set_v_dot(in[0]);
        }
        virtual Matrix<double, 6, 1> get_motion_subspace() const = 0;
        virtual Matrix<double, 6, 1> get_motion_subspace_col(int /*k*/) const
        {
            return get_motion_subspace();
        }
        virtual bool uses_implicit_drag() const { return false; }
        virtual void get_implicit_drag(double *out_drag) const
        {
            out_drag[0] = 0.0;
        }
        virtual double get_viscous_damping() const { return 0.5; }
    };

    class Revolute : public BaseJoint
    {
    private:
        Matrix<double, 6, 1> motion_subspace;
        Matrix<double, 6, 5> constraint_subspace;
        Vector3d axis;
        _R (*fE)(double);

        double q = 0;
        double q_dot = 0;
        double v_dot = 0;

        const double viscous = 0;
        const double coulomb = 0;

    public:
        using space_type = Matrix<double, 6, 1>;
        JType get_type() override
        {
            return this->type;
        }
        void jcalc(M66 &X, Vector6d &vj) override
        {

            X = rot(this->fE(q));
            vj = this->motion_subspace * q_dot;
        }

        Matrix<double, 6, 1> get_motion_subspace() const override
        {
            return this->motion_subspace;
        }
        void force_set_speed(double s) override
        {
            this->q_dot = s;
        }

        void set_v_dot(double v_dot) override
        {
            this->v_dot = v_dot;
        }
        double get_q_dot() override
        {
           
            return this->q_dot;
        }
        double get_q() const override
        {
            return this->q;
        }
        double get_v_dot() const override
        {
            return this->v_dot;
        }

        void step(double dt) override
        {
            q_dot += v_dot * dt;
            q += q_dot * dt;
            q = fmod(q, 2 * M_PI);
        }

        void integrate_velocity(double q_dot_new, double dt) override
        {
            if (dt > 0.0)
                v_dot = (q_dot_new - q_dot) / dt;
            q_dot = q_dot_new;
            q += q_dot * dt;
            q = fmod(q, 2 * M_PI);
        }

        Revolute(const Vector3d &axis) : axis(axis)
        {
            this->type = REVOLUTE;
            motion_subspace = Matrix<double, 6, 1>{axis[0], axis[1], axis[2], 0, 0, 0};
            if (axis[0] == 1)
            {
                this->fE = rx;
                constraint_subspace = Matrix<double, 6, 5>{0, 0, 0, 0, 0,
                                                           1, 0, 0, 0, 0,
                                                           0, 1, 0, 0, 0,
                                                           0, 0, 1, 0, 0,
                                                           0, 0, 0, 1, 0,
                                                           0, 0, 0, 0, 1};
            }
            else if (axis[1] == 1)
            {
                this->fE = ry;
                constraint_subspace = Matrix<double, 6, 5>{1, 0, 0, 0, 0,
                                                           0, 0, 0, 0, 0,
                                                           0, 1, 0, 0, 0,
                                                           0, 0, 1, 0, 0,
                                                           0, 0, 0, 1, 0,
                                                           0, 0, 0, 0, 1};
            }
            else
            {
                this->fE = rz;
                constraint_subspace = Matrix<double, 6, 5>{1, 0, 0, 0, 0,
                                                           0, 1, 0, 0, 0,
                                                           0, 0, 0, 0, 0,
                                                           0, 0, 1, 0, 0,
                                                           0, 0, 0, 1, 0,
                                                           0, 0, 0, 0, 1};
            }
        }
    };

    class Prismatic : public BaseJoint
    {
    private:
        Matrix<double, 6, 1> motion_subspace;
        Matrix<double, 6, 5> constraint_subspace;
        Vector3d axis;

        double q = 0;
        double q_dot = 0;
        double v_dot = 0;

    public:
        using space_type = Matrix<double, 6, 1>;

        JType get_type() override
        {
            return this->type;
        }

        Matrix<double, 6, 1> get_motion_subspace() const override
        {
            return this->motion_subspace;
        }
        void force_set_speed(double s) override
        {
            this->q_dot = s;
        }

        void set_v_dot(double v_dot) override
        {
            this->v_dot = v_dot;
        }

        double get_q_dot() override
        {
            return this->q_dot;
        }
        double get_q() const override
        {
            return this->q;
        }
        double get_v_dot() const override
        {
            return this->v_dot;
        }

        void step(double dt) override
        {
            q_dot += v_dot * dt;
            q += q_dot * dt;
        }

        void integrate_velocity(double q_dot_new, double dt) override
        {
            if (dt > 0.0)
                v_dot = (q_dot_new - q_dot) / dt;
            q_dot = q_dot_new;
            q += q_dot * dt;
        }

        void jcalc(M66 &X, Vector6d &vj) override
        {

            X = xlt(this->axis * q);
            vj = this->motion_subspace * q_dot;
        }

        Prismatic(const Vector3d &axis) : axis(axis)
        {
            this->type = PRISMATIC;
            motion_subspace = Matrix<double, 6, 1>{0, 0, 0, axis[0], axis[1], axis[2]};
            if (axis[2] == 1)
            {
                constraint_subspace = Matrix<double, 6, 5>{1, 0, 0, 0, 0,
                                                           0, 1, 0, 0, 0,
                                                           0, 0, 1, 0, 0,
                                                           0, 0, 0, 1, 0,
                                                           0, 0, 0, 0, 1,
                                                           0, 0, 0, 0, 0};
            }
            else if (axis[1] == 1)
            {

                constraint_subspace = Matrix<double, 6, 5>{1, 0, 0, 0, 0,
                                                           0, 1, 0, 0, 0,
                                                           0, 0, 1, 0, 0,
                                                           0, 0, 0, 1, 0,
                                                           0, 0, 0, 0, 0,
                                                           0, 0, 0, 0, 1};
            }
            else
            {
                constraint_subspace = Matrix<double, 6, 5>{1, 0, 0, 0, 0,
                                                           0, 1, 0, 0, 0,
                                                           0, 0, 1, 0, 0,
                                                           0, 0, 0, 0, 0,
                                                           0, 0, 0, 1, 0,
                                                           0, 0, 0, 0, 1};
            }
        }
    };

    class FreeJoint : public BaseJoint
    {
    private:
        Vector3d pos{0.0, 0.0, 0.0};
        double qw = 1.0, qx = 0.0, qy = 0.0, qz = 0.0; // R_{0<-1}
        Vector6d nu;                                   // body-frame [omega_B; v_B]
        Vector6d nu_dot;
        double linear_drag = 0.5;
        double angular_drag = 1.2;

        void normalize_quat()
        {
            const double norm_q = std::sqrt(qw * qw + qx * qx + qy * qy + qz * qz);
            if (norm_q > 1e-12)
            {
                qw /= norm_q;
                qx /= norm_q;
                qy /= norm_q;
                qz /= norm_q;
            }
            else
            {
                qw = 1.0;
                qx = 0.0;
                qy = 0.0;
                qz = 0.0;
            }
        }

    public:
        FreeJoint(const Vector3d &init_pos = Vector3d{0.0, 0.0, 0.0},
                  const Vector3d &init_rpy = Vector3d{0.0, 0.0, 0.0},
                  double linear_drag = 0.5,
                  double angular_drag = 1.2)
            : pos(init_pos), linear_drag(linear_drag), angular_drag(angular_drag)
        {
            this->type = FREE;
            set_rotation(rpy2rot(init_rpy));
        }

        int dof() const override { return 6; }

        JType get_type() override { return this->type; }

        _R get_rotation() const
        {
            return _R{
                1.0 - 2.0 * (qy * qy + qz * qz), 2.0 * (qx * qy - qw * qz), 2.0 * (qx * qz + qw * qy),
                2.0 * (qx * qy + qw * qz), 1.0 - 2.0 * (qx * qx + qz * qz), 2.0 * (qy * qz - qw * qx),
                2.0 * (qx * qz - qw * qy), 2.0 * (qy * qz + qw * qx), 1.0 - 2.0 * (qx * qx + qy * qy)};
        }

        void set_rotation(const _R &R)
        {
            const double trace = R[0] + R[4] + R[8];
            if (trace > 0.0)
            {
                const double s = std::sqrt(trace + 1.0) * 2.0;
                qw = 0.25 * s;
                qx = (R[7] - R[5]) / s;
                qy = (R[2] - R[6]) / s;
                qz = (R[3] - R[1]) / s;
            }
            else if (R[0] > R[4] && R[0] > R[8])
            {
                const double s = std::sqrt(1.0 + R[0] - R[4] - R[8]) * 2.0;
                qw = (R[7] - R[5]) / s;
                qx = 0.25 * s;
                qy = (R[1] + R[3]) / s;
                qz = (R[2] + R[6]) / s;
            }
            else if (R[4] > R[8])
            {
                const double s = std::sqrt(1.0 + R[4] - R[0] - R[8]) * 2.0;
                qw = (R[2] - R[6]) / s;
                qx = (R[1] + R[3]) / s;
                qy = 0.25 * s;
                qz = (R[5] + R[7]) / s;
            }
            else
            {
                const double s = std::sqrt(1.0 + R[8] - R[0] - R[4]) * 2.0;
                qw = (R[3] - R[1]) / s;
                qx = (R[2] + R[6]) / s;
                qy = (R[5] + R[7]) / s;
                qz = 0.25 * s;
            }
            normalize_quat();
        }

        void jcalc(M66 &X, Vector6d &vj) override
        {
            _R E = get_rotation().T();
            X = plx(E, pos);
            vj = nu;
        }

        Matrix<double, 6, 1> get_motion_subspace() const override
        {
            return get_motion_subspace_col(0);
        }

        Matrix<double, 6, 1> get_motion_subspace_col(int k) const override
        {
            Matrix<double, 6, 1> col;
            if (k >= 0 && k < 6)
                col[k] = 1.0;
            return col;
        }

        void get_q_dot_vec(double *out) override
        {
            for (int k = 0; k < 6; ++k)
                out[k] = nu[k];
        }

        void set_v_dot_vec(const double *in) override
        {
            for (int k = 0; k < 6; ++k)
                nu_dot[k] = in[k];
        }

        bool uses_implicit_drag() const override { return true; }

        void get_implicit_drag(double *out_drag) const override
        {
            out_drag[0] = angular_drag;
            out_drag[1] = angular_drag;
            out_drag[2] = angular_drag;
            out_drag[3] = linear_drag;
            out_drag[4] = linear_drag;
            out_drag[5] = linear_drag;
        }

        void integrate_velocities(const double *q_dot_new, double dt) override
        {
            for (int k = 0; k < 6; ++k)
            {
                if (dt > 0.0)
                    nu_dot[k] = (q_dot_new[k] - nu[k]) / dt;
                nu[k] = q_dot_new[k];
            }

            const _R R = get_rotation();
            pos += (R * Vector3d{nu[3], nu[4], nu[5]}) * dt;

            const double w_norm = std::sqrt(nu[0] * nu[0] + nu[1] * nu[1] + nu[2] * nu[2]);
            if (w_norm * dt > 1e-12)
            {
                const double half = 0.5 * w_norm * dt;
                const double s = std::sin(half) / w_norm;
                const double dw = std::cos(half);
                const double dx = nu[0] * s;
                const double dy = nu[1] * s;
                const double dz = nu[2] * s;

                const double nw = qw * dw - qx * dx - qy * dy - qz * dz;
                const double nx = qw * dx + qx * dw + qy * dz - qz * dy;
                const double ny = qw * dy - qx * dz + qy * dw + qz * dx;
                const double nz = qw * dz + qx * dy - qy * dx + qz * dw;
                qw = nw;
                qx = nx;
                qy = ny;
                qz = nz;
                normalize_quat();
            }
        }

        void step(double dt) override
        {
            double q_next[6];
            for (int k = 0; k < 6; ++k)
                q_next[k] = nu[k] + nu_dot[k] * dt;
            integrate_velocities(q_next, dt);
        }

        void integrate_velocity(double q_dot_new, double dt) override
        {
            double q_next[6];
            get_q_dot_vec(q_next);
            q_next[0] = q_dot_new;
            integrate_velocities(q_next, dt);
        }

        void force_set_speed(double s) override { nu[0] = s; }
        double get_q_dot() override { return nu[0]; }
        double get_q() const override { return pos[0]; }
        double get_v_dot() const override { return nu_dot[0]; }
        void set_v_dot(double v_d) override { nu_dot[0] = v_d; }

        Vector3d get_position() const { return pos; }
        void set_position(const Vector3d &p) { pos = p; }
        void get_quaternion(double &w, double &x, double &y, double &z) const
        {
            w = qw;
            x = qx;
            y = qy;
            z = qz;
        }
        Vector6d get_spatial_velocity() const { return nu; }
        Vector6d get_spatial_acceleration() const { return nu_dot; }
        Vector3d get_world_angular_velocity() const
        {
            return get_rotation() * Vector3d{nu[0], nu[1], nu[2]};
        }
        Vector3d get_world_linear_velocity() const
        {
            return get_rotation() * Vector3d{nu[3], nu[4], nu[5]};
        }
        void set_world_velocity(const Vector3d &w_world, const Vector3d &v_world)
        {
            const _R E = get_rotation().T();
            const Vector3d wb = E * w_world;
            const Vector3d vb = E * v_world;
            nu[0] = wb[0];
            nu[1] = wb[1];
            nu[2] = wb[2];
            nu[3] = vb[0];
            nu[4] = vb[1];
            nu[5] = vb[2];
        }
        void set_drag(double lin, double ang)
        {
            linear_drag = lin;
            angular_drag = ang;
        }
    };

}