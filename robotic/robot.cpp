#include <robot.h>
#include <algorithm>
#include <cmath>

namespace Engine
{
    namespace
    {
        void buildTangentBasis(const Vector3d &n, Vector3d &t1, Vector3d &t2)
        {
            Vector3d ref = (std::abs(n[0]) < 0.9) ? Vector3d{1.0, 0.0, 0.0} : Vector3d{0.0, 1.0, 0.0};
            t1 = cross(n, ref);
            norm(t1);
            t2 = cross(n, t1);
            norm(t2);
        }
    }

    void Part::add_child_link(Link &link)
    {
        child_link = &link;
    }

    void Robot::summary() const
    {
        std::cout << "Summary of Robot" << std::endl;
        for (size_t i = 0; i < this->p.size(); i++)
        {
            std::cout << "Joint " << i << ":  "
                      << this->bo[this->p[i]]->get_name() << "  "
                      << this->bo[this->s[i]]->get_name()
                      << std::endl;
        }
    }

    void Robot::fk_with_axes(std::vector<_T> &T,
                             std::vector<Vector6d> &vel,
                             std::vector<Vector6d> &s0_axes) const
    {
        std::lock_guard<std::mutex> lock(joint_mutex);
        T.clear();
        vel.clear();
        s0_axes.clear();

        std::vector<M66> X_local;
        T.reserve(this->bo.size());
        vel.reserve(this->bo.size());
        X_local.reserve(this->bo.size());
        s0_axes.reserve(this->total_dof);

        T.emplace_back(EYE(4));
        X_local.emplace_back(EYE(6));
        vel.emplace_back(Vector6d());

        for (size_t i = 0; i + 1 < this->bo.size(); i++)
        {
            M66 Xj;
            Vector6d vj;
            BaseJoint *joint = jo[i]->jtype;
            joint->jcalc(Xj, vj);

            M66 Xip = (joint->get_type() == JType::REVOLUTE)
                          ? rot_mul_xlt(Xj, jo[i]->parent2joint)
                          : (Xj * jo[i]->parent2joint);
            M66 Xi0 = Xip * X_local[this->lambda[i]];
            X_local.emplace_back(Xi0);
            _R E;
            Vector3d p;
            inv_plx(Xi0, E, p);
            T.emplace_back(getTransformMat(E.T(), p));

            M66 X0i = plx(E.T(), E * p * (-1.0));
            const int d = joint->dof();
            for (int k = 0; k < d; ++k)
            {
                s0_axes.emplace_back(X0i * joint->get_motion_subspace_col(k));
            }
            vel.emplace_back(vel[this->lambda[i]] + X0i * vj);
        }
    }

    void Robot::FK(std::vector<_T> &T, std::vector<Vector6d> &v)
    {
        std::vector<Vector6d> unused_axes;
        this->fk_with_axes(T, v, unused_axes);
    }

    void Robot::FK_vulkan(std::vector<Matrix<float, 4, 4>> &T)
    {
        std::lock_guard<std::mutex> lock(joint_mutex);
        std::vector<M66> X_local;
        T.clear();
        if (!this->has_virtual_root)
            T.emplace_back(EYE(4));
        X_local.emplace_back(EYE(6));

        for (size_t i = 0; i + 1 < this->bo.size(); i++)
        {
            M66 Xj;
            Vector6d vj;
            BaseJoint *joint = jo[i]->jtype;
            joint->jcalc(Xj, vj);

            M66 Xip = (joint->get_type() == JType::REVOLUTE)
                          ? rot_mul_xlt(Xj, jo[i]->parent2joint)
                          : (Xj * jo[i]->parent2joint);
            M66 Xi0 = Xip * X_local[this->lambda[i]];
            X_local.emplace_back(Xi0);
            _R E;
            Vector3d p;
            inv_plx(Xi0, E, p);
            T.emplace_back(getTransformMat(E.T(), p));
        }
    }

    void Robot::collect_contacts(const std::vector<_T> &pose,
                                 std::vector<ContactPoint> &contacts) const
    {
        contacts.clear();
        const _R eye3 = EYE(3);
        const Vector3d zero3{0.0, 0.0, 0.0};
        _R r;
        Vector3d tvec;
        int code = 0;
        for (size_t i = 0; i < objs.size(); i++)
        {
            const auto &obj_shapes = objs[i]->get_shapes();
            // Skip j = 0 (static base_link) because it has zero generalized mobility
            for (size_t j = 1; j < bo.size(); j++)
            {
                _T link_pose = pose[j];
                getRT(link_pose, r, tvec);
                const auto &robo_shapes = bo[j]->get_shapes();
                for (const auto &os : obj_shapes)
                {
                    for (const auto &rs : robo_shapes)
                    {
                        std::vector<contact_results> cresults;
                        if (shape_Intersection(os, eye3, zero3, rs, r, tvec, 32, cresults, code))
                        {
                            for (const contact_results &cresult : cresults)
                            {
                                Vector3d cnormal = cresult.normal * (-1.0);
                                norm(cnormal);
                                double depth = std::max(0.0, -cresult.depth);
                                contacts.push_back(ContactPoint{static_cast<int>(j), cresult.points, cnormal, depth});
                            }
                        }
                    }
                }
            }
        }
    }

    void Robot::compute_contact_forces(const std::vector<_T> &pose,
                                       const std::vector<Vector6d> &vel,
                                       std::vector<Vector6d> &out_ext_f) const
    {
        out_ext_f.assign(this->bo.size(), Vector6d());
        const _R eye3 = EYE(3);
        const Vector3d zero3{0.0, 0.0, 0.0};
        _R r;
        Vector3d tvec;
        int code = 0;
        for (size_t i = 0; i < objs.size(); i++)
        {
            const auto &obj_shapes = objs[i]->get_shapes();
            for (size_t j = 0; j < bo.size(); j++)
            {
                _T link_pose = pose[j];
                getRT(link_pose, r, tvec);
                const auto &robo_shapes = bo[j]->get_shapes();
                for (const auto &os : obj_shapes)
                {
                    for (const auto &rs : robo_shapes)
                    {
                        std::vector<contact_results> cresults;
                        if (shape_Intersection(os, eye3, zero3, rs, r, tvec, 32, cresults, code))
                        {
                            Vector3d w = {vel[j][0], vel[j][1], vel[j][2]};
                            Vector3d v0 = {vel[j][3], vel[j][4], vel[j][5]};
                            Vector6d spatialForce;

                            for (const contact_results &cresult : cresults)
                            {
                                Vector3d cpoint = cresult.points;
                                Vector3d cnormal = cresult.normal * (-1.0);
                                norm(cnormal);
                                double z = cresult.depth;
                                double dz = dot(v0 + cross(w, cpoint), cnormal);
                                double force = Robot::calcHuntCrossleyContactForce(z, dz);
                                Vector3d f_lin = cnormal * force;
                                spatialForce += catRow(cross(cpoint, f_lin), f_lin);
                            }

                            out_ext_f[j] += spatialForce;
                        }
                    }
                }
            }
        }
    }

    void Robot::ID(std::vector<double> &tau, std::vector<double> &v_dot, std::vector<M66> &X, std::vector<Vector6d> &ext_f)
    {
        this->v.clear();
        this->a.clear();
        this->f.clear();
        this->Xw2j.clear();
        X.clear();

        const size_t n = this->jo.size();
        const int nv = this->total_dof;
        tau.assign(nv, 0.0);

        double g = 9.81;
        {
            std::lock_guard<std::mutex> lock(tau_mutex);
            g = this->gravity;
        }

        v.emplace_back(Vector6d());
        X.emplace_back(EYE(6));
        Xw2j.emplace_back(EYE(6));
        a.emplace_back(Vector6d({0, 0, 0, 0, 0, g}));
        for (size_t i = 0; i < n; i++)
        {
            M66 Xj;
            M66 Xi0;
            Vector6d vj;
            BaseJoint *joint = jo[i]->jtype;
            joint->jcalc(Xj, vj);
            M66 I = bo[i + 1]->get_inertia();
            M66 Xip = (joint->get_type() == JType::REVOLUTE)
                          ? rot_mul_xlt(Xj, jo[i]->parent2joint)
                          : (Xj * jo[i]->parent2joint);

            Xi0 = Xip * Xw2j[this->lambda[i]];
            Vector6d vi = Xip * v[this->lambda[i]] + vj;

            Vector6d s_vdot;
            const int d = joint->dof();
            const int off = this->dof_offsets[i];
            for (int k = 0; k < d; ++k)
                s_vdot += joint->get_motion_subspace_col(k) * v_dot[off + k];

            Vector6d ai = Xip * a[this->lambda[i]] + s_vdot + crm(vi) * vj;

            X.emplace_back(std::move(Xip));
            f.emplace_back(I * ai + crf(vi) * (I * vi) - force_trans(Xi0, ext_f[i + 1]));
            Xw2j.emplace_back(std::move(Xi0));
            v.emplace_back(std::move(vi));
            a.emplace_back(std::move(ai));
        }

        for (int i = static_cast<int>(n) - 1; i >= 0; i--)
        {
            BaseJoint *joint = jo[i]->jtype;
            const int d = joint->dof();
            const int off = this->dof_offsets[i];
            for (int k = 0; k < d; ++k)
            {
                tau[off + k] = (joint->get_motion_subspace_col(k).T() * f[i])[0];
            }
            if (this->lambda[i] != 0)
                f[this->lambda[i] - 1] = f[this->lambda[i] - 1] + (X[i + 1] ^ f[i]);
        }
    }

    void Robot::assemble_mass_matrix(std::vector<double> &H_flat)
    {
        const size_t n = this->jo.size();
        const int nv = this->total_dof;
        H_flat.assign(static_cast<size_t>(nv) * static_cast<size_t>(nv), 0.0);
        this->Ic.clear();

        for (size_t i = 1; i < this->bo.size(); i++)
        {
            this->Ic.emplace_back(this->bo[i]->get_inertia());
        }

        for (int i = static_cast<int>(n) - 1; i >= 0; i--)
        {
            BaseJoint *joint_i = jo[i]->jtype;
            if (this->lambda[i] != 0)
            {
                this->Ic[this->lambda[i] - 1] += XTIX(this->X[i + 1], this->Ic[i]);
            }

            const int di = joint_i->dof();
            const int off_i = this->dof_offsets[i];
            for (int a = 0; a < di; ++a)
            {
                auto Si_a = joint_i->get_motion_subspace_col(a);
                auto F = this->Ic[i] * Si_a;
                for (int b = a; b < di; ++b)
                {
                    const double hab = (joint_i->get_motion_subspace_col(b) * F)[0];
                    H_flat[(off_i + a) * nv + (off_i + b)] = hab;
                    H_flat[(off_i + b) * nv + (off_i + a)] = hab;
                }

                int j = i;
                while (this->lambda[j] != 0)
                {
                    F = this->X[j + 1] ^ F;
                    j = this->lambda[j] - 1;
                    BaseJoint *joint_j = jo[j]->jtype;
                    const int dj = joint_j->dof();
                    const int off_j = this->dof_offsets[j];
                    for (int b = 0; b < dj; ++b)
                    {
                        const double hij = (F * joint_j->get_motion_subspace_col(b))[0];
                        H_flat[(off_i + a) * nv + (off_j + b)] = hij;
                        H_flat[(off_j + b) * nv + (off_i + a)] = hij;
                    }
                }
            }
        }
    }

    void Robot::FD(std::vector<double> &tau, std::vector<Vector6d> &ext_f)
    {
        const int nv = this->total_dof;
        if (nv == 0)
            return;

        this->X.clear();
        std::vector<double> C;
        this->ID(C, zero, this->X, ext_f);

        std::vector<double> H_flat;
        this->assemble_mass_matrix(H_flat);

        std::vector<double> qdot(nv, 0.0);
        std::vector<double> rhs(nv, 0.0);
        for (size_t i = 0; i < this->jo.size(); ++i)
        {
            BaseJoint *joint = this->jo[i]->jtype;
            const int d = joint->dof();
            const int off = this->dof_offsets[i];
            joint->get_q_dot_vec(&qdot[off]);
            const double damp = joint->uses_implicit_drag() ? 0.0 : joint->get_viscous_damping();
            for (int k = 0; k < d; ++k)
                rhs[off + k] = tau[off + k] - C[off + k] - damp * qdot[off + k];
        }

        std::vector<double> qddot(nv, 0.0);
        Solver::choleskySolve(H_flat.data(), rhs.data(), qddot.data(), nv);
        for (size_t i = 0; i < this->jo.size(); ++i)
        {
            this->jo[i]->jtype->set_v_dot_vec(&qddot[this->dof_offsets[i]]);
        }
    }

    void Robot::prepare_lcp_step(double dt, RobotLCPStepState &state)
    {
        const int nv = this->total_dof;
        state.nv = nv;
        this->fk_with_axes(state.pose, state.vel, state.s0_axes);
        if (nv == 0)
        {
            state.L.clear();
            state.qdot.clear();
            state.qdot_free.clear();
            return;
        }

        std::vector<double> local_tau;
        {
            std::lock_guard<std::mutex> lock(tau_mutex);
            local_tau = this->tau;
        }

        std::vector<Vector6d> zero_ext_f(this->bo.size());
        std::vector<double> C;
        this->X.clear();
        this->ID(C, this->zero, this->X, zero_ext_f);

        std::vector<double> H_flat;
        this->assemble_mass_matrix(H_flat);

        state.qdot.assign(nv, 0.0);
        std::vector<double> rhs(nv, 0.0);
        for (size_t i = 0; i < this->jo.size(); ++i)
        {
            BaseJoint *joint = this->jo[i]->jtype;
            const int d = joint->dof();
            const int off = this->dof_offsets[i];
            joint->get_q_dot_vec(&state.qdot[off]);
            const double damp = joint->uses_implicit_drag() ? 0.0 : joint->get_viscous_damping();
            for (int k = 0; k < d; ++k)
                rhs[off + k] = local_tau[off + k] - C[off + k] - damp * state.qdot[off + k];
        }

        state.L.assign(static_cast<size_t>(nv) * static_cast<size_t>(nv), 0.0);
        if (!Solver::choleskyFactorize(H_flat.data(), state.L.data(), nv))
            throw std::runtime_error("Mass matrix H is not positive definite.");

        std::vector<double> qddot_free(nv, 0.0);
        Solver::choleskyBackSolve(state.L.data(), rhs.data(), qddot_free.data(), nv);

        state.qdot_free.assign(nv, 0.0);
        for (size_t i = 0; i < this->jo.size(); ++i)
        {
            BaseJoint *joint = this->jo[i]->jtype;
            const int d = joint->dof();
            const int off = this->dof_offsets[i];
            if (joint->uses_implicit_drag())
            {
                double drag[6] = {};
                joint->get_implicit_drag(drag);
                for (int k = 0; k < d; ++k)
                {
                    state.qdot_free[off + k] =
                        (state.qdot[off + k] + dt * qddot_free[off + k]) / (1.0 + drag[k] * dt);
                }
            }
            else
            {
                for (int k = 0; k < d; ++k)
                    state.qdot_free[off + k] = state.qdot[off + k] + dt * qddot_free[off + k];
            }
        }
    }

    void Robot::fill_body_jacobian_row(int body_index,
                                        const Vector3d &point,
                                        const Vector3d &dir,
                                        const std::vector<Vector6d> &s0_axes,
                                        double sign,
                                        double *row_out) const
    {
        if (body_index <= 0)
            return;

        int j = body_index - 1;
        while (j >= 0)
        {
            const int d = this->jo[j]->jtype->dof();
            const int off = this->dof_offsets[j];
            for (int k = 0; k < d; ++k)
            {
                const int idx = off + k;
                const Vector3d sw = {s0_axes[idx][0], s0_axes[idx][1], s0_axes[idx][2]};
                const Vector3d sv = {s0_axes[idx][3], s0_axes[idx][4], s0_axes[idx][5]};
                const Vector3d v_unit = sv + cross(sw, point);
                row_out[idx] += sign * dot(dir, v_unit);
            }
            if (this->lambda[j] == 0)
                break;
            j = this->lambda[j] - 1;
        }
    }

    void Robot::apply_lcp_velocities(const double *qdot_new, double dt)
    {
        std::lock_guard<std::mutex> lock(joint_mutex);
        for (size_t i = 0; i < this->jo.size(); ++i)
        {
            this->jo[i]->jtype->integrate_velocities(qdot_new + this->dof_offsets[i], dt);
        }
    }

    size_t Robot::step_lcp(double dt)
    {
        const int n = this->total_dof;
        if (n == 0 || dt <= 0.0)
            return 0;

        RobotLCPStepState state;
        this->prepare_lcp_step(dt, state);

        std::vector<ContactPoint> contacts;
        this->collect_contacts(state.pose, contacts);

        ContactParams params;
        {
            std::lock_guard<std::mutex> lock(tau_mutex);
            params = this->contact_params;
        }

        std::vector<double> qdot_new = state.qdot_free;

        if (!contacts.empty())
        {
            const bool use_friction = (params.friction > 0.0);
            const int rows_per_contact = use_friction ? 3 : 1;
            const int num_contacts = static_cast<int>(contacts.size());
            const int m = num_contacts * rows_per_contact;

            std::vector<double> J(static_cast<size_t>(m) * static_cast<size_t>(n), 0.0);
            std::vector<double> b_lcp(m, 0.0);

            for (int c = 0; c < num_contacts; ++c)
            {
                const ContactPoint &cp = contacts[c];
                Vector3d t1, t2;
                if (use_friction)
                    buildTangentBasis(cp.normal, t1, t2);

                const int row_n = c * rows_per_contact;
                const int row_t1 = row_n + 1;
                const int row_t2 = row_n + 2;

                this->fill_body_jacobian_row(cp.body_index, cp.point, cp.normal, state.s0_axes, 1.0, &J[row_n * n]);
                if (use_friction)
                {
                    this->fill_body_jacobian_row(cp.body_index, cp.point, t1, state.s0_axes, 1.0, &J[row_t1 * n]);
                    this->fill_body_jacobian_row(cp.body_index, cp.point, t2, state.s0_axes, 1.0, &J[row_t2 * n]);
                }

                double vn_prev = 0.0;
                double vn_free = 0.0;
                for (int k = 0; k < n; ++k)
                {
                    vn_prev += J[row_n * n + k] * state.qdot[k];
                    vn_free += J[row_n * n + k] * state.qdot_free[k];
                }

                const double v_rest = (vn_prev < -params.restitution_vel_thresh)
                                          ? (-params.restitution * vn_prev)
                                          : 0.0;
                const double pen = std::max(0.0, cp.depth - params.slop);
                const double v_baum = (params.erp * pen) / dt;
                const double v_target = std::max(v_rest, v_baum);

                b_lcp[row_n] = vn_free - v_target;

                if (use_friction)
                {
                    double vt1_free = 0.0;
                    double vt2_free = 0.0;
                    for (int k = 0; k < n; ++k)
                    {
                        vt1_free += J[row_t1 * n + k] * state.qdot_free[k];
                        vt2_free += J[row_t2 * n + k] * state.qdot_free[k];
                    }
                    b_lcp[row_t1] = vt1_free;
                    b_lcp[row_t2] = vt2_free;
                }
            }

            std::vector<double> Y(static_cast<size_t>(m) * static_cast<size_t>(n), 0.0);
            for (int r = 0; r < m; ++r)
            {
                Solver::choleskyBackSolve(state.L.data(), &J[r * n], &Y[r * n], n);
            }

            std::vector<double> W(static_cast<size_t>(m) * static_cast<size_t>(m), 0.0);
            for (int r = 0; r < m; ++r)
            {
                for (int s = r; s < m; ++s)
                {
                    double val = 0.0;
                    for (int k = 0; k < n; ++k)
                        val += J[r * n + k] * Y[s * n + k];
                    if (r == s)
                        val += params.cfm;
                    W[r * m + s] = val;
                    W[s * m + r] = val;
                }
            }

            std::vector<double> impulses(m, 0.0);
            if (use_friction)
            {
                LCPsolver::solveContactFriction(W.data(), b_lcp.data(), impulses.data(),
                                                num_contacts, params.friction,
                                                params.max_iter, params.tol);
            }
            else
            {
                LCPsolver::solve(W.data(), b_lcp.data(), impulses.data(), m,
                                 params.max_iter, params.tol);
            }

            for (int r = 0; r < m; ++r)
            {
                const double imp = impulses[r];
                if (imp == 0.0)
                    continue;
                for (int k = 0; k < n; ++k)
                    qdot_new[k] += Y[r * n + k] * imp;
            }
        }

        this->apply_lcp_velocities(qdot_new.data(), dt);
        return contacts.size();
    }

    double Robot::calcHuntCrossleyContactForce(
        double z,
        double dz,
        double k,
        double p,
        double beta)
    {
        if (z >= 0.0)
            return 0.0;
        double springForce = k * std::pow(-z, p);
        double dampingForce = springForce * (-beta * dz);
        double force = springForce + dampingForce;

        return std::max(0.0, force);
    }

}
