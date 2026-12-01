#include <world.h>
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

    void World::emplace(Link &i, int id)
    {
        links.insert(std::pair<int, Link *>(id, &i));
    }

    void World::project_frame(std::vector<Point2i> &projs, std::vector<_T> &t)
    {
        for (auto trans : t)
        {
            _T to_cam = inv(this->pose[-2]) * trans;
            Vector4d origin = to_cam * Vector4d{0, 0, 0, 1};
            Vector4d x = to_cam * Vector4d{0.05, 0, 0, 1};
            Vector4d y = to_cam * Vector4d{0, 0.05, 0, 1};
            Vector4d z = to_cam * Vector4d{0, 0, 0.05, 1};
            std::vector<Vector3d> cube_in_camera = to_3d(std::vector<Vector4d>{origin, x, y, z});
            projs.reserve(cube_in_camera.size());
            cam.project_all(cube_in_camera, projs);
        }
    }

    std::future<std::vector<pixel>> World::project()
    {
        std::vector<Mesh> cubes;
        const Vector4d light_dir = {-2, -2, 5, 1};
        {
            std::lock_guard<std::mutex> lock(m);
            std::lock_guard<std::mutex> sim_lock(sim_mutex);
            for (auto robot_iter = robots.begin(); robot_iter != robots.end(); robot_iter++)
            {
                std::vector<_T> robot_pose;
                std::vector<Vector6d> robot_v;
                (*robot_iter)->FK(robot_pose, robot_v);
                const size_t start = (*robot_iter)->is_floating_base() ? 1 : 0;
                for (size_t i = start; i < (*robot_iter)->bo.size(); i++)
                {
                    Link it = *(*robot_iter)->bo[i];
                    it.transform(inv(pose[-2]) * robot_pose[i]);
                    cam.project(it);
                    cubes.push_back(it.mesh);
                }
            }

            for (auto obj_iter = objs.begin(); obj_iter != objs.end(); obj_iter++)
            {
                Link it = *(*obj_iter);
                it.transform(inv(pose[-2]));
                cam.project(it);
                cubes.push_back(it.mesh);
            }
        }
        Vector4d v = _T{0, 1, 0, 0, 0, 0, 1, 0, 1, 0, 0, 0, 0, 0, 0, 1} * inv(pose[-2]) * light_dir;
        return this->raster.parallel_rasterize(cubes, v);
    }

    void World::emplace(Link &i)
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        this->objs.emplace_back(&i);
    }

    std::vector<Vector4d> World::getCoord(int id, int base)
    {
        Link it = *links.at(id);
        it.transform(inv(pose[base]));
        return std::move(it.get_corners());
    }

    const std::vector<Link *> World::getAllLinks() const
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        std::vector<Link *> all_links;
        for (const Robot *rp : robots)
        {
            auto r_links = rp->get_render_links();
            all_links.insert(all_links.end(), r_links.begin(), r_links.end());
        }

        for (Link *obj : objs)
            all_links.emplace_back(obj);

        return all_links;
    }

    void World::getAllPoses(std::vector<Matrix<float, 4, 4>> &poses) const
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        poses.clear();
        for (Robot *rp : robots)
        {
            std::vector<Matrix<float, 4, 4>> r_poses;
            rp->FK_vulkan(r_poses);
            poses.insert(poses.end(), r_poses.begin(), r_poses.end());
        }
        for (size_t i = 0; i < objs.size(); ++i)
        {
            poses.emplace_back(Matrix<float, 4, 4>(EYE(4)));
        }
    }

    Robot *World::parse_robot(std::initializer_list<Part> jo)
    {
        int body_num = 0;
        std::vector<Link *> r_links;
        std::vector<Joint *> r_joints;
        std::vector<int> vp;
        std::vector<int> vs;
        std::unordered_map<Link *, int> upart_map;
        for (auto iter = jo.begin(); iter != jo.end(); iter++)
        {
            if (upart_map.find(iter->parent_link) == upart_map.end())
            {
                upart_map.insert(std::pair<Link *, int>(iter->parent_link, body_num));
                this->emplace(*iter->parent_link, body_num);
                r_links.emplace_back(iter->parent_link);
                body_num++;
            }
            for (auto p = jo.begin(); p != jo.end(); p++)
            {
                if (p->parent_link == iter->parent_link)
                {
                    if (upart_map.find(p->child_link) == upart_map.end())
                    {
                        upart_map.insert(std::pair<Link *, int>(p->child_link, body_num));
                        this->emplace(*p->child_link, body_num);
                        r_links.emplace_back(p->child_link);
                        r_joints.emplace_back(new Joint(*p));
                        vp.push_back(upart_map[iter->parent_link]);
                        vs.push_back(upart_map[p->child_link]);
                        body_num++;
                    }
                }
            }
        }
        Robot *rp = new Robot(vp, vs, r_joints, r_links, objs, /*auto_start=*/false, /*has_virtual_root=*/false);
        {
            std::lock_guard<std::mutex> lock(sim_mutex);
            rp->set_gravity(world_gravity);
            this->robots.emplace_back(rp);
        }
        if (auto_start_sim)
            start_simulation();
        return rp;
    }

    Robot *World::add_floating_body(Link &body,
                                    Vector3d init_pos,
                                    Vector3d init_rpy,
                                    double linear_drag,
                                    double angular_drag)
    {
        return parse_floating_robot(body, {}, init_pos, init_rpy, linear_drag, angular_drag);
    }

    Robot *World::parse_floating_robot(Link &root_link,
                                       std::initializer_list<Part> jo,
                                       Vector3d init_pos,
                                       Vector3d init_rpy,
                                       double linear_drag,
                                       double angular_drag)
    {
        std::vector<Link *> r_links = {nullptr, &root_link};
        std::vector<Joint *> r_joints = {
            new Joint(new FreeJoint(init_pos, init_rpy, linear_drag, angular_drag))};
        std::vector<int> vp = {0};
        std::vector<int> vs = {1};

        std::unordered_map<Link *, int> upart_map;
        upart_map[&root_link] = 1;
        int body_num = 2;

        bool added = true;
        while (added)
        {
            added = false;
            for (const Part &p : jo)
            {
                auto it_parent = upart_map.find(p.parent_link);
                if (it_parent != upart_map.end() && upart_map.find(p.child_link) == upart_map.end())
                {
                    upart_map[p.child_link] = body_num;
                    this->emplace(*p.child_link, body_num);
                    r_links.emplace_back(p.child_link);
                    r_joints.emplace_back(new Joint(p));
                    vp.push_back(it_parent->second);
                    vs.push_back(body_num);
                    body_num++;
                    added = true;
                }
            }
        }

        Robot *rp = new Robot(vp, vs, r_joints, r_links, objs, /*auto_start=*/false, /*has_virtual_root=*/true);
        {
            std::lock_guard<std::mutex> lock(sim_mutex);
            rp->set_gravity(world_gravity);
            this->robots.emplace_back(rp);
        }
        if (auto_start_sim)
            start_simulation();
        return rp;
    }

    void World::start_simulation()
    {
        if (sim_running.load(std::memory_order_acquire))
            return;
        sim_running.store(true, std::memory_order_release);
        sim_thread = std::thread(&World::sim_loop, this);
    }

    void World::stop_simulation()
    {
        sim_running.store(false, std::memory_order_release);
        if (sim_thread.joinable())
            sim_thread.join();
    }

    void World::set_contact_params(const ContactParams &params)
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        this->contact_params = params;
    }

    ContactParams World::get_contact_params() const
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        return this->contact_params;
    }

    void World::set_gravity(double g)
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        this->world_gravity = g;
        for (Robot *rp : robots)
            rp->set_gravity(g);
    }

    void World::sim_loop()
    {
        constexpr double dt = 1e-3;
        constexpr auto step_period = std::chrono::microseconds(1000);
        auto next_tick = std::chrono::steady_clock::now();

        while (sim_running.load(std::memory_order_acquire))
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

    size_t World::step_lcp(double dt)
    {
        std::lock_guard<std::mutex> lock(sim_mutex);
        if (robots.empty() || dt <= 0.0)
            return 0;

        const ContactParams params = this->contact_params;
        const size_t num_robots = robots.size();

        // 1. Prepare unconstrained dynamics (FK, RNEA bias, CRBA Cholesky, free velocity) per robot
        std::vector<RobotLCPStepState> states(num_robots);
        std::vector<int> robot_dof_offsets(num_robots, 0);
        int N_total = 0;
        for (size_t r = 0; r < num_robots; ++r)
        {
            robot_dof_offsets[r] = N_total;
            robots[r]->prepare_lcp_step(dt, states[r]);
            N_total += states[r].nv;
        }

        if (N_total == 0)
            return 0;

        std::vector<double> qdot_all(N_total, 0.0);
        std::vector<double> qdot_free_all(N_total, 0.0);
        for (size_t r = 0; r < num_robots; ++r)
        {
            const int off = robot_dof_offsets[r];
            for (int k = 0; k < states[r].nv; ++k)
            {
                qdot_all[off + k] = states[r].qdot[k];
                qdot_free_all[off + k] = states[r].qdot_free[k];
            }
        }

        // 2. Collect all narrow-phase contacts (static obstacles, fixed pedestals, robot-robot)
        std::vector<WorldContact> contacts;
        const _R eye3 = EYE(3);
        const Vector3d zero3{0.0, 0.0, 0.0};
        _R R1, R2;
        Vector3d t1_vec, t2_vec;
        int code = 0;

        // 2a. Static obstacles vs movable robot links
        for (size_t i = 0; i < objs.size(); ++i)
        {
            const auto &obj_shapes = objs[i]->get_shapes();
            for (size_t r = 0; r < num_robots; ++r)
            {
                for (size_t j = 1; j < robots[r]->bo.size(); ++j)
                {
                    _T pB = states[r].pose[j];
                    getRT(pB, R2, t2_vec);
                    const auto &robo_shapes = robots[r]->bo[j]->get_shapes();
                    for (const auto &os : obj_shapes)
                    {
                        for (const auto &rs : robo_shapes)
                        {
                            std::vector<contact_results> cresults;
                            if (shape_Intersection(os, eye3, zero3, rs, R2, t2_vec, 32, cresults, code))
                            {
                                for (const auto &cr : cresults)
                                {
                                    Vector3d cnormal = cr.normal * (-1.0);
                                    norm(cnormal);
                                    double depth = std::max(0.0, -cr.depth);
                                    contacts.push_back(WorldContact{
                                        -1, -1,
                                        static_cast<int>(r), static_cast<int>(j),
                                        cr.points, cnormal, depth});
                                }
                            }
                        }
                    }
                }
            }
        }

        // 2b. Fixed robot pedestals (bo[0] when !is_floating_base()) vs other robots' movable links
        for (size_t r1 = 0; r1 < num_robots; ++r1)
        {
            if (robots[r1]->is_floating_base() || robots[r1]->bo.empty())
                continue;
            const auto &pedestal_shapes = robots[r1]->bo[0]->get_shapes();
            for (size_t r2 = 0; r2 < num_robots; ++r2)
            {
                if (r2 == r1)
                    continue;
                for (size_t j2 = 1; j2 < robots[r2]->bo.size(); ++j2)
                {
                    _T pB = states[r2].pose[j2];
                    getRT(pB, R2, t2_vec);
                    const auto &shapes2 = robots[r2]->bo[j2]->get_shapes();
                    for (const auto &s1 : pedestal_shapes)
                    {
                        for (const auto &s2 : shapes2)
                        {
                            std::vector<contact_results> cresults;
                            if (shape_Intersection(s1, eye3, zero3, s2, R2, t2_vec, 32, cresults, code))
                            {
                                for (const auto &cr : cresults)
                                {
                                    Vector3d cnormal = cr.normal * (-1.0);
                                    norm(cnormal);
                                    double depth = std::max(0.0, -cr.depth);
                                    contacts.push_back(WorldContact{
                                        -1, -1,
                                        static_cast<int>(r2), static_cast<int>(j2),
                                        cr.points, cnormal, depth});
                                }
                            }
                        }
                    }
                }
            }
        }

        // 2c. Movable link (r1, j1 >= 1) vs movable link (r2 > r1, j2 >= 1)
        for (size_t r1 = 0; r1 < num_robots; ++r1)
        {
            for (size_t j1 = 1; j1 < robots[r1]->bo.size(); ++j1)
            {
                _T pA = states[r1].pose[j1];
                getRT(pA, R1, t1_vec);
                const auto &shapes1 = robots[r1]->bo[j1]->get_shapes();

                for (size_t r2 = r1 + 1; r2 < num_robots; ++r2)
                {
                    for (size_t j2 = 1; j2 < robots[r2]->bo.size(); ++j2)
                    {
                        _T pB = states[r2].pose[j2];
                        getRT(pB, R2, t2_vec);
                        const auto &shapes2 = robots[r2]->bo[j2]->get_shapes();

                        for (const auto &s1 : shapes1)
                        {
                            for (const auto &s2 : shapes2)
                            {
                                std::vector<contact_results> cresults;
                                if (shape_Intersection(s1, R1, t1_vec, s2, R2, t2_vec, 32, cresults, code))
                                {
                                    for (const auto &cr : cresults)
                                    {
                                        Vector3d cnormal = cr.normal * (-1.0); // FROM A (r1) TO B (r2)
                                        norm(cnormal);
                                        double depth = std::max(0.0, -cr.depth);
                                        contacts.push_back(WorldContact{
                                            static_cast<int>(r1), static_cast<int>(j1),
                                            static_cast<int>(r2), static_cast<int>(j2),
                                            cr.points, cnormal, depth});
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        // 3. Coupled Delassus LCP solve
        std::vector<double> qdot_new_all = qdot_free_all;
        if (!contacts.empty())
        {
            const bool use_friction = (params.friction > 0.0);
            const int rows_per_contact = use_friction ? 3 : 1;
            const int num_contacts = static_cast<int>(contacts.size());
            const int m = num_contacts * rows_per_contact;

            std::vector<double> J(static_cast<size_t>(m) * static_cast<size_t>(N_total), 0.0);
            std::vector<double> Y(static_cast<size_t>(m) * static_cast<size_t>(N_total), 0.0);
            std::vector<double> b_lcp(m, 0.0);

            for (int c = 0; c < num_contacts; ++c)
            {
                const WorldContact &wc = contacts[c];
                Vector3d tan1, tan2;
                if (use_friction)
                    buildTangentBasis(wc.normal, tan1, tan2);

                const int row_n = c * rows_per_contact;
                const int row_t1 = row_n + 1;
                const int row_t2 = row_n + 2;

                if (wc.robot_a >= 0)
                {
                    const int ra = wc.robot_a;
                    const int off_a = robot_dof_offsets[ra];
                    robots[ra]->fill_body_jacobian_row(wc.body_a, wc.point, wc.normal, states[ra].s0_axes, -1.0, &J[row_n * N_total + off_a]);
                    if (use_friction)
                    {
                        robots[ra]->fill_body_jacobian_row(wc.body_a, wc.point, tan1, states[ra].s0_axes, -1.0, &J[row_t1 * N_total + off_a]);
                        robots[ra]->fill_body_jacobian_row(wc.body_a, wc.point, tan2, states[ra].s0_axes, -1.0, &J[row_t2 * N_total + off_a]);
                    }
                }

                const int rb = wc.robot_b;
                const int off_b = robot_dof_offsets[rb];
                robots[rb]->fill_body_jacobian_row(wc.body_b, wc.point, wc.normal, states[rb].s0_axes, 1.0, &J[row_n * N_total + off_b]);
                if (use_friction)
                {
                    robots[rb]->fill_body_jacobian_row(wc.body_b, wc.point, tan1, states[rb].s0_axes, 1.0, &J[row_t1 * N_total + off_b]);
                    robots[rb]->fill_body_jacobian_row(wc.body_b, wc.point, tan2, states[rb].s0_axes, 1.0, &J[row_t2 * N_total + off_b]);
                }

                auto eval_row_dot = [&](int row_idx, const std::vector<double> &qd) -> double
                {
                    double acc = 0.0;
                    if (wc.robot_a >= 0)
                    {
                        const int off_a = robot_dof_offsets[wc.robot_a];
                        const int nv_a = states[wc.robot_a].nv;
                        for (int k = 0; k < nv_a; ++k)
                            acc += J[row_idx * N_total + off_a + k] * qd[off_a + k];
                    }
                    const int off_b = robot_dof_offsets[rb];
                    const int nv_b = states[rb].nv;
                    for (int k = 0; k < nv_b; ++k)
                        acc += J[row_idx * N_total + off_b + k] * qd[off_b + k];
                    return acc;
                };

                const double vn_prev = eval_row_dot(row_n, qdot_all);
                const double vn_free = eval_row_dot(row_n, qdot_free_all);

                const double v_rest = (vn_prev < -params.restitution_vel_thresh)
                                          ? (-params.restitution * vn_prev)
                                          : 0.0;
                const double pen = std::max(0.0, wc.depth - params.slop);
                const double v_baum = (params.erp * pen) / dt;
                const double v_target = std::max(v_rest, v_baum);
                b_lcp[row_n] = vn_free - v_target;

                if (use_friction)
                {
                    b_lcp[row_t1] = eval_row_dot(row_t1, qdot_free_all);
                    b_lcp[row_t2] = eval_row_dot(row_t2, qdot_free_all);
                }

                // Back-solve Y = H^-1 * J^T only on the active robot blocks for each row
                for (int r_row = row_n; r_row < row_n + rows_per_contact; ++r_row)
                {
                    if (wc.robot_a >= 0)
                    {
                        const int ra = wc.robot_a;
                        const int off_a = robot_dof_offsets[ra];
                        Solver::choleskyBackSolve(states[ra].L.data(),
                                                  &J[r_row * N_total + off_a],
                                                  &Y[r_row * N_total + off_a],
                                                  states[ra].nv);
                    }
                    Solver::choleskyBackSolve(states[rb].L.data(),
                                              &J[r_row * N_total + off_b],
                                              &Y[r_row * N_total + off_b],
                                              states[rb].nv);
                }
            }

            std::vector<double> W(static_cast<size_t>(m) * static_cast<size_t>(m), 0.0);
            for (int r = 0; r < m; ++r)
            {
                for (int s = r; s < m; ++s)
                {
                    double val = 0.0;
                    for (int k = 0; k < N_total; ++k)
                        val += J[r * N_total + k] * Y[s * N_total + k];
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
                for (int k = 0; k < N_total; ++k)
                    qdot_new_all[k] += Y[r * N_total + k] * imp;
            }
        }

        // 4. Integrate velocities & positions per robot
        for (size_t r = 0; r < num_robots; ++r)
        {
            robots[r]->apply_lcp_velocities(&qdot_new_all[robot_dof_offsets[r]], dt);
        }

        return contacts.size();
    }

}