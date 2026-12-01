#pragma once
#include <atomic>
#include <camera.h>
#include <chrono>
#include <vector>
#include <robot.h>
#include <unordered_map>
#include <functional>
#include <thread>
#include <type_traits>
#include <raster.h>

using std::placeholders::_1;
using std::placeholders::_2;
using std::placeholders::_3;

namespace Engine
{
    struct WorldContact
    {
        int robot_a = -1; // -1 means static world / obstacle / fixed pedestal
        int body_a = -1;
        int robot_b = -1; // >= 0
        int body_b = -1;  // >= 1
        Vector3d point;
        Vector3d normal; // unit vector pointing FROM A TO B
        double depth = 0.0;
    };

    class World
    {

    private:
        std::mutex m;
        mutable std::mutex sim_mutex;
        std::map<int, _T> pose;
        std::map<int, Link *> links;
        int num_joints = 0;
        Timer timer;
        Camera cam;
        std::vector<Vector4d> getCoord(int id, int base = -1);
        void emplace(Link &, int);
        std::vector<Robot *> robots;
        std::vector<Link *> objs;
        Rasterizer raster;

        ContactParams contact_params;
        double world_gravity = 9.81;
        bool auto_start_sim = true;
        std::atomic<bool> sim_running{false};
        std::thread sim_thread;

        void sim_loop();

    public:
        World(Camera &_cam, const int w, const int h, bool auto_start = true)
            : cam(_cam), raster(w, h), auto_start_sim(auto_start)
        {
            pose.insert(std::pair<int, _T>(-1, EYE(4)));
            pose.insert(std::pair<int, _T>(-2, _cam.init_pose));
        }

        ~World()
        {
            stop_simulation();
            for (Robot *rp : robots)
            {
                delete rp;
            }
            robots.clear();
        }

        std::function<void(_T)> get_camera_handle()
        {
            return [this](_T t)
            {
                std::lock_guard<std::mutex> lock(m);
                this->pose[-2] = t * this->pose[-2];
            };
        }
        void emplace(Link &);
        Robot *parse_robot(std::initializer_list<Part>);
        Robot *add_floating_body(Link &body,
                                 Vector3d init_pos = Vector3d{0.0, 0.0, 0.0},
                                 Vector3d init_rpy = Vector3d{0.0, 0.0, 0.0},
                                 double linear_drag = 0.5,
                                 double angular_drag = 1.2);
        Robot *parse_floating_robot(Link &root_link,
                                    std::initializer_list<Part> jo,
                                    Vector3d init_pos = Vector3d{0.0, 0.0, 0.0},
                                    Vector3d init_rpy = Vector3d{0.0, 0.0, 0.0},
                                    double linear_drag = 0.5,
                                    double angular_drag = 1.2);

        void start_simulation();
        void stop_simulation();
        void set_contact_params(const ContactParams &params);
        ContactParams get_contact_params() const;
        void set_gravity(double g);
        size_t step_lcp(double dt);

        void project_frame(std::vector<Point2i> &, std::vector<_T> &);
        const std::vector<Link *> getAllLinks() const;
        void getAllPoses(std::vector<Matrix<float, 4, 4>> &poses) const;
        std::future<std::vector<pixel>> project();
    };

}