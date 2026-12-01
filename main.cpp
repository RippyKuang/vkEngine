#include <visualize.h>
#include <iostream>
#include <world.h>
#include <unistd.h>
#include <robot.h>
#include <engine.hpp>

//               Z    X
//               |   /
//               |  /
//       Y       | /
//       ---------/

using namespace Engine;

int main(int argc, char *argv[])
{

  const int ww = 1280;
  const int hh = 1024;
  EngineApplication app;

  // Static floor slab at z = -0.25 (top surface at z = -0.25), extended along +Y for rolling/sliding bodies
  Cube floor(Vector3d{2.0, 4.0, 0.04}, Vector3d{0, 0, 0}, Vector3d{0.0, 0.5, -0.27});
  floor.set_color(Vector3f{0.35f, 0.38f, 0.42f});

  // Fixed 2-DOF manipulator standing on the floor, swinging in the x = +0.10 plane via shoulder bracket
  Cube base_link(Vector3d{0.05, 0.05, 0.41}, Vector3d{0, 0, 0}, Vector3d{0, 0, -0.045});
  Cube shoulder(Vector3d{0.10, 0.04, 0.04}, Vector3d{0, 0, 0}, Vector3d{0.05, 0, 0.115});
  base_link.attach(shoulder);
  Cube link0(Vector3d{0.05, 0.18, 0.05}, Vector3d{0, 0, 0}, Vector3d{0, -0.065, 0}, 0.8);
  Cube link1(Vector3d{0.05, 0.16, 0.05}, Vector3d{0, 0, 0}, Vector3d{0, -0.06, 0}, 0.8);
  Sphere tip_sphere(0.04, Vector3d{0, 0, 0}, Vector3d{0, -0.15, 0}, 0.6);
  tip_sphere.set_color(Vector3f{0.95f, 0.45f, 0.2f});
  link1.attach(tip_sphere);

  // Floating rigid bodies resting on the floor in the x = +0.10 swing plane
  Sphere blue_sphere(0.05, Vector3d{0, 0, 0}, Vector3d{0, 0, 0}, 0.25);
  blue_sphere.set_color(Vector3f{0.3f, 0.55f, 0.95f});
  Cube cyan_box(Vector3d{0.07, 0.07, 0.07}, Vector3d{0, 0, 0}, Vector3d{0, 0, 0}, 0.25);
  cyan_box.set_color(Vector3f{0.35f, 0.8f, 0.85f});

  base_link.set_name("base_link");
  link0.set_name("link0");
  link1.set_name("link1");
  blue_sphere.set_name("blue_sphere");
  cyan_box.set_name("cyan_box");

  Camera camera(Vector3d{-0.6, -0.3, 0.2}, _R{300, 0, ww / 2, 0, 300, hh / 2, 0, 0, 1});
  World w(camera, ww, hh);
  ContactParams cp;
  cp.restitution = 0.55;
  cp.friction = 0.35;
  w.set_contact_params(cp);

  w.emplace(floor);
  Part j0(base_link, link0, Vector3d{0.10, 0, 0.115}, new Revolute(AXIS_X));
  Part j1(link0, link1, Vector3d{0, -0.15, 0}, new Revolute(AXIS_X));
  Robot *robot = w.parse_robot({j0, j1});
  w.add_floating_body(blue_sphere, Vector3d{0.10, -0.06, -0.20}, Vector3d{0, 0, 0}, 0.5, 1.2);
  w.add_floating_body(cyan_box, Vector3d{0.10, 0.10, -0.215}, Vector3d{0, 0, 0}, 0.5, 1.2);

  app.loadWorld(w.getAllLinks());
  //  frame.show(w.get_camera_handle());
  robot->summary();
  robot->set_tau({1.2, 0.1});

  while (!app.shouldClose())
  {
    std::vector<Engine::Matrix<float, 4, 4>> pose;
    w.getAllPoses(pose);
    app.update(pose);
    app.renderFrame();
  }
  return 0;
}