#ifndef LIVOX_ODE_QUERY_SCENE_H
#define LIVOX_ODE_QUERY_SCENE_H
#include <gazebo/ode/collision.h>
#include <gazebo/ode/collision_trimesh.h>
#include <cstdint>
#include <ignition/math/Pose3.hh>
#include <memory>
#include <vector>
#include <string>
namespace gazebo { namespace physics {
// All accesses to source geoms are confined to Capture, under the caller's physics lock.
// Intersect uses only copied state and persistent thread-private ODE objects.
class OdeQueryScene {
 public:
    struct Mesh { std::vector<dReal> vertices; std::vector<dTriIndex> indices; };
    struct Geometry {
        uintptr_t id = 0;
        int type = -1;
        ignition::math::Pose3d pose;
        std::vector<dReal> parameters;
        std::shared_ptr<const Mesh> mesh;
        double retro = 0;
        unsigned long category = 0, collide = 0;
    };
    struct Snapshot { std::vector<Geometry> geometry; std::string unsupported; };
    explicit OdeQueryScene(int threads);
    ~OdeQueryScene();
    Snapshot Capture(dSpaceID space);
    void Intersect(const Snapshot& scene, const ignition::math::Pose3d& sensor,
        const std::vector<ignition::math::Vector3d>& directions, double maximum,
        std::vector<double>& ranges, std::vector<double>& intensities);
 private:
    struct Impl;
    std::unique_ptr<Impl> impl;
};
}}
#endif
