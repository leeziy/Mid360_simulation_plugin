#include "livox_laser_simulation/ode_query_scene.h"
#include <gazebo/physics/ode/ODECollision.hh>
#include <gazebo/physics/PhysicsTypes.hh>
#include <gazebo/physics/Shape.hh>
#include <gazebo/ode/odeinit.h>
#include <omp.h>
#include <unordered_map>
#include <unordered_set>
#include <stdexcept>
#include <exception>
#include <cmath>

namespace gazebo { namespace physics {
namespace {
ignition::math::Pose3d Pose(dGeomID geom) {
    const auto* p = dGeomGetPosition(geom);
    dQuaternion q; dGeomGetQuaternion(geom, q);
    return {{p[0], p[1], p[2]}, {q[0], q[1], q[2], q[3]}};
}
struct Proxy {
    dGeomID geom = nullptr;
    dTriMeshDataID data = nullptr;
    std::shared_ptr<const OdeQueryScene::Mesh> mesh;
    int type = -1;
    std::vector<dReal> parameters;
    ~Proxy() { if (geom) dGeomDestroy(geom); if (data) dGeomTriMeshDataDestroy(data); }
};
struct Worker {
    dSpaceID space = nullptr;
    dGeomID ray = nullptr;
    std::unordered_map<uintptr_t, std::unique_ptr<Proxy>> proxies;
    ~Worker() { proxies.clear(); if (ray) dGeomDestroy(ray); if (space) dSpaceDestroy(space); }
    void Init() {
        if (!dAllocateODEDataForThread(dAllocateMaskAll)) throw std::runtime_error("ODE thread allocation failed");
        if (!space) {
            space = dHashSpaceCreate(nullptr);
            dSpaceSetCleanup(space, 0);
            ray = dCreateRay(nullptr, 1);
            dGeomSetCategoryBits(ray, GZ_SENSOR_COLLIDE);
            dGeomSetCollideBits(ray, ~GZ_SENSOR_COLLIDE);
            dGeomRaySetParams(ray, 0, 0);
            dGeomRaySetClosestHit(ray, 1);
        }
    }
    void Sync(const OdeQueryScene::Snapshot& snapshot) {
        std::unordered_set<uintptr_t> live;
        for (const auto& item : snapshot.geometry) {
            live.insert(item.id);
            auto& ptr = proxies[item.id];
            if (ptr && (ptr->type != item.type || ptr->parameters != item.parameters || ptr->mesh != item.mesh)) ptr.reset();
            if (!ptr) {
                ptr.reset(new Proxy);
                ptr->type = item.type; ptr->parameters = item.parameters; ptr->mesh = item.mesh;
                const auto& p = item.parameters;
                switch (item.type) {
                    case dBoxClass: ptr->geom = dCreateBox(space, p[0],p[1],p[2]); break;
                    case dSphereClass: ptr->geom = dCreateSphere(space, p[0]); break;
                    case dCylinderClass: ptr->geom = dCreateCylinder(space, p[0],p[1]); break;
                    case dCapsuleClass: ptr->geom = dCreateCapsule(space, p[0],p[1]); break;
                    case dPlaneClass: ptr->geom = dCreatePlane(space,p[0],p[1],p[2],p[3]); break;
                    case dTriMeshClass:
                        ptr->data = dGeomTriMeshDataCreate();
                        dGeomTriMeshDataBuildDouble(ptr->data, item.mesh->vertices.data(), 3*sizeof(dReal),
                            item.mesh->vertices.size()/3, item.mesh->indices.data(), item.mesh->indices.size(), 3*sizeof(dTriIndex));
                        ptr->geom = dCreateTriMesh(space, ptr->data, nullptr, nullptr, nullptr);
                        break;
                    default: throw std::runtime_error("Unsupported private ODE proxy");
                }
            }
            if (item.type != dPlaneClass) {
                const auto& p = item.pose.Pos(); const auto& q = item.pose.Rot();
                dQuaternion rotation = {q.W(),q.X(),q.Y(),q.Z()};
                dGeomSetPosition(ptr->geom,p.X(),p.Y(),p.Z()); dGeomSetQuaternion(ptr->geom,rotation);
            }
            dGeomSetCategoryBits(ptr->geom,item.category); dGeomSetCollideBits(ptr->geom,item.collide);
            dGeomSetData(ptr->geom,const_cast<OdeQueryScene::Geometry*>(&item));
        }
        for (auto it = proxies.begin(); it != proxies.end(); ) {
            if (!live.count(it->first)) it = proxies.erase(it); else ++it;
        }
    }
    struct Hit { double range, retro = 0; };
    static void Near(void* data, dGeomID a, dGeomID b) {
        if (dGeomIsSpace(a) || dGeomIsSpace(b)) { dSpaceCollide2(a,b,data,&Near); return; }
        if (!((dGeomGetCategoryBits(a)&dGeomGetCollideBits(b)) || (dGeomGetCategoryBits(b)&dGeomGetCollideBits(a)))) return;
        auto* hit = static_cast<Hit*>(data);
        dContactGeom contact;
        if (dCollide(a,b,1,&contact,sizeof(contact)) && contact.depth < hit->range) {
            hit->range = contact.depth;
            const auto geom = dGeomGetClass(a)==dRayClass ? b : a;
            hit->retro = static_cast<const OdeQueryScene::Geometry*>(dGeomGetData(geom))->retro;
        }
    }
};
}
struct OdeQueryScene::Impl {
    struct CachedMesh { dTriMeshDataID data; int count; ignition::math::Vector3d scale; std::shared_ptr<const Mesh> mesh; };
    int threads;
    std::vector<std::unique_ptr<Worker>> workers;
    std::unordered_map<uintptr_t,CachedMesh> meshes;
    std::unordered_set<uintptr_t> liveMeshes;
    explicit Impl(int count) : threads(count) {
        if (count < 1) throw std::invalid_argument("ODE worker count must be positive");
        for (int i=0;i<count;++i) workers.emplace_back(new Worker);
    }
    void CaptureGeom(dGeomID geom, Snapshot& snapshot, const ignition::math::Pose3d& transform = {}) {
        if (!geom || !dGeomIsEnabled(geom)) return;
        if (dGeomIsSpace(geom)) {
            const auto space = reinterpret_cast<dSpaceID>(geom);
            for (int i=0; i<dSpaceGetNumGeoms(space); ++i) CaptureGeom(dSpaceGetGeom(space,i), snapshot, transform);
            return;
        }
        const int type = dGeomGetClass(geom);
        if (type == dRayClass) return;
        if (type == dGeomTransformClass) {
            auto inner = dGeomTransformGetGeom(geom);
            if (inner) CaptureGeom(inner,snapshot,transform * Pose(geom));
            return;
        }
        Geometry item;
        item.id = reinterpret_cast<uintptr_t>(geom); item.type = type;
        item.category = dGeomGetCategoryBits(geom); item.collide = dGeomGetCollideBits(geom);
        if (!((item.category & ~GZ_SENSOR_COLLIDE) || (item.collide & GZ_SENSOR_COLLIDE))) return;
        auto* collision = static_cast<ODECollision*>(dGeomGetData(geom));
        if (!collision) { snapshot.unsupported = "geometry without Gazebo collision metadata"; return; }
        item.id = collision->GetId();
        item.retro = collision->GetLaserRetro();
        if (type != dPlaneClass) item.pose = transform * Pose(geom);
        dVector4 p;
        switch (type) {
            case dBoxClass: dGeomBoxGetLengths(geom,p); item.parameters = {p[0],p[1],p[2]}; break;
            case dSphereClass: item.parameters = {dGeomSphereGetRadius(geom)}; break;
            case dCylinderClass: dGeomCylinderGetParams(geom,&p[0],&p[1]); item.parameters = {p[0],p[1]}; break;
            case dCapsuleClass: dGeomCapsuleGetParams(geom,&p[0],&p[1]); item.parameters = {p[0],p[1]}; break;
            case dPlaneClass: dGeomPlaneGetParams(geom,p); item.parameters = {p[0],p[1],p[2],p[3]}; break;
            case dTriMeshClass: {
                if (dGeomTriMeshGetCallback(geom) || dGeomTriMeshGetArrayCallback(geom) || dGeomTriMeshGetRayCallback(geom)) {
                    snapshot.unsupported = "mesh with custom collision callbacks";
                    return;
                }
                liveMeshes.insert(item.id);
                const auto scale = collision->GetShape()->Scale();
                const auto data = dGeomTriMeshGetData(geom);
                const int count = dGeomTriMeshGetTriangleCount(geom);
                auto found = meshes.find(item.id);
                if (found == meshes.end() || found->second.data != data || found->second.count != count || found->second.scale != scale) {
                    auto mesh = std::make_shared<Mesh>();
                    mesh->vertices.reserve(count*9); mesh->indices.reserve(count*3);
                    const auto inverse = Pose(geom).Inverse();
                    for (int i=0;i<count;++i) {
                        dVector3 a,b,c; dGeomTriMeshGetTriangle(geom,i,&a,&b,&c);
                        for (auto v : {a,b,c}) {
                            auto local = inverse.Rot() * ignition::math::Vector3d(v[0],v[1],v[2]) + inverse.Pos();
                            mesh->indices.push_back(mesh->indices.size());
                            mesh->vertices.insert(mesh->vertices.end(),{local.X(),local.Y(),local.Z()});
                        }
                    }
                    meshes[item.id] = {data,count,scale,mesh};
                }
                item.mesh = meshes.at(item.id).mesh;
                break;
            }
            default: snapshot.unsupported = "ODE geometry class " + std::to_string(type); return;
        }
        snapshot.geometry.push_back(std::move(item));
    }
};
OdeQueryScene::OdeQueryScene(int threads) : impl(new Impl(threads)) {
    if (!dCheckConfiguration("ODE_EXT_mt_collisions")) throw std::runtime_error("ODE must support thread-local collision data");
}
OdeQueryScene::~OdeQueryScene() = default;
OdeQueryScene::Snapshot OdeQueryScene::Capture(dSpaceID space) {
    Snapshot result;
    impl->liveMeshes.clear();
    impl->CaptureGeom(reinterpret_cast<dGeomID>(space),result);
    for (auto it=impl->meshes.begin();it!=impl->meshes.end();) {
        if (!impl->liveMeshes.count(it->first)) it=impl->meshes.erase(it); else ++it;
    }
    return result;
}
void OdeQueryScene::Intersect(const Snapshot& scene, const ignition::math::Pose3d& sensor,
    const std::vector<ignition::math::Vector3d>& directions, double maximum,
    std::vector<double>& ranges, std::vector<double>& intensities) {
    if (!scene.unsupported.empty()) throw std::runtime_error(scene.unsupported);
    ranges.resize(directions.size()); intensities.resize(directions.size());
    std::exception_ptr failure;
#pragma omp parallel num_threads(impl->threads)
    {
        auto& worker = *impl->workers[omp_get_thread_num()];
        bool ready = true;
        try { worker.Init(); worker.Sync(scene); }
        catch (...) {
            ready = false;
#pragma omp critical(livox_query_failure)
            { if (!failure) failure = std::current_exception(); }
        }
#pragma omp for schedule(static)
        for (int64_t i=0;i<static_cast<int64_t>(directions.size());++i) {
            if (!ready) continue;
            const auto axis = sensor.Rot() * directions[i];
            const auto& p = sensor.Pos();
            dGeomRaySet(worker.ray,p.X(),p.Y(),p.Z(),axis.X(),axis.Y(),axis.Z());
            dGeomRaySetLength(worker.ray,maximum);
            Worker::Hit hit{maximum,0};
            dSpaceCollide2(worker.ray,reinterpret_cast<dGeomID>(worker.space),&hit,&Worker::Near);
            ranges[i]=hit.range; intensities[i]=hit.retro;
        }
    }
    if (failure) std::rethrow_exception(failure);
}
}}
