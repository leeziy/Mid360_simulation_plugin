//
// Created by lfc on 2021/2/28.
//

#include "livox_laser_simulation/livox_points_plugin.h"
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/PointCloud.h>
#include <ignition/math/Vector3.hh>
#include <gazebo/physics/Model.hh>
#include <gazebo/physics/MultiRayShape.hh>
#include <gazebo/physics/PhysicsEngine.hh>
#include <gazebo/physics/World.hh>
#include <gazebo/sensors/RaySensor.hh>
#include <gazebo/transport/Node.hh>
#include <ignition/math/Vector3.hh>
#include <livox_laser_simulation/CustomMsg.h>
#include <limits>
#include <chrono>
#include <thread>
#include <gazebo/physics/PhysicsIface.hh>
#include <gazebo/physics/ode/ODEPhysics.hh>
#include <gazebo/physics/RayShape.hh>
#include <gazebo/common/Events.hh>
#include "livox_laser_simulation/bounded_queue.h"
#include "livox_laser_simulation/csv_reader.hpp"
#include "livox_laser_simulation/livox_ode_multiray_shape.h"
#include "livox_laser_simulation/livox_point_xyzrtl.h"

namespace gazebo {

GZ_REGISTER_SENSOR_PLUGIN(LivoxPointsPlugin)

struct LivoxPointsPlugin::Pipeline {
    struct Frame {
        uint64_t sequence = 0;
        ros::Time stamp;
        std::vector<std::pair<int, AviaRotateInfo>> pattern;
        std::vector<double> ranges, intensities;
        std::unique_ptr<msgs::LaserScanStamped> visual;
        sensor_msgs::PointCloud legacy;
        pcl::PointCloud<pcl::PointXYZ> xyz;
        pcl::PointCloud<pcl::LivoxPointXyzrtlt> livox;
        livox_laser_simulation::CustomMsg custom;
    };
    using FramePtr = std::shared_ptr<Frame>;
    LivoxPointsPlugin& owner;
    BoundedQueue<FramePtr> input, output, spare;
    std::thread builder, publisher;

    Pipeline(LivoxPointsPlugin& plugin, size_t depth)
        : owner(plugin), input(depth), output(depth), spare(2 * depth + 3) {
        for (size_t i = 0; i < 2 * depth + 3; ++i) spare.Push(std::make_shared<Frame>());
        publisher = std::thread([this]{ PublishLoop(); });
        try { builder = std::thread([this]{ BuildLoop(); }); }
        catch (...) { output.Close(); publisher.join(); throw; }
    }
    ~Pipeline() {
        input.Close();
        spare.Close();
        if (builder.joinable()) builder.join();
        output.Close();
        if (publisher.joinable()) publisher.join();
    }
    void Failed(const std::exception& error) {
        ROS_ERROR_STREAM("LiDAR pipeline stopped: " << error.what());
        owner.stopping = true;
        input.Close(); output.Close(); spare.Close();
    }
    bool Stopping() const {
        return owner.stopping || (owner.callbackGate && owner.callbackGate->shutdown);
    }
    void BuildLoop() {
        try {
            FramePtr frame;
            while (input.Pop(frame)) {
                if (Stopping()) { spare.Push(std::move(frame)); continue; }
                const auto begin = std::chrono::steady_clock::now();
                Build(*frame);
                if (owner.profile) {
                    const auto ms = std::chrono::duration<double, std::milli>(
                        std::chrono::steady_clock::now() - begin).count();
                    ROS_INFO_STREAM_THROTTLE(1.0, "LiDAR construct ms=" << ms);
                }
                if (!output.Push(std::move(frame))) break;
            }
        } catch (const std::exception& error) { Failed(error); }
        output.Close();
    }
    void Build(Frame& frame) {
        std::vector<size_t> selected;
        selected.reserve(frame.pattern.size());
        for (size_t i = 0; i < frame.pattern.size(); ++i) {
            const auto cell = frame.pattern[i].second.scanIndex;
            if (cell < 0) continue;
            selected.push_back(i);
            if (frame.visual) {
                // Last sample in scan order wins, as in the original serial loop.
                frame.visual->mutable_scan()->set_ranges(cell, frame.ranges[i]);
                frame.visual->mutable_scan()->set_intensities(cell, frame.intensities[i]);
            }
        }
        const size_t count = selected.size();
        switch (owner.publishPointCloudType) {
            case SENSOR_MSG_POINT_CLOUD: frame.legacy.points.resize(count); break;
            case SENSOR_MSG_POINT_CLOUD2_POINTXYZ: frame.xyz.resize(count); break;
            case SENSOR_MSG_POINT_CLOUD2_LIVOXPOINTXYZRTLT: frame.livox.resize(count); break;
            case livox_laser_simulation_CUSTOM_MSG: frame.custom.points.resize(count); break;
        }
#pragma omp parallel for num_threads(owner.workerThreads) schedule(static)
        for (int64_t j = 0; j < static_cast<int64_t>(count); ++j) {
            const size_t i = selected[j];
            const auto& info = frame.pattern[i].second;
            const auto point = frame.ranges[i] * info.direction;
            // Derive time from the original sample index, before filtering/downsampling.
            const uint64_t offset = static_cast<uint64_t>(i) * owner.downSample * 5000ULL;
            switch (owner.publishPointCloudType) {
                case SENSOR_MSG_POINT_CLOUD: {
                    auto& p = frame.legacy.points[j];
                    p.x = point.X(); p.y = point.Y(); p.z = point.Z();
                    break;
                }
                case SENSOR_MSG_POINT_CLOUD2_POINTXYZ: {
                    auto& p = frame.xyz[j];
                    p.x = point.X(); p.y = point.Y(); p.z = point.Z();
                    break;
                }
                case SENSOR_MSG_POINT_CLOUD2_LIVOXPOINTXYZRTLT: {
                    auto& p = frame.livox[j];
                    // Initialize padding too: conversion copies sizeof(PointT) bytes.
                    std::memset(&p, 0, sizeof(p));
                    p.x = point.X(); p.y = point.Y(); p.z = point.Z();
                    p.intensity = frame.intensities[i]; p.tag = 0; p.line = info.line;
                    p.timestamp = static_cast<double>(frame.stamp.toNSec() + offset);
                    break;
                }
                case livox_laser_simulation_CUSTOM_MSG: {
                    auto& p = frame.custom.points[j];
                    p.x = point.X(); p.y = point.Y(); p.z = point.Z();
                    p.line = info.line; p.tag = 0x10; p.reflectivity = 100;
                    p.offset_time = offset;
                    break;
                }
            }
        }
    }
    void PublishLoop() {
        try {
            FramePtr frame;
            while (output.Pop(frame)) {
                if (Stopping()) { spare.Push(std::move(frame)); continue; }
                sensor_msgs::PointCloud2 message;
                const auto begin = std::chrono::steady_clock::now();
                if (owner.publishPointCloudType == SENSOR_MSG_POINT_CLOUD2_POINTXYZ)
                    pcl::toROSMsg(frame->xyz, message);
                else if (owner.publishPointCloudType == SENSOR_MSG_POINT_CLOUD2_LIVOXPOINTXYZRTLT)
                    pcl::toROSMsg(frame->livox, message);
                const auto converted = std::chrono::steady_clock::now();
                std_msgs::Header header;
                header.seq = frame->sequence; header.stamp = frame->stamp;
                header.frame_id = owner.frameName;
                if (owner.publishPointCloudType == SENSOR_MSG_POINT_CLOUD) {
                    frame->legacy.header = header;
                    owner.rosPointPub.publish(frame->legacy);
                } else if (owner.publishPointCloudType == livox_laser_simulation_CUSTOM_MSG) {
                    frame->custom.header = header;
                    frame->custom.timebase = frame->stamp.toNSec();
                    frame->custom.point_num = frame->custom.points.size();
                    owner.rosPointPub.publish(frame->custom);
                } else {
                    message.header = header;
                    owner.rosPointPub.publish(message);
                }
                if (frame->visual) owner.scanPub->Publish(*frame->visual);
                if (owner.profile) {
                    const auto ms = [](std::chrono::steady_clock::duration d) {
                        return std::chrono::duration<double, std::milli>(d).count();
                    };
                    ROS_INFO_STREAM_THROTTLE(1.0, "LiDAR convert ms=" << ms(converted - begin)
                        << " publish ms=" << ms(std::chrono::steady_clock::now() - converted));
                }
                spare.Push(std::move(frame));
            }
        } catch (const std::exception& error) { Failed(error); }
    }
};

LivoxPointsPlugin::LivoxPointsPlugin() {}

LivoxPointsPlugin::~LivoxPointsPlugin() {
    stopping = true;
    stopConnection.reset();
    if (pipeline) { pipeline->input.Close(); pipeline->spare.Close(); }
    scanConnection.reset();
    if (callbackGate) {
        std::lock_guard<std::mutex> lock(callbackGate->mutex);
        callbackGate->owner = nullptr;
        pipeline.reset();
    } else pipeline.reset();
}

void convertDataToRotateInfo(const std::vector<std::vector<double>> &datas, std::vector<AviaRotateInfo> &avia_infos) {
    avia_infos.reserve(datas.size());
    double deg_2_rad = M_PI / 180.0;
    for (int i = 0; i < datas.size(); ++i) {
        auto &data = datas[i];
        if (data.size() == 3) {
            avia_infos.emplace_back();
            avia_infos.back().time = data[0];
            avia_infos.back().azimuth = data[1] * deg_2_rad;
            avia_infos.back().zenith = data[2] * deg_2_rad - M_PI_2;
            avia_infos.back().line = i % 4;
            ignition::math::Quaterniond rotation;
            rotation.Euler(ignition::math::Vector3d(
                0.0, avia_infos.back().zenith, avia_infos.back().azimuth));
            avia_infos.back().direction = rotation * ignition::math::Vector3d(1, 0, 0);
        } else {
            ROS_INFO_STREAM("data size is not 3!");
        }
    }
}

void LivoxPointsPlugin::Load(gazebo::sensors::SensorPtr _parent, sdf::ElementPtr sdf) {
    std::vector<std::vector<double>> datas;
    std::string file_name = sdf->Get<std::string>("csv_file_name");

    std::string filePath(__FILE__);
    size_t found = filePath.find_last_of("/\\");
    file_name = std::string(filePath.substr(0, found)) + "/../scan_mode/" + file_name;

    ROS_INFO_STREAM("load csv file name:" << file_name);
    if (!CsvReader::ReadCsvFile(file_name, datas)) {
        ROS_INFO_STREAM("cannot get csv file!" << file_name << "will return !");
        return;
    }
    
    sdfPtr = sdf;
    auto rayElem = sdfPtr->GetElement("ray");
    auto scanElem = rayElem->GetElement("scan");
    auto rangeElem = rayElem->GetElement("range");

    int argc = 0;
    char **argv = nullptr;
    auto curr_scan_topic = sdf->Get<std::string>("ros_topic");
    frameName = sdf->Get<std::string>("frameName");
    ROS_INFO_STREAM("ros topic name:" << curr_scan_topic);
    ROS_INFO_STREAM("ros frame id: "<<frameName);

    raySensor = _parent;
    auto sensor_pose = raySensor->Pose();


    node = transport::NodePtr(new transport::Node());
    node->Init(raySensor->WorldName());
    scanPub = node->Advertise<msgs::LaserScanStamped>(_parent->Topic(), 50);
    aviaInfos.clear();
    convertDataToRotateInfo(datas, aviaInfos);
    ROS_INFO_STREAM("scan info size:" << aviaInfos.size());
    maxPointSize = aviaInfos.size();
    if (maxPointSize == 0) {
        gzthrow("LiDAR scan pattern contains no valid samples");
    }
    workerThreads = sdf->HasElement("worker_threads") ? std::max(1, sdf->Get<int>("worker_threads")) : 4;
    profile = sdf->HasElement("profile") && sdf->Get<bool>("profile");

    world = physics::get_world(_parent->WorldName());
    laserMsg.mutable_scan()->set_frame(_parent->ParentName());
    parentEntity = world->EntityByName(_parent->ParentName());
    auto physics = world->Physics();
    laserCollision = physics->CreateCollision("multiray", _parent->ParentName());
    laserCollision->SetName("ray_sensor_collision");
    laserCollision->SetRelativePose(_parent->Pose());
    laserCollision->SetInitialRelativePose(_parent->Pose());
    rayShape.reset(new gazebo::physics::LivoxOdeMultiRayShape(laserCollision));
    laserCollision->SetShape(rayShape);
    samplesStep = sdfPtr->Get<int>("samples");
    downSample = sdfPtr->Get<int>("downsample");
    if (samplesStep <= 0) {
        gzthrow("LiDAR samples must be positive");
    }
    if (downSample < 1) {
        downSample = 1;
    }
    ROS_INFO_STREAM("sample:" << samplesStep);
    ROS_INFO_STREAM("downsample:" << downSample);

    publishPointCloudType = sdfPtr->Get<int>("publish_pointcloud_type");
    ROS_INFO_STREAM("publish_pointcloud_type: " << publishPointCloudType);
    if (publishPointCloudType > livox_laser_simulation_CUSTOM_MSG)
        gzthrow("Unsupported LiDAR publish_pointcloud_type");
    if (!ros::isInitialized()) ros::init(argc, argv, "livox_simulation", ros::init_options::NoSigintHandler);
    rosNode.reset(new ros::NodeHandle);
    SendRosTf(sensor_pose, raySensor->ParentName(), raySensor->Name());
    switch (publishPointCloudType) {
        case SENSOR_MSG_POINT_CLOUD:
            rosPointPub = rosNode->advertise<sensor_msgs::PointCloud>(curr_scan_topic, 5);
            break;
        case SENSOR_MSG_POINT_CLOUD2_POINTXYZ:
        case SENSOR_MSG_POINT_CLOUD2_LIVOXPOINTXYZRTLT:
            rosPointPub = rosNode->advertise<sensor_msgs::PointCloud2>(curr_scan_topic, 5);
            break;
        case livox_laser_simulation_CUSTOM_MSG:
            rosPointPub = rosNode->advertise<livox_laser_simulation::CustomMsg>(curr_scan_topic, 5);
            break;
        default:
            break;
    }

    visualize = sdfPtr->Get<bool>("visualize");

    rayShape->RayShapes().reserve((samplesStep + downSample - 1) / downSample);
    rayShape->Load(sdfPtr);
    rayShape->Init();
    minDist = rangeElem->Get<double>("min");
    maxDist = rangeElem->Get<double>("max");
    auto offset = laserCollision->RelativePose();
    ignition::math::Vector3d start_point, end_point;
    for (int j = 0; j < samplesStep; j += downSample) {
        int index = j % maxPointSize;
        auto &rotate_info = aviaInfos[index];
        const auto axis = offset.Rot() * rotate_info.direction;
        start_point = offset.Pos();
        end_point = maxDist * axis + offset.Pos();
        rayShape->AddRay(start_point, end_point);
    }
    for (auto& info : aviaInfos) {
        const int v = roundf((info.zenith - VerticalAngleMin().Radian()) / VerticalAngleResolution());
        const int h = roundf((info.azimuth - AngleMin().Radian()) / AngleResolution());
        if (v >= 0 && h >= 0 && v < VerticalRayCount() && h < RayCount())
            info.scanIndex = (VerticalRayCount() - v - 1) * RayCount() + h;
    }
    const size_t depth = sdf->HasElement("queue_depth") ? std::max(1, sdf->Get<int>("queue_depth")) : 2;
    parallelQueries = !sdf->HasElement("parallel_queries") || sdf->Get<bool>("parallel_queries");
    validateQueries = sdf->HasElement("validate_queries") && sdf->Get<bool>("validate_queries");
    if (parallelQueries) queryScene.reset(new physics::OdeQueryScene(workerThreads));
    callbackGate = std::make_shared<CallbackGate>();
    callbackGate->owner = this;
    pipeline.reset(new Pipeline(*this, depth));
    auto sensor = std::dynamic_pointer_cast<sensors::RaySensor>(_parent);
    stopConnection = event::Events::ConnectSigInt([gate=callbackGate]{ gate->shutdown = true; });
    scanConnection = sensor->LaserShape()->ConnectNewLaserScans([gate=callbackGate]{
        std::lock_guard<std::mutex> lock(gate->mutex);
        if (gate->owner) gate->owner->OnNewLaserScans();
    });
    sensor->SetActive(true);

}

void LivoxPointsPlugin::OnNewLaserScans() {
    if (stopping || (callbackGate && callbackGate->shutdown) || !rayShape || !pipeline) return;
    try {
        using Clock = std::chrono::steady_clock;
        const auto begin = Clock::now();
        Pipeline::FramePtr frame;
        if (!pipeline->spare.Pop(frame)) return;
        frame->visual.reset();
        frame->sequence = nextSequence++;
        PrepareScanPattern(frame->pattern);
        const auto prepared = Clock::now();
        auto ode = boost::dynamic_pointer_cast<physics::ODEPhysics>(world->Physics());
        if (!ode) gzthrow("LiDAR requires ODE");
        std::vector<ignition::math::Vector3d> directions(frame->pattern.size());
        for (size_t i=0;i<directions.size();++i) directions[i]=frame->pattern[i].second.direction;
        physics::OdeQueryScene::Snapshot snapshot;
        ignition::math::Pose3d sensorPose;
        std::vector<double> referenceRanges, referenceIntensities;
        bool usePrivate = parallelQueries;
        const auto waiting = Clock::now();
        boost::recursive_mutex::scoped_lock physicsLock(*ode->GetPhysicsUpdateMutex(), boost::defer_lock);
        // Model removal may hold the physics lock while destroying this plugin.
        // Let teardown cancel a pending snapshot instead of waiting in a lock cycle.
        while (!physicsLock.try_lock()) {
            if (stopping || callbackGate->shutdown) { pipeline->spare.Push(std::move(frame)); return; }
            std::this_thread::sleep_for(std::chrono::microseconds(50));
        }
        const auto acquired = Clock::now();
        const auto sampleTime = world->SimTime();
        frame->stamp = ros::Time(sampleTime.sec, sampleTime.nsec);
        sensorPose = parentEntity->WorldPose() * laserCollision->RelativePose();
        if (usePrivate) {
            snapshot = queryScene->Capture(ode->GetSpaceId());
            if (!snapshot.unsupported.empty()) {
                ROS_WARN_STREAM_THROTTLE(5.0, "LiDAR uses serial ODE for this frame: " << snapshot.unsupported);
                usePrivate = false;
            }
        }
        if (!usePrivate || validateQueries) {
            const auto offset = laserCollision->RelativePose();
            for (size_t i=0;i<directions.size();++i)
                rayShape->RayShapes()[i]->SetPoints(offset.Pos(),offset.Pos()+maxDist*(offset.Rot()*directions[i]));
            rayShape->Update();
            referenceRanges.resize(directions.size()); referenceIntensities.resize(directions.size());
            for (size_t i=0;i<directions.size();++i) {
                referenceRanges[i]=rayShape->GetRange(i);
                referenceIntensities[i]=rayShape->GetRetro(i);
            }
        }
        if (visualize && scanPub && scanPub->HasConnections()) {
            frame->visual.reset(new msgs::LaserScanStamped);
            auto* scan = frame->visual->mutable_scan();
            InitializeScan(scan);
            msgs::Set(scan->mutable_world_pose(),sensorPose);
            scan->set_frame(raySensor->ParentName());
            msgs::Set(frame->visual->mutable_time(), sampleTime);
        }
        // Preserve MultiRayShape's actual query extent and range offset. The
        // legacy custom Init leaves these at Gazebo defaults (not plugin maxDist).
        const double queryLength = rayShape->GetMaxRange() - rayShape->GetMinRange();
        const double rangeOffset = rayShape->GetMinRange();
        physicsLock.unlock();
        const auto released = Clock::now();
        if (usePrivate) {
            queryScene->Intersect(snapshot,sensorPose,directions,queryLength,frame->ranges,frame->intensities);
            for (auto& range : frame->ranges) range += rangeOffset;
            if (validateQueries) {
                size_t mismatches=0;
                for (size_t i=0;i<directions.size();++i) {
                    if (!std::isfinite(frame->ranges[i]) || !std::isfinite(referenceRanges[i]) ||
                        std::abs(frame->ranges[i]-referenceRanges[i])>1e-5 ||
                        !std::isfinite(frame->intensities[i]) || !std::isfinite(referenceIntensities[i]) ||
                        std::abs(frame->intensities[i]-referenceIntensities[i])>1e-6) {
                        if (mismatches++ == 0) ROS_ERROR_STREAM("LiDAR ODE mismatch at " << i
                            << " private=" << frame->ranges[i] << "/" << frame->intensities[i]
                            << " original=" << referenceRanges[i] << "/" << referenceIntensities[i]);
                    }
                }
                if (mismatches) {
                    ROS_ERROR_STREAM("LiDAR query validation failed: " << mismatches << " rays");
                    stopping=true;
                    pipeline->spare.Push(std::move(frame));
                    return;
                }
                ROS_INFO_STREAM_THROTTLE(1.0,"LiDAR ODE validation passed for " << directions.size() << " rays");
            }
        } else {
            frame->ranges=std::move(referenceRanges); frame->intensities=std::move(referenceIntensities);
        }
        for (auto& range : frame->ranges)
            if (range>=maxDist || range<=minDist || range<=1e-5) range=0;
        const auto intersected = Clock::now();
        pipeline->input.Push(std::move(frame));
        if (profile) {
            const auto ms = [](Clock::duration value) {
                return std::chrono::duration<double, std::milli>(value).count();
            };
            ROS_INFO_STREAM_THROTTLE(1.0, "LiDAR wall ms: prepare=" << ms(prepared - begin)
                << " lock_wait=" << ms(acquired - waiting)
                << " lock_hold=" << ms(released - acquired)
                << " private_query=" << ms(intersected - released)
                << " queue=" << ms(Clock::now() - intersected));
        }
    } catch (const std::exception& error) {
        ROS_ERROR_STREAM("LiDAR compute stopped: " << error.what());
        stopping = true;
        pipeline->input.Close(); pipeline->spare.Close();
    }

}

void LivoxPointsPlugin::PrepareScanPattern(std::vector<std::pair<int, AviaRotateInfo>> &points_pair) {
    const int64_t count = (samplesStep + downSample - 1) / downSample;
    points_pair.resize(count);
#pragma omp parallel for num_threads(workerThreads) schedule(static)
    for (int64_t i = 0; i < count; ++i) {
        const auto index = (currStartIndex + i * downSample) % maxPointSize;
        points_pair[i] = std::make_pair(static_cast<int>(i), aviaInfos[index]);
    }
    currStartIndex = (currStartIndex + samplesStep) % maxPointSize;
}

void LivoxPointsPlugin::InitializeScan(msgs::LaserScan *&scan) {
    // Store the latest laser scans into laserMsg
    msgs::Set(scan->mutable_world_pose(), raySensor->Pose() + parentEntity->WorldPose());
    scan->set_angle_min(AngleMin().Radian());
    scan->set_angle_max(AngleMax().Radian());
    scan->set_angle_step(AngleResolution());
    scan->set_count(RangeCount());

    scan->set_vertical_angle_min(VerticalAngleMin().Radian());
    scan->set_vertical_angle_max(VerticalAngleMax().Radian());
    scan->set_vertical_angle_step(VerticalAngleResolution());
    scan->set_vertical_count(VerticalRangeCount());

    scan->set_range_min(RangeMin());
    scan->set_range_max(RangeMax());

    scan->clear_ranges();
    scan->clear_intensities();

    unsigned int rangeCount = RangeCount();
    unsigned int verticalRangeCount = VerticalRangeCount();

    for (unsigned int j = 0; j < verticalRangeCount; ++j) {
        for (unsigned int i = 0; i < rangeCount; ++i) {
            scan->add_ranges(0);
            scan->add_intensities(0);
        }
    }
}

ignition::math::Angle LivoxPointsPlugin::AngleMin() const {
    if (rayShape)
        return rayShape->MinAngle();
    else
        return -1;
}

ignition::math::Angle LivoxPointsPlugin::AngleMax() const {
    if (rayShape) {
        return ignition::math::Angle(rayShape->MaxAngle().Radian());
    } else
        return -1;
}

double LivoxPointsPlugin::GetRangeMin() const { return RangeMin(); }

double LivoxPointsPlugin::RangeMin() const {
    if (rayShape)
        return rayShape->GetMinRange();
    else
        return -1;
}

double LivoxPointsPlugin::GetRangeMax() const { return RangeMax(); }

double LivoxPointsPlugin::RangeMax() const {
    if (rayShape)
        return rayShape->GetMaxRange();
    else
        return -1;
}

double LivoxPointsPlugin::GetAngleResolution() const { return AngleResolution(); }

double LivoxPointsPlugin::AngleResolution() const { return (AngleMax() - AngleMin()).Radian() / (RangeCount() - 1); }

double LivoxPointsPlugin::GetRangeResolution() const { return RangeResolution(); }

double LivoxPointsPlugin::RangeResolution() const {
    if (rayShape)
        return rayShape->GetResRange();
    else
        return -1;
}

int LivoxPointsPlugin::GetRayCount() const { return RayCount(); }

int LivoxPointsPlugin::RayCount() const {
    if (rayShape)
        return rayShape->GetSampleCount();
    else
        return -1;
}

int LivoxPointsPlugin::GetRangeCount() const { return RangeCount(); }

int LivoxPointsPlugin::RangeCount() const {
    if (rayShape)
        return rayShape->GetSampleCount() * rayShape->GetScanResolution();
    else
        return -1;
}

int LivoxPointsPlugin::GetVerticalRayCount() const { return VerticalRayCount(); }

int LivoxPointsPlugin::VerticalRayCount() const {
    if (rayShape)
        return rayShape->GetVerticalSampleCount();
    else
        return -1;
}

int LivoxPointsPlugin::GetVerticalRangeCount() const { return VerticalRangeCount(); }

int LivoxPointsPlugin::VerticalRangeCount() const {
    if (rayShape)
        return rayShape->GetVerticalSampleCount() * rayShape->GetVerticalScanResolution();
    else
        return -1;
}

ignition::math::Angle LivoxPointsPlugin::VerticalAngleMin() const {
    if (rayShape) {
        return ignition::math::Angle(rayShape->VerticalMinAngle().Radian());
    } else
        return -1;
}

ignition::math::Angle LivoxPointsPlugin::VerticalAngleMax() const {
    if (rayShape) {
        return ignition::math::Angle(rayShape->VerticalMaxAngle().Radian());
    } else
        return -1;
}

double LivoxPointsPlugin::GetVerticalAngleResolution() const { return VerticalAngleResolution(); }

double LivoxPointsPlugin::VerticalAngleResolution() const {
    return (VerticalAngleMax() - VerticalAngleMin()).Radian() / (VerticalRangeCount() - 1);
}
void LivoxPointsPlugin::SendRosTf(const ignition::math::Pose3d &pose, const std::string &father_frame,
                                  const std::string &child_frame) {
    if (!tfBroadcaster) {
        tfBroadcaster.reset(new tf::TransformBroadcaster);
    }
    tf::Transform tf;
    auto rot = pose.Rot();
    auto pos = pose.Pos();
    tf.setRotation(tf::Quaternion(rot.X(), rot.Y(), rot.Z(), rot.W()));
    tf.setOrigin(tf::Vector3(pos.X(), pos.Y(), pos.Z()));
    tfBroadcaster->sendTransform(
        tf::StampedTransform(tf, ros::Time::now(), raySensor->ParentName(), raySensor->Name()));
}

}  // namespace gazebo
