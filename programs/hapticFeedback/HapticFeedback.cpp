#include "HapticFeedback.hpp"

#include <yarp/conf/version.h>

#include <yarp/os/LogStream.h>
#include <yarp/os/Property.h>

#include <yarp/dev/Drivers.h>

#include "KdlVectorConverter.hpp"
#include "FakeSensor.hpp"
#include "LogComponent.hpp"

using namespace roboticslab;

constexpr auto DEFAULT_PERIOD = 0.01;
constexpr auto DEFAULT_SCALING = 1.0;
constexpr auto DEFAULT_THRESHOLD_LOW = 0.01;
constexpr auto DEFAULT_THRESHOLD_HIGH = 0.1;

bool HapticFeedback::configure(yarp::os::ResourceFinder & rf)
{
    yCDebug(HF) << "Config:" << rf.toString();

    period = rf.check("period", yarp::os::Value(DEFAULT_PERIOD), "module period in seconds").asFloat64();

    if (period <= 0.0)
    {
        yCError(HF) << "Invalid period specified:" << period;
        return false;
    }

    scaling = rf.check("scaling", yarp::os::Value(DEFAULT_SCALING), "scaling factor for sensor measurements").asFloat64();

    if (scaling <= 0.0)
    {
        yCError(HF) << "Invalid scaling factor specified:" << scaling;
        return false;
    }

    thresholdLow = rf.check("thresholdLow", yarp::os::Value(DEFAULT_THRESHOLD_LOW), "low threshold for sensor measurements").asFloat64();

    if (thresholdLow < 0.0)
    {
        yCError(HF) << "Invalid threshold specified:" << thresholdLow;
        return false;
    }

    thresholdHigh = rf.check("thresholdHigh", yarp::os::Value(DEFAULT_THRESHOLD_HIGH), "high threshold for sensor measurements").asFloat64();

    if (thresholdHigh < 0.0)
    {
        yCError(HF) << "Invalid threshold specified:" << thresholdHigh;
        return false;
    }

    if (thresholdLow > thresholdHigh)
    {
        yCError(HF) << "Invalid thresholds: thresholdLow" << thresholdLow << "is greater than thresholdHigh" << thresholdHigh;
        return false;
    }

    if (const auto & v = rf.find("deviceFrameRPY"); !v.isNull())
    {
        if (const auto * deviceFrameRPY = v.asList(); !deviceFrameRPY->isNull() && deviceFrameRPY->size() == 3)
        {
            auto roll = deviceFrameRPY->get(0).asFloat64() * KDL::deg2rad;
            auto pitch = deviceFrameRPY->get(1).asFloat64() * KDL::deg2rad;
            auto yaw = deviceFrameRPY->get(2).asFloat64() * KDL::deg2rad;

            yCInfo(HF) << "deviceFrameRPY [rad]:" << roll << pitch << yaw;

            KDL::Frame H_sensor_device = KDL::Frame(KDL::Rotation::RPY(roll, pitch, yaw));
            H_device_sensor = H_sensor_device.Inverse();
        }
        else
        {
            yCError(HF) << "Invalid deviceFrameRPY specified:" << v.toString();
            return false;
        }
    }

    if (rf.check("SENSOR"))
    {
        yarp::dev::Drivers::factory().add(new yarp::dev::DriverCreatorOf<FakeSensor>("FakeSensor", "", "FakeSensor"));

        yarp::os::Property options;
        options.fromString(rf.findGroup("SENSOR").toString());

        if (!sensorClientDevice.open(options) || !sensorClientDevice.view(iSensor))
        {
            yCError(HF) << "Failed to open and view sensor client device";
            return false;
        }

#if YARP_VERSION_COMPARE(>=, 4, 1, 0) || defined(YARP_NEXT)
        std::size_t numSensors;

        if (!iSensor->getNrOfSixAxisForceTorqueSensors(numSensors))
        {
            yCError(HF) << "Failed to get number of sensors";
            return false;
        }
#else
        auto numSensors = iSensor->getNrOfSixAxisForceTorqueSensors();
#endif

        if (numSensors != 1)
        {
            yCError(HF) << "Expected exactly one sensor, but found" << numSensors;
            return false;
        }
    }
    else
    {
        yCError(HF) << "SENSOR group not specified in the configuration";
        return false;
    }

    if (rf.check("CARTESIAN"))
    {
        yarp::os::Property options;
        options.fromString(rf.findGroup("CARTESIAN").toString());

        if (!cartesianClientDevice.open(options) || !cartesianClientDevice.view(iCartesianControl))
        {
            yCError(HF) << "Failed to open and view cartesian client device";
            return false;
        }

        ICartesianControl::config_map_t params;

        if (!iCartesianControl->getParameters(params))
        {
            yCError(HF) << "Unable to retrieve configuration parameters";
            return false;
        }

        if (params.find(ICartesianControl::Config::STREAMING_CMD) != params.end())
        {
            if (auto value = static_cast<yarp::conf::vocab32_t>(ICartesianControl::Streaming::POSE);
                std::get<yarp::conf::vocab32_t>(params.at(ICartesianControl::Config::STREAMING_CMD)) != value &&
                !iCartesianControl->setParameter(ICartesianControl::Config::STREAMING_CMD, value))
            {
                yCError(HF) << "Unable to preset streaming command";
                return false;
            }
        }

        if (params.find(ICartesianControl::Config::FRAME) != params.end())
        {
            if (auto value = static_cast<yarp::conf::vocab32_t>(ICartesianSolver::Frame::BASE);
                std::get<yarp::conf::vocab32_t>(params.at(ICartesianControl::Config::FRAME)) != value &&
                !iCartesianControl->setParameter(ICartesianControl::Config::FRAME, value))
            {
                yCError(HF) << "Unable to set inertial reference frame";
                return false;
            }
        }
    }
    else
    {
        yCError(HF) << "CARTESIAN group not specified in the configuration";
        return false;
    }

    return true;
}

bool HapticFeedback::updateModule()
{
    yarp::sig::Vector sensorMeasure;

    if (double ts; !iSensor->getSixAxisForceTorqueSensorMeasure(0, sensorMeasure, ts))
    {
        yCError(HF) << "Failed to get sensor measure";
        return false;
    }

    std::vector<double> reaction(sensorMeasure.size());

    for (auto i = 0; i < sensorMeasure.size(); i++)
    {
        reaction[i] = sensorMeasure[i] * scaling;
    }

    yCDebug(HF) << "Reaction:" << reaction;

    KDL::Frame H_sensor = KdlVectorConverter::vectorToFrame(reaction);
    KDL::Frame H_tcp = H_device_sensor * H_sensor;

    double norm = H_tcp.p.Norm();

    if (controlling || norm > thresholdHigh)
    {
        ICartesianControl::ControllerState state;

        if (!iCartesianControl->getState(state))
        {
            yCError(HF) << "Failed to get controller state";
            return false;
        }

        KDL::Frame H_device = KdlVectorConverter::vectorToFrame(state.x);
        KDL::Frame H_device_tcp = H_device * H_tcp;

        auto pose = KdlVectorConverter::frameToVector(H_device_tcp);

        yCDebug(HF) << "Norm above threshold, updating pose";
        iCartesianControl->pose(pose);
        controlling = true;
    }
    else if (controlling && norm < thresholdLow)
    {
        yCDebug(HF) << "Norm below low threshold, stopping control";
        iCartesianControl->stopControl();
        controlling = false;
    }

    return true;
}

bool HapticFeedback::interruptModule()
{
    if (iCartesianControl)
    {
        controlling = false;
        return iCartesianControl->stopControl();
    }

    return true;
}

bool HapticFeedback::close()
{
    bool ret = true;

    if (cartesianClientDevice.isValid())
    {
        ret &= cartesianClientDevice.close();
        iCartesianControl = nullptr;
    }

    if (sensorClientDevice.isValid())
    {
        ret &= sensorClientDevice.close();
        iSensor = nullptr;
    }

    return ret;
}

double HapticFeedback::getPeriod()
{
    return period;
}
