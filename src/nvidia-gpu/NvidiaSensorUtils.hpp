/*
 * SPDX-FileCopyrightText: Copyright OpenBMC Authors
 * SPDX-License-Identifier: Apache-2.0
 */

#pragma once

#include "NvidiaGpuMctpVdm.hpp"
#include "Thresholds.hpp"
#include "Utils.hpp"
#include "sensor.hpp"

#include <phosphor-logging/lg2.hpp>
#include <sdbusplus/asio/object_server.hpp>

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <string_view>

namespace nvidia_sensor_utils
{

inline std::optional<std::string> deviceTypeToPhysicalContext(
    gpu::DeviceIdentification deviceType)
{
    switch (deviceType)
    {
        case gpu::DeviceIdentification::DEVICE_GPU:
            return "xyz.openbmc_project.Common.PhysicalContext."
                   "PhysicalContextType.Accelerator";

        case gpu::DeviceIdentification::DEVICE_SMA:
        case gpu::DeviceIdentification::DEVICE_PCIE:
        default:
            // TODO: Define appropriate PhysicalContext for SMA and PCIe devices
            // if needed in the future
            return std::nullopt;
    }
}

// Creates the Sensor.Value interface, the per-threshold interfaces, and the
// association interface on `sensor`, then applies its initial properties.
inline void addValueInterfaces(Sensor& sensor,
                               sdbusplus::asio::object_server& objectServer,
                               const std::string& dbusPath,
                               std::string_view unit)
{
    sensor.sensorInterface =
        objectServer.add_interface(dbusPath, sensorValueInterface);

    for (const auto& threshold : sensor.thresholds)
    {
        std::string interface = thresholds::getInterface(threshold.level);
        sensor.thresholdInterfaces[static_cast<size_t>(threshold.level)] =
            objectServer.add_interface(dbusPath, interface);
    }

    sensor.association =
        objectServer.add_interface(dbusPath, association::interface);

    sensor.setInitialProperties(unit);
}

// Creates the optional PhysicalContext interface for the given device type.
// Returns nullptr when the device type has no associated physical context.
inline std::shared_ptr<sdbusplus::asio::dbus_interface>
    addPhysicalContextInterface(sdbusplus::asio::object_server& objectServer,
                                const std::string& dbusPath,
                                gpu::DeviceIdentification deviceType,
                                std::string_view sensorTypeName, uint8_t eid,
                                uint8_t sensorId)
{
    const std::optional<std::string> physicalContext =
        deviceTypeToPhysicalContext(deviceType);

    if (!physicalContext)
    {
        return nullptr;
    }

    std::shared_ptr<sdbusplus::asio::dbus_interface> iface =
        objectServer.add_interface(
            dbusPath, "xyz.openbmc_project.Common.PhysicalContext");

    iface->register_property("Type", *physicalContext);

    if (!iface->initialize())
    {
        lg2::error(
            "Error initializing PhysicalContext Interface for {TYPE} Sensor for eid {EID} and sensor id {SID}",
            "TYPE", sensorTypeName, "EID", eid, "SID", sensorId);
    }

    return iface;
}

// Removes the Sensor.Value, per-threshold, and association interfaces created
// by addValueInterfaces().
inline void removeValueInterfaces(Sensor& sensor,
                                  sdbusplus::asio::object_server& objectServer)
{
    for (const auto& iface : sensor.thresholdInterfaces)
    {
        objectServer.remove_interface(iface);
    }
    objectServer.remove_interface(sensor.association);
    objectServer.remove_interface(sensor.sensorInterface);
}

} // namespace nvidia_sensor_utils
