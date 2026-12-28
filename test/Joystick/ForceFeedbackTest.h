#pragma once

#include "UnitTest.h"

/// Force feedback of a steering wheel, from the USB report descriptor and the vehicle's telemetry to the force
class ForceFeedbackTest : public UnitTest
{
    Q_OBJECT

private slots:
    void _descriptorTest();
    void _telemetryTest_data();
    void _telemetryTest();
    void _staleTelemetryTest();
    void _centeringTest();
    void _terrainTest();
    void _lostVehicleTest();
    void _detectDirectionTest_data();
    void _detectDirectionTest();
    void _previewTest();
    void _failedOutputTest();
};
