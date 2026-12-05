#include "targets.h"

#if defined(TARGET_RX) && defined(PLATFORM_ESP8266)

#include "common.h"
#include "CRSFRouter.h"
#include "logging.h"

#include <Wire.h>
#include <math.h>

extern boolean i2c_enabled;

namespace
{
constexpr uint8_t MPU6050_ADDR_LOW = 0x68;
constexpr uint8_t MPU6050_ADDR_HIGH = 0x69;
constexpr uint8_t MPU6050_REG_ACCEL_XOUT_H = 0x3B;
constexpr uint8_t MPU6050_REG_PWR_MGMT_1 = 0x6B;
constexpr uint8_t MPU6050_REG_SMPLRT_DIV = 0x19;
constexpr uint8_t MPU6050_REG_CONFIG = 0x1A;
constexpr uint8_t MPU6050_REG_GYRO_CONFIG = 0x1B;
constexpr uint8_t MPU6050_REG_ACCEL_CONFIG = 0x1C;
constexpr uint8_t MPU6050_REG_WHO_AM_I = 0x75;

constexpr float ACCEL_LSB_PER_G = 16384.0f;
constexpr float GYRO_LSB_PER_DPS = 131.0f;
constexpr float MPU_DEGREES_TO_RADIANS = 0.017453292519943295f;
constexpr float RAD_TO_CRSF = 10000.0f;
constexpr float MPU_PI = 3.14159265358979323846f;
constexpr uint32_t SAMPLE_INTERVAL_MS = 20;
constexpr uint32_t TELEMETRY_INTERVAL_MS = 100;

uint8_t sensorAddress = 0;
uint32_t lastSampleMs = 0;
uint32_t lastTelemetryMs = 0;
bool haveAttitude = false;
bool readErrorLogged = false;
float rollRadians = 0;
float pitchRadians = 0;
float yawRadians = 0;

bool readRegisters(uint8_t reg, uint8_t *buffer, uint8_t length)
{
    Wire.beginTransmission(sensorAddress);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0)
    {
        return false;
    }

    if (Wire.requestFrom(sensorAddress, length) != length)
    {
        return false;
    }

    for (uint8_t i = 0; i < length; ++i)
    {
        if (!Wire.available())
        {
            return false;
        }
        buffer[i] = Wire.read();
    }
    return true;
}

bool writeRegister(uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(sensorAddress);
    Wire.write(reg);
    Wire.write(value);
    return Wire.endTransmission() == 0;
}

int16_t readInt16(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8) | data[1]);
}

bool identifySensor(uint8_t address)
{
    sensorAddress = address;
    uint8_t chipId = 0;
    return readRegisters(MPU6050_REG_WHO_AM_I, &chipId, 1) && chipId == MPU6050_ADDR_LOW;
}

bool initialize()
{
    if (!OPT_HAS_GSENSOR_MPU6050)
    {
        return false;
    }

    if (!i2c_enabled)
    {
        ERRLN("MPU6050 enabled but I2C is not configured");
        return false;
    }

    if (!identifySensor(MPU6050_ADDR_LOW) && !identifySensor(MPU6050_ADDR_HIGH))
    {
        ERRLN("MPU6050 not detected on I2C");
        return false;
    }

    if (!writeRegister(MPU6050_REG_PWR_MGMT_1, 0x01) ||
        !writeRegister(MPU6050_REG_CONFIG, 0x03) ||
        !writeRegister(MPU6050_REG_SMPLRT_DIV, 0x09) ||
        !writeRegister(MPU6050_REG_GYRO_CONFIG, 0x00) ||
        !writeRegister(MPU6050_REG_ACCEL_CONFIG, 0x00))
    {
        ERRLN("MPU6050 initialization failed");
        return false;
    }

    lastSampleMs = millis();
    lastTelemetryMs = lastSampleMs;
    haveAttitude = false;
    readErrorLogged = false;
    return true;
}

int start()
{
    return SAMPLE_INTERVAL_MS;
}

int timeout()
{
    static uint8_t sample[14];
    if (!readRegisters(MPU6050_REG_ACCEL_XOUT_H, sample, sizeof(sample)))
    {
        if (!readErrorLogged)
        {
            ERRLN("MPU6050 read failed");
            readErrorLogged = true;
        }
        return SAMPLE_INTERVAL_MS;
    }

    readErrorLogged = false;
    const uint32_t now = millis();
    float dt = (now - lastSampleMs) / 1000.0f;
    lastSampleMs = now;
    if (dt <= 0.0f || dt > 0.1f)
    {
        dt = SAMPLE_INTERVAL_MS / 1000.0f;
    }

    const float accelX = readInt16(&sample[0]) / ACCEL_LSB_PER_G;
    const float accelY = readInt16(&sample[2]) / ACCEL_LSB_PER_G;
    const float accelZ = readInt16(&sample[4]) / ACCEL_LSB_PER_G;
    const float gyroX = readInt16(&sample[8]) / GYRO_LSB_PER_DPS * MPU_DEGREES_TO_RADIANS;
    const float gyroY = readInt16(&sample[10]) / GYRO_LSB_PER_DPS * MPU_DEGREES_TO_RADIANS;
    const float gyroZ = readInt16(&sample[12]) / GYRO_LSB_PER_DPS * MPU_DEGREES_TO_RADIANS;

    const float accelRoll = atan2f(accelY, accelZ);
    const float accelPitch = atan2f(-accelX, sqrtf(accelY * accelY + accelZ * accelZ));
    if (!haveAttitude)
    {
        rollRadians = accelRoll;
        pitchRadians = accelPitch;
        yawRadians = 0;
        haveAttitude = true;
    }
    else
    {
        rollRadians = 0.98f * (rollRadians + gyroX * dt) + 0.02f * accelRoll;
        pitchRadians = 0.98f * (pitchRadians + gyroY * dt) + 0.02f * accelPitch;
        yawRadians += gyroZ * dt;
        if (yawRadians > MPU_PI)
        {
            yawRadians -= 2 * MPU_PI;
        }
        else if (yawRadians < -MPU_PI)
        {
            yawRadians += 2 * MPU_PI;
        }
    }

    if (now - lastTelemetryMs >= TELEMETRY_INTERVAL_MS && connectionState < MODE_STATES)
    {
        lastTelemetryMs = now;
        CRSF_MK_FRAME_T(crsf_sensor_attitude_t) frame = {0};
        frame.p.pitch = htobe16((int16_t)lroundf(pitchRadians * RAD_TO_CRSF));
        frame.p.roll = htobe16((int16_t)lroundf(rollRadians * RAD_TO_CRSF));
        frame.p.yaw = htobe16((int16_t)lroundf(yawRadians * RAD_TO_CRSF));
        crsfRouter.SetHeaderAndCrc(&frame.h, CRSF_FRAMETYPE_ATTITUDE, CRSF_FRAME_SIZE(sizeof(frame.p)));
        crsfRouter.deliverMessageTo(CRSF_ADDRESS_RADIO_TRANSMITTER, &frame.h);
    }

    return SAMPLE_INTERVAL_MS;
}
}

device_t Mpu6050_device = {
    .initialize = initialize,
    .start = start,
    .event = nullptr,
    .timeout = timeout,
    .subscribe = EVENT_NONE
};

#endif
