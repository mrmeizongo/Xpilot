#include <Arduino.h>
#include "IMU.h"
#include "FlightConfigAccess.h"

#define MPU6050_ADDRESS 0x68    // I2C address of MPU6050
#define I2C_CLOCK_400KHZ 400000 // I2C clock speed in Hz

IMU::IMU(void)
    : raw_rpy{0.f, 0.f, 0.f}
    , raw_g{0.f, 0.f, 0.f}
    , scaled_rpy{0, 0, 0}
    , scaled_g{0, 0, 0}
{
}

void IMU::init(void)
{
    Wire.begin();
    Wire.setClock(I2C_CLOCK_400KHZ);
    /*
     * Settings options are;
     *
     * Accel sensitivity            Gyro sensitivity            FIFO sample rate                Accel & Gyro DLPF config
     * enum class ACCEL_FS_SEL      enum class GYRO_FS_SEL      enum class SAMPLE_RATE_DIV      enum class ACCEL_GYRO_DLPF_CFG
     * {                            {                           {                               {
     *      A2G = 0,                    G250DPS = 0,                SMPL_8KHZ = 0,                  DLPF_260HZx256HZ = 0,
     *      A4G,                        G500DPS,                    SMPL_500HZ,                     DLPF_184HZx188HZ,
     *      A8G,                        G1000DPS,                   SMPL_333HZ,                     DLPF_94HZx98HZ,
     *      A16G                        G2000DPS                    SMPL_250HZ,                     DLPF_44HZx42HZ,
     * };                           };                              SMPL_200HZ,                     DLPF_21HZx20HZ,
     *                                                              SMPL_167HZ,                     DLPF_10HZx10HZ,
     *                                                              SMPL_143HZ,                     DLPF_5HZx5HZ,
     *                                                              SMPL_1KHZ                       DLPF_RESERVED
     *                                                          };                              };
     * See MPU6050 library for more details
     */
    MPU6050Setting setting = MPU6050Setting(
        ACCEL_FS_SEL::A2G, GYRO_FS_SEL::G250DPS, SAMPLE_RATE_DIV::SMPL_1KHZ, ACCEL_GYRO_DLPF_CFG::DLPF_44HZx42HZ);

    // Initialize MPU
    if (!mpu6050.setup(MPU6050_ADDRESS, setting, config().controlConfig.dt))
    {
        Serial.println("Invalid MPU!");
        while (true)
            ;
    }

    mpu6050.setAccBias(config().imuConfig.accBiasX, config().imuConfig.accBiasY, config().imuConfig.accBiasZ);
    mpu6050.setGyroBias(config().imuConfig.gyroBiasX, config().imuConfig.gyroBiasY, config().imuConfig.gyroBiasZ);
}

void IMU::updateAHRS(void)
{
    if (!mpu6050.update(raw_rpy, raw_g))
        return;

    float scale = static_cast<float>(config().controlConfig.controlResolution);

    scaled_rpy[0] = static_cast<int32_t>(raw_rpy[0] * scale);
    scaled_rpy[1] = static_cast<int32_t>(raw_rpy[1] * scale);
    scaled_rpy[2] = static_cast<int32_t>(raw_rpy[2] * scale);

    scaled_g[0] = static_cast<int32_t>(raw_g[0] * scale);
    scaled_g[1] = static_cast<int32_t>(raw_g[1] * scale);
    scaled_g[2] = static_cast<int32_t>(raw_g[2] * scale);
}

int32_t IMU::getRPY(AXIS axis) const
{
    if (axis >= AXIS::AXIS_COUNT)
        return 0;

    return scaled_rpy[axis];
}

int32_t IMU::getG(AXIS axis) const
{
    if (axis >= AXIS::AXIS_COUNT)
        return 0;

    return scaled_g[axis];
}

void IMU::calibrate(void)
{
    mpu6050.calibrateAccelGyro();

    float accel[AXIS::AXIS_COUNT], gyro[AXIS::AXIS_COUNT];

    mpu6050.getAccBias(accel);
    mpu6050.getGyroBias(gyro);

    configManager.setIMUCalibration(accel, gyro);
}

void IMU::printAHRS(void)
{
    // Clear screen
    Serial.print("\033[2J");
    Serial.print("\033[H");

    Serial.print(F("Roll: "));
    Serial.println(raw_rpy[AXIS::X_AXIS]);
    Serial.print(F("Pitch: "));
    Serial.println(raw_rpy[AXIS::Y_AXIS]);
    Serial.print(F("Yaw: "));
    Serial.println(raw_rpy[AXIS::Z_AXIS]);
    Serial.print(F("Gyro X: "));
    Serial.println(raw_g[AXIS::X_AXIS]);
    Serial.print(F("Gyro Y: "));
    Serial.println(raw_g[AXIS::Y_AXIS]);
    Serial.print(F("Gyro Z: "));
    Serial.println(raw_g[AXIS::Z_AXIS]);
}

IMU imu;