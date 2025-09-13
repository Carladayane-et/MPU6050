/*#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

// Definições de porta e pinos I2C
#define I2C_PORT i2c0
#define I2C_SDA  0
#define I2C_SCL  1

// Endereço padrão do MPU6050
#define MPU6050_ADDR 0x68

// Registradores principais
#define PWR_MGMT_1     0x6B
#define ACCEL_XOUT_H   0x3B
#define ACCEL_XOUT_L   0x3C
#define ACCEL_YOUT_H   0x3D
#define ACCEL_YOUT_L   0x3E
#define ACCEL_ZOUT_H   0x3F
#define ACCEL_ZOUT_L   0x40
#define GYRO_XOUT_H    0x43
#define GYRO_XOUT_L    0x44
#define GYRO_YOUT_H    0x45
#define GYRO_YOUT_L    0x46
#define GYRO_ZOUT_H    0x47
#define GYRO_ZOUT_L    0x48

// Conversores de escala
#define ACCEL_SCALE 16384.0   // ±2g
#define GYRO_SCALE  131.0     // ±250 °/s

// Escreve em registrador
void mpu6050_write(uint8_t reg, uint8_t data) {
    uint8_t buf[2] = {reg, data};
    i2c_write_blocking(I2C_PORT, MPU6050_ADDR, buf, 2, false);
}

// Lê 1 byte
uint8_t mpu6050_read_byte(uint8_t reg) {
    uint8_t value;
    i2c_write_blocking(I2C_PORT, MPU6050_ADDR, &reg, 1, true);
    i2c_read_blocking(I2C_PORT, MPU6050_ADDR, &value, 1, false);
    return value;
}

// Lê 2 bytes (high + low) e retorna int16
int16_t mpu6050_read_word(uint8_t reg_h, uint8_t reg_l) {
    uint8_t high = mpu6050_read_byte(reg_h);
    uint8_t low  = mpu6050_read_byte(reg_l);
    return (int16_t)((high << 8) | low);
}

// Inicializa o MPU6050
void mpu6050_init() {
    mpu6050_write(PWR_MGMT_1, 0x00); // tira do sleep
    sleep_ms(100);
}

// Lê acelerômetro (g) e giroscópio (°/s)
void mpu6050_read_accel_gyro(float *ax, float *ay, float *az,
                             float *gx, float *gy, float *gz) {

    int16_t raw_ax = mpu6050_read_word(ACCEL_XOUT_H, ACCEL_XOUT_L);
    int16_t raw_ay = mpu6050_read_word(ACCEL_YOUT_H, ACCEL_YOUT_L);
    int16_t raw_az = mpu6050_read_word(ACCEL_ZOUT_H, ACCEL_ZOUT_L);

    int16_t raw_gx = mpu6050_read_word(GYRO_XOUT_H, GYRO_XOUT_L);
    int16_t raw_gy = mpu6050_read_word(GYRO_YOUT_H, GYRO_YOUT_L);
    int16_t raw_gz = mpu6050_read_word(GYRO_ZOUT_H, GYRO_ZOUT_L);

    *ax = raw_ax / ACCEL_SCALE;
    *ay = raw_ay / ACCEL_SCALE;
    *az = raw_az / ACCEL_SCALE;

    *gx = raw_gx / GYRO_SCALE;
    *gy = raw_gy / GYRO_SCALE;
    *gz = raw_gz / GYRO_SCALE;
}

int main() {
    stdio_init_all();

    // Inicializa I2C
    i2c_init(I2C_PORT, 400 * 1000); // 400kHz
    gpio_set_function(I2C_SDA, GPIO_FUNC_I2C);
    gpio_set_function(I2C_SCL, GPIO_FUNC_I2C);
    gpio_pull_up(I2C_SDA);
    gpio_pull_up(I2C_SCL);

    mpu6050_init();

    float ax, ay, az, gx, gy, gz;

    while (true) {
        mpu6050_read_accel_gyro(&ax, &ay, &az, &gx, &gy, &gz);

        printf("Accel[g]: X=%.2f Y=%.2f Z=%.2f | Gyro[°/s]: X=%.2f Y=%.2f Z=%.2f\n",
               ax, ay, az, gx, gy, gz);

        sleep_ms(500);
    }
}*/

#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

#define MPU6050_ADDR 0x68
#define SDA_PIN 0
#define SCL_PIN 1
#define GYRO_THRESHOLD 3.0f   // limiar para reduzir ruído
#define CALIB_SAMPLES 500     // amostras para calibração

void mpu6050_init() {
    uint8_t buf[2];
    buf[0] = 0x6B; buf[1] = 0x00;  // wake up
    i2c_write_blocking(i2c0, MPU6050_ADDR, buf, 2, false);
    buf[0] = 0x1B; buf[1] = 0x00;  // gyro ±250°/s
    i2c_write_blocking(i2c0, MPU6050_ADDR, buf, 2, false);
    buf[0] = 0x1C; buf[1] = 0x00;  // accel ±2g
    i2c_write_blocking(i2c0, MPU6050_ADDR, buf, 2, false);
}

void mpu6050_read_raw(int16_t *accel, int16_t *gyro, int16_t *temp) {
    uint8_t reg = 0x3B;
    uint8_t data[14];
    i2c_write_blocking(i2c0, MPU6050_ADDR, &reg, 1, true);
    i2c_read_blocking(i2c0, MPU6050_ADDR, data, 14, false);

    accel[0] = (data[0] << 8) | data[1];
    accel[1] = (data[2] << 8) | data[3];
    accel[2] = (data[4] << 8) | data[5];
    *temp    = (data[6] << 8) | data[7];
    gyro[0]  = (data[8] << 8) | data[9];
    gyro[1]  = (data[10] << 8) | data[11];
    gyro[2]  = (data[12] << 8) | data[13];
}

float apply_threshold(float value, float threshold) {
    return (value > threshold || value < -threshold) ? value : 0.0f;
}

void calibrate_gyro(float *offsetX, float *offsetY, float *offsetZ) {
    int32_t sumX = 0, sumY = 0, sumZ = 0;
    int16_t accel[3], gyro[3], temp;
    printf("Calibrando giroscópio... mantenha parado\n");
    for (int i = 0; i < CALIB_SAMPLES; i++) {
        mpu6050_read_raw(accel, gyro, &temp);
        sumX += gyro[0];
        sumY += gyro[1];
        sumZ += gyro[2];
        sleep_ms(5);
    }
    *offsetX = (sumX / (float)CALIB_SAMPLES) / 131.0f;
    *offsetY = (sumY / (float)CALIB_SAMPLES) / 131.0f;
    *offsetZ = (sumZ / (float)CALIB_SAMPLES) / 131.0f;
    printf("Offsets: X=%.2f Y=%.2f Z=%.2f dps\n", *offsetX, *offsetY, *offsetZ);
}

int main() {
    stdio_init_all();
    i2c_init(i2c0, 400 * 1000);
    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(SDA_PIN);
    gpio_pull_up(SCL_PIN);

    mpu6050_init();
    sleep_ms(200);

    float offsetX = 0, offsetY = 0, offsetZ = 0;
    calibrate_gyro(&offsetX, &offsetY, &offsetZ);

    int16_t accel[3], gyro[3], temp_raw;
    float angleX = 0, angleY = 0, angleZ = 0;
    absolute_time_t last_time = get_absolute_time();

    while (1) {
        mpu6050_read_raw(accel, gyro, &temp_raw);

        // Conversão giroscópio
        float gx = (gyro[0] / 131.0f) - offsetX;
        float gy = (gyro[1] / 131.0f) - offsetY;
        float gz = (gyro[2] / 131.0f) - offsetZ;

        gx = apply_threshold(gx, GYRO_THRESHOLD);
        gy = apply_threshold(gy, GYRO_THRESHOLD);
        gz = apply_threshold(gz, GYRO_THRESHOLD);

        // Tempo decorrido
        absolute_time_t now = get_absolute_time();
        float dt = absolute_time_diff_us(last_time, now) / 1e6f;
        last_time = now;

        // Integração giroscópio
        angleX += gx * dt;
        angleY += gy * dt;
        angleZ += gz * dt;

        // Conversão acelerômetro (em g)
        float ax = accel[0] / 16384.0f; // ±2g
        float ay = accel[1] / 16384.0f;
        float az = accel[2] / 16384.0f;

        printf("Gyro[dps]: X=%.2f Y=%.2f Z=%.2f | Ang[°]: X=%.2f Y=%.2f Z=%.2f | "
               "Accel[g]: X=%.2f Y=%.2f Z=%.2f\n",
               gx, gy, gz, angleX, angleY, angleZ, ax, ay, az);

        sleep_ms(200);
    }
}