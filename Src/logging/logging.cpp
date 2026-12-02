#include "logging.hpp"
#include "stm32f4xx_hal.h"
#include "usb_serial.hpp"

static UsbSerial &Serial = usb_serial;

static const unsigned long DEBUG_LOG_PERIOD_MS = 20;

void logging::log(const Vec3 &value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf("%s x=%.4f y=%.4f z=%.4f\r\n", label, value.x, value.y, value.z);
}

void logging::log(const VectInt16 &value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf("%s x=%d y=%d z=%d\r\n", label, (int)value.x, (int)value.y, (int)value.z);
}

void logging::log(const EulerAngle &value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf("%s yaw=%.4f pitch=%.4f roll=%.4f\r\n", label, value.yaw, value.pitch,
                  value.roll);
}

void logging::log(const Quaternion &value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf("%s x=%.4f y=%.4f z=%.4f w=%.4f\r\n", label, value.x, value.y, value.z,
                  value.w);
}

void logging::log(const ImuData &value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf("%s\r\n", label);
    logging::log(value.accel, "  accel(g)");
    logging::log(value.gyro, "  gyro(dps)");
}

void logging::log(const PPMCommand &value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf("%s C1=%.2f C2=%.2f C3=%.2f C4=%.2f C5=%.2f C6=%.2f C7=%.2f "
                  "C8=%.2f C9=%.2f C10=%.2f\r\n",
                  label, (double)value.C1, (double)value.C2, (double)value.C3,
                  (double)value.C4, (double)value.C5, (double)value.C6, (double)value.C7,
                  (double)value.C8, (double)value.C9, (double)value.C10);
}

void logging::log(const MTF02Data &value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf("%s t_ms=%lu dist_mm=%lu strength=%u precision=%u dstat=%u "
                  "flow_x=%d flow_y=%d flow_q=%u flow_s=%u\r\n",
                  label, (unsigned long)value.data.payload.time_ms,
                  (unsigned long)value.data.payload.dist_mm, (unsigned)value.data.payload.dist_strength,
                  (unsigned)value.data.payload.dist_precision, (unsigned)value.data.payload.dist_status,
                  (int)value.data.payload.flow_x, (int)value.data.payload.flow_y,
                  (unsigned)value.data.payload.flow_quality, (unsigned)value.data.payload.flow_status);
}

void logging::log(float value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf("%s %.4f\r\n", label, value);
}

void logging::log(const BLA::Matrix<3, 3> &value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf("%s\r\n", label);
    for (int r = 0; r < 3; ++r)
        Serial.printf("  [%.4f %.4f %.4f]\r\n", value(r, 0), value(r, 1), value(r, 2));
}

void logging::plot(const Vec3 &value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf(">%s_x:%.4f,%s_y:%.4f,%s_z:%.4f\r\n", label, value.x, label, value.y,
                  label, value.z);
}

void logging::plot(float value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf(">%s:%.4f\r\n", label, value);
}

void logging::plot(const EulerAngle &value, const char *label) {
    static unsigned long last_log_us = 0;
    unsigned long now = HAL_GetTick();
    if ((unsigned long)(now - last_log_us) < DEBUG_LOG_PERIOD_MS) return;
    last_log_us = now;

    Serial.printf(">%s_yaw:%.4f,%s_pitch:%.4f,%s_roll:%.4f\r\n", label, value.yaw, label,
                  value.pitch, label, value.roll);
}