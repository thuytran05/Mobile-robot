// Copyright (c) 2026 Airport Robot Project
// Non-blocking onboard RGB status LED controller for ESP32-S3 (Arduino-ESP32 neopixelWrite).
#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <stdint.h>

#ifndef RGB_LED_PIN
#define RGB_LED_PIN 48
#endif

#ifndef RGB_LED_BRIGHTNESS_PCT
#define RGB_LED_BRIGHTNESS_PCT 12
#endif

#ifndef RGB_LED_SLOW_BLINK_MS
#define RGB_LED_SLOW_BLINK_MS 500
#endif

#ifndef RGB_LED_FAST_BLINK_MS
#define RGB_LED_FAST_BLINK_MS 150
#endif

#ifndef RGB_LED_ERROR_HOLD_MS
#define RGB_LED_ERROR_HOLD_MS 1500
#endif

enum RobotLedState : uint8_t
{
    LED_BOOTING = 0,
    LED_WAITING_AGENT,
    LED_CONNECTING,
    LED_CONNECTED_IDLE,
    LED_MOTION_COMMAND_ACTIVE,
    LED_RECONNECTING,
    LED_MICROROS_ERROR,
    LED_SENSOR_INIT_ERROR
};

struct RgbColor
{
    uint8_t r;
    uint8_t g;
    uint8_t b;
};

struct LedPattern
{
    RgbColor color;
    unsigned long blink_ms; // 0 = solid on
};

static inline LedPattern getLedPattern(RobotLedState st)
{
    switch (st)
    {
        case LED_BOOTING:               return {{255, 255, 255}, 0};
        case LED_WAITING_AGENT:         return {{0,   0,   255}, RGB_LED_SLOW_BLINK_MS};
        case LED_CONNECTING:            return {{255, 180, 0},   RGB_LED_FAST_BLINK_MS};
        case LED_CONNECTED_IDLE:        return {{0,   255, 0},   0};
        case LED_MOTION_COMMAND_ACTIVE: return {{0,   255, 255}, 0};
        case LED_RECONNECTING:          return {{255, 65,  0},   RGB_LED_SLOW_BLINK_MS};
        case LED_MICROROS_ERROR:        return {{180, 0,   255}, RGB_LED_FAST_BLINK_MS};
        case LED_SENSOR_INIT_ERROR:     return {{255, 0,   0},   RGB_LED_FAST_BLINK_MS};
        default:                        return {{0,   0,   0},   0};
    }
}

static inline uint8_t scaleRgbChannel(uint8_t value, uint8_t brightness_pct)
{
    if (value == 0 || brightness_pct == 0)
    {
        return 0;
    }
    if (brightness_pct >= 100)
    {
        return value;
    }
    uint16_t scaled = ((uint16_t)value * (uint16_t)brightness_pct) / 100U;
    return (scaled == 0) ? 1U : (uint8_t)scaled;
}

class StatusLed
{
    private:
        uint8_t pin_;
        uint8_t brightness_pct_;
        RobotLedState current_state_;
        bool blink_on_;
        unsigned long last_toggle_ms_;
        bool has_written_;
        uint8_t last_r_;
        uint8_t last_g_;
        uint8_t last_b_;
        uint32_t write_count_;

        void writeHardwareIfChanged(uint8_t r, uint8_t g, uint8_t b)
        {
            if (has_written_ && r == last_r_ && g == last_g_ && b == last_b_)
            {
                return;
            }
            last_r_ = r;
            last_g_ = g;
            last_b_ = b;
            has_written_ = true;
            write_count_++;
#ifdef USE_STATUS_RGB_LED
            neopixelWrite(pin_, r, g, b);
#endif
        }

    public:
        StatusLed(uint8_t pin = RGB_LED_PIN, uint8_t brightness_pct = RGB_LED_BRIGHTNESS_PCT):
            pin_(pin),
            brightness_pct_(brightness_pct > 100 ? 100 : brightness_pct),
            current_state_(LED_BOOTING),
            blink_on_(true),
            last_toggle_ms_(0),
            has_written_(false),
            last_r_(0),
            last_g_(0),
            last_b_(0),
            write_count_(0)
        {
        }

        void begin(unsigned long now_ms)
        {
            has_written_ = false;
            blink_on_ = true;
            last_toggle_ms_ = now_ms;
            current_state_ = LED_BOOTING;
            update(LED_BOOTING, now_ms);
        }

        void setBrightness(uint8_t brightness_pct)
        {
            brightness_pct_ = (brightness_pct > 100) ? 100 : brightness_pct;
            has_written_ = false; // force refresh on next update
        }

        void update(RobotLedState target_state, unsigned long now_ms)
        {
            LedPattern pat = getLedPattern(target_state);
            if (target_state != current_state_)
            {
                current_state_ = target_state;
                blink_on_ = true;
                last_toggle_ms_ = now_ms;
            }
            else if (pat.blink_ms > 0)
            {
                if (now_ms - last_toggle_ms_ >= pat.blink_ms)
                {
                    last_toggle_ms_ = now_ms;
                    blink_on_ = !blink_on_;
                }
            }
            else
            {
                blink_on_ = true;
            }

            if (blink_on_)
            {
                writeHardwareIfChanged(
                    scaleRgbChannel(pat.color.r, brightness_pct_),
                    scaleRgbChannel(pat.color.g, brightness_pct_),
                    scaleRgbChannel(pat.color.b, brightness_pct_)
                );
            }
            else
            {
                writeHardwareIfChanged(0, 0, 0);
            }
        }

        RobotLedState state() const { return current_state_; }
        uint32_t writeCount() const { return write_count_; }
        uint8_t lastR() const { return last_r_; }
        uint8_t lastG() const { return last_g_; }
        uint8_t lastB() const { return last_b_; }
};

#endif // STATUS_LED_H
