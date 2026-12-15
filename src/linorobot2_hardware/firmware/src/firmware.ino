// Copyright (c) 2021 Juan Miguel Jimeno
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <stdio.h>

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <micro_ros_utilities/string_utilities.h>

#include <nav_msgs/msg/odometry.h>
#include <sensor_msgs/msg/imu.h>
#include <sensor_msgs/msg/magnetic_field.h>
#include <sensor_msgs/msg/battery_state.h>
#include <sensor_msgs/msg/range.h>
#include <sensor_msgs/msg/fluid_pressure.h>
#include <sensor_msgs/msg/temperature.h>
#include <sensor_msgs/msg/relative_humidity.h>
#include <geometry_msgs/msg/twist.h>
#include <geometry_msgs/msg/vector3.h>

#include "config.h"
#include "syslog.h"
#include "motor.h"
#include "kinematics.h"
#include "pid.h"
#include "odometry.h"
#include "imu.h"
#include "mag.h"
#define ENCODER_USE_INTERRUPTS
#define ENCODER_OPTIMIZE_INTERRUPTS
#include "encoder.h"
#include "battery.h"
#include "range.h"
#include "env.h"
#include "lidar.h"
#include "wifis.h"
#include "ota.h"
#include "status_led.h"

#ifdef MICRO_ROS_TRANSPORT_ARDUINO_WIFI
// remove wifi initialization code from wifi transport
static inline void set_microros_net_transports(IPAddress agent_ip, uint16_t agent_port)
{
    static struct micro_ros_agent_locator locator;
    locator.address = agent_ip;
    locator.port = agent_port;

    rmw_uros_set_custom_transport(
        false,
        (void *) &locator,
        platformio_transport_open,
        platformio_transport_close,
        platformio_transport_write,
        platformio_transport_read
    );
}
#endif

#ifndef NODE_NAME
#define NODE_NAME "linorobot_base_node"
#endif
#ifndef TOPIC_PREFIX
#define TOPIC_PREFIX
#endif
#ifndef CONTROL_TIMER
#define CONTROL_TIMER 20 // 50Hz
#endif
#ifndef BATTERY_TIMER
#define BATTERY_TIMER 2000 // 2 sec
#endif
#ifndef RANGE_TIMER
#define RANGE_TIMER 100 // 10Hz
#endif
#ifndef ENV_TIMER
#define ENV_TIMER 1000 // 1Hz (BMP280/BME280 pressure/temperature/humidity)
#endif

#ifndef RCCHECK
#define RCCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){rclErrorLoop();}}
#endif
#ifndef RCSOFTCHECK
#define RCSOFTCHECK(fn) { rcl_ret_t temp_rc = fn; if((temp_rc != RCL_RET_OK)){}}
#endif
#define EXECUTE_EVERY_N_MS(MS, X)  do { \
  static volatile int64_t init = -1; \
  if (init == -1) { init = uxr_millis();} \
  if (uxr_millis() - init > MS) { X; init = uxr_millis();} \
} while (0)

// Same as EXECUTE_EVERY_N_MS but the FIRST fire is delayed by PHASE ms. All
// plain EXECUTE_EVERY_N_MS blocks seed their timer on the same publishData()
// call, so low-rate publishers (battery, sonar, barometer) keep landing on the
// same 50 Hz control cycle and burst into one serialization window together
// with imu/odom/mag. Giving each a distinct PHASE (a multiple of CONTROL_TIMER,
// and not a common divisor of the periods) spreads them onto different cycles.
#define EXECUTE_EVERY_N_MS_PHASED(MS, PHASE, X)  do { \
  static volatile int64_t init = -1; \
  if (init == -1) { init = uxr_millis() - (int64_t)(MS) + (int64_t)(PHASE);} \
  if (uxr_millis() - init > MS) { X; init = uxr_millis();} \
} while (0)

rcl_publisher_t odom_publisher;
rcl_publisher_t imu_publisher;
rcl_publisher_t mag_publisher;
rcl_subscription_t twist_subscriber;
rcl_publisher_t battery_publisher;
rcl_publisher_t range_publisher;

nav_msgs__msg__Odometry odom_msg;
sensor_msgs__msg__Imu imu_msg;
sensor_msgs__msg__MagneticField mag_msg;
geometry_msgs__msg__Twist twist_msg;
sensor_msgs__msg__BatteryState battery_msg;
sensor_msgs__msg__Range range_msg;

#if defined(USE_BMP280)
rcl_publisher_t pressure_publisher;
rcl_publisher_t temperature_publisher;
rcl_publisher_t humidity_publisher;
sensor_msgs__msg__FluidPressure pressure_msg;
sensor_msgs__msg__Temperature temperature_msg;
sensor_msgs__msg__RelativeHumidity humidity_msg;
static bool env_present = false;
#endif

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t control_timer;

unsigned long long time_offset = 0;
unsigned long prev_cmd_time = 0;
unsigned long prev_odom_update = 0;
float prev_voltage;

struct EntityInitFlags
{
    bool support = false;
    bool node = false;
    bool odom_pub = false;
    bool imu_pub = false;
    bool mag_pub = false;
    bool battery_pub = false;
    bool range_pub = false;
    bool pressure_pub = false;
    bool temperature_pub = false;
    bool humidity_pub = false;
    bool twist_sub = false;
    bool control_timer = false;
    bool executor = false;
};

EntityInitFlags entities;
bool imu_ready = false;
bool mag_ready = false;
bool time_synced = false;
uint8_t last_failed_step = 0;
uint32_t create_fail_count = 0;
uint32_t reconnect_count = 0;
uint8_t consecutive_pub_errors = 0;
uint8_t consecutive_ping_errors = 0;
uint8_t consecutive_spin_errors = 0;
uint8_t consecutive_connect_fails = 0;
bool motion_enabled = false;
bool has_connected_once = false;
bool microros_error_active = false;
unsigned long microros_error_ms = 0;
unsigned long last_sensor_retry_ms = 0;
unsigned long last_ping_ms = 0;
unsigned long last_pub_ok_ms = 0;
unsigned long last_control_cb_ms = 0;

StatusLed status_led;

static const unsigned long CMD_WATCHDOG_MS = 200;
static const unsigned long PING_INTERVAL_OK_MS = 1000;
static const unsigned long PING_INTERVAL_ERR_MS = 250;
static const unsigned long PUB_STALE_RECOVERY_MS = 1000;
static const unsigned long CONTROL_CB_STALE_MS = 1000;
static const uint8_t MAX_CONSECUTIVE_PUB_ERRORS = 5;
static const uint8_t MAX_CONSECUTIVE_SPIN_ERRORS = 5;

static inline bool hasNonZeroTwist()
{
    return (twist_msg.linear.x != 0.0 || twist_msg.linear.y != 0.0 || twist_msg.angular.z != 0.0);
}

void fullStop();

static inline void enforceCommandWatchdog(unsigned long now)
{
    if ((motion_enabled || hasNonZeroTwist()) && (now - prev_cmd_time >= CMD_WATCHDOG_MS))
    {
        fullStop();
    }
}

enum states 
{
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
} state;

RobotLedState resolveRobotLedState(unsigned long now_ms)
{
    if (!imu_ready || !mag_ready)
    {
        return LED_SENSOR_INIT_ERROR;
    }
    if (microros_error_active)
    {
        if (now_ms - microros_error_ms < RGB_LED_ERROR_HOLD_MS)
        {
            return LED_MICROROS_ERROR;
        }
        microros_error_active = false;
    }
    if (state == AGENT_AVAILABLE)
    {
        return LED_CONNECTING;
    }
    if (state == AGENT_DISCONNECTED || (state == WAITING_AGENT && has_connected_once))
    {
        return LED_RECONNECTING;
    }
    if (state == AGENT_CONNECTED)
    {
        if (motion_enabled && hasNonZeroTwist() && (now_ms - prev_cmd_time < CMD_WATCHDOG_MS))
        {
            return LED_MOTION_COMMAND_ACTIVE;
        }
        return LED_CONNECTED_IDLE;
    }
    return LED_WAITING_AGENT;
}

Encoder motor1_encoder(MOTOR1_ENCODER_A, MOTOR1_ENCODER_B, COUNTS_PER_REV1, MOTOR1_ENCODER_INV);
Encoder motor2_encoder(MOTOR2_ENCODER_A, MOTOR2_ENCODER_B, COUNTS_PER_REV2, MOTOR2_ENCODER_INV);
Encoder motor3_encoder(MOTOR3_ENCODER_A, MOTOR3_ENCODER_B, COUNTS_PER_REV3, MOTOR3_ENCODER_INV);
Encoder motor4_encoder(MOTOR4_ENCODER_A, MOTOR4_ENCODER_B, COUNTS_PER_REV4, MOTOR4_ENCODER_INV);

Motor motor1_controller(PWM_FREQUENCY, PWM_BITS, MOTOR1_INV, MOTOR1_PWM, MOTOR1_IN_A, MOTOR1_IN_B);
Motor motor2_controller(PWM_FREQUENCY, PWM_BITS, MOTOR2_INV, MOTOR2_PWM, MOTOR2_IN_A, MOTOR2_IN_B);
Motor motor3_controller(PWM_FREQUENCY, PWM_BITS, MOTOR3_INV, MOTOR3_PWM, MOTOR3_IN_A, MOTOR3_IN_B);
Motor motor4_controller(PWM_FREQUENCY, PWM_BITS, MOTOR4_INV, MOTOR4_PWM, MOTOR4_IN_A, MOTOR4_IN_B);

//PID motor1_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
//PID motor2_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
//PID motor3_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);
//PID motor4_pid(PWM_MIN, PWM_MAX, K_P, K_I, K_D);

PID motor1_pid(PWM_MIN, PWM_MAX, MOTOR1_K_P, MOTOR1_K_I, MOTOR1_K_D);
PID motor2_pid(PWM_MIN, PWM_MAX, MOTOR2_K_P, MOTOR2_K_I, MOTOR2_K_D);
PID motor3_pid(PWM_MIN, PWM_MAX, MOTOR3_K_P, MOTOR3_K_I, MOTOR3_K_D);
PID motor4_pid(PWM_MIN, PWM_MAX, MOTOR4_K_P, MOTOR4_K_I, MOTOR4_K_D);

Kinematics kinematics(
    Kinematics::LINO_BASE, 
    MOTOR_MAX_RPM, 
    MAX_RPM_RATIO, 
    MOTOR_OPERATING_VOLTAGE, 
    MOTOR_POWER_MAX_VOLTAGE, 
    WHEEL_DIAMETER, 
    (Kinematics::LINO_BASE == Kinematics::MECANUM)
        ? (LR_WHEELS_DISTANCE + FR_WHEELS_DISTANCE)
        : LR_WHEELS_DISTANCE
);

Odometry odometry;
IMU imu;
MAG mag;

bool initSensorsWithRetry(int max_attempts, unsigned long retry_delay_ms)
{
    if (!imu_ready)
    {
        for (int attempt = 0; attempt < max_attempts; attempt++)
        {
            if (imu.init())
            {
                imu_ready = true;
                break;
            }
            if (attempt + 1 < max_attempts)
            {
                delay(retry_delay_ms);
            }
        }
    }
    if (!mag_ready)
    {
        for (int attempt = 0; attempt < max_attempts; attempt++)
        {
            if (mag.init())
            {
                mag_ready = true;
                break;
            }
            if (attempt + 1 < max_attempts)
            {
                delay(retry_delay_ms);
            }
        }
    }
    return imu_ready && mag_ready;
}

#ifndef BAUDRATE
#define BAUDRATE 921600
#endif

void setup() 
{
#ifndef USE_STATUS_RGB_LED
    pinMode(LED_PIN, OUTPUT);
#else
    status_led.begin(millis()); // White solid (BOOTING) during startup & IMU calibration
#endif
    fullStop(); // ensure motors are braked immediately on boot before sensor init/calibration
    Serial.begin(BAUDRATE);
#ifdef ESP32
    Serial.setRxBufferSize(1024);
#endif

#ifdef BOARD_INIT // board specific setup, must include Wire.begin
    BOARD_INIT
#else
    Wire.begin();
#endif

    initWifis();
    initOta();
    delay(100); // allow I2C sensors (GY-85) to stabilize after power-up
    if (!initSensorsWithRetry(5, 100))
    {
        fullStop();
        syslog(LOG_ERR, "%s sensor init failed imu=%d mag=%d %lu", __FUNCTION__, imu_ready, mag_ready, millis());
        last_sensor_retry_ms = millis();
    }
    initBattery();
    initRange();
#if defined(USE_BMP280)
    env_present = initEnv();
    if (env_present)
    {
        pressure_msg.header.frame_id = micro_ros_string_utilities_set(pressure_msg.header.frame_id, "base_link");
        temperature_msg.header.frame_id = micro_ros_string_utilities_set(temperature_msg.header.frame_id, "base_link");
        humidity_msg.header.frame_id = micro_ros_string_utilities_set(humidity_msg.header.frame_id, "base_link");
#ifdef ENV_COV
        const double env_cov[3] = ENV_COV;   // { pressure Pa^2, temperature C^2, humidity (0..1)^2 }
        pressure_msg.variance = env_cov[0];
        temperature_msg.variance = env_cov[1];
        humidity_msg.variance = env_cov[2];
#endif
        syslog(LOG_INFO, "%s %s ready @ 1Hz %lu", __FUNCTION__, envHasHumidity() ? "BME280" : "BMP280", millis());
    }
    else
    {
        syslog(LOG_WARNING, "%s BMP280/BME280 not found (0x76/0x77) %lu", __FUNCTION__, millis());
    }
#endif
    initLidar(); // after wifi connected
    battery_msg = getBattery();
    prev_voltage = battery_msg.voltage;

#ifdef MICRO_ROS_TRANSPORT_ARDUINO_WIFI
    set_microros_net_transports(AGENT_IP, AGENT_PORT);
#else
    set_microros_serial_transports(Serial);
#endif

#ifdef BOARD_INIT_LATE // board specific setup
    BOARD_INIT_LATE
#endif
    syslog(LOG_INFO, "%s Ready %lu", __FUNCTION__, millis());
}

void loop() {
    if (!imu_ready || !mag_ready)
    {
        fullStop();
        if (state == AGENT_CONNECTED || state == AGENT_DISCONNECTED)
        {
            destroyEntities();
            state = WAITING_AGENT;
        }
        unsigned long now = millis();
        if (now - last_sensor_retry_ms >= 1000)
        {
            last_sensor_retry_ms = now;
#ifndef USE_STATUS_RGB_LED
            digitalWrite(LED_PIN, !digitalRead(LED_PIN));
#endif
            if (initSensorsWithRetry(1, 0))
            {
                syslog(LOG_INFO, "%s sensors recovered %lu", __FUNCTION__, millis());
#ifndef USE_STATUS_RGB_LED
                digitalWrite(LED_PIN, LOW);
#endif
            }
        }
#ifdef USE_STATUS_RGB_LED
        status_led.update(resolveRobotLedState(millis()), millis());
#endif
        runWifis();
        runOta();
#ifdef WDT_TIMEOUT
        esp_task_wdt_reset();
#endif
        return;
    }

    switch (state) 
    {
        case WAITING_AGENT:
        {
            unsigned long wait_interval = 250UL << (consecutive_connect_fails > 3 ? 3 : consecutive_connect_fails);
            if (millis() - last_ping_ms >= wait_interval)
            {
                last_ping_ms = millis();
                state = (RMW_RET_OK == rmw_uros_ping_agent(100, 1)) ? AGENT_AVAILABLE : WAITING_AGENT;
            }
            delay(5);
            break;
        }
        case AGENT_AVAILABLE:
            syslog(LOG_INFO, "%s agent available %lu", __FUNCTION__, millis());
#ifdef USE_STATUS_RGB_LED
            status_led.update(LED_CONNECTING, millis());
#endif
            if (createEntities())
            {
                state = AGENT_CONNECTED;
                has_connected_once = true;
                microros_error_active = false;
                unsigned long now_conn = millis();
                last_ping_ms = now_conn;
                last_pub_ok_ms = now_conn;
                last_control_cb_ms = now_conn;
                reconnect_count++;
            }
            else
            {
                create_fail_count++;
                microros_error_active = true;
                microros_error_ms = millis();
                if (consecutive_connect_fails < 3) consecutive_connect_fails++;
                fullStop();
                destroyEntities();
                state = WAITING_AGENT;
                last_ping_ms = millis();
            }
            break;
        case AGENT_CONNECTED:
        {
            unsigned long now = millis();
            // Check command watchdog BEFORE potentially blocking transport/executor calls
            enforceCommandWatchdog(now);

            // Control-callback liveness watchdog: detect stalled timer/executor even if ping succeeds
            if (now - last_control_cb_ms >= CONTROL_CB_STALE_MS)
            {
                if (consecutive_connect_fails < 3) consecutive_connect_fails++;
                fullStop();
                state = AGENT_DISCONNECTED;
            }

            // Data-path health recovery even when transport ping still succeeds
            if (state == AGENT_CONNECTED &&
                consecutive_pub_errors >= MAX_CONSECUTIVE_PUB_ERRORS &&
                (now - last_pub_ok_ms >= PUB_STALE_RECOVERY_MS))
            {
                if (consecutive_connect_fails < 3) consecutive_connect_fails++;
                fullStop();
                state = AGENT_DISCONNECTED;
            }

#ifndef USE_STAY_CONNECTED // Stay connected. Do not ping.
            if (state == AGENT_CONNECTED)
            {
                unsigned long ping_interval = (consecutive_pub_errors > 0) ? PING_INTERVAL_ERR_MS : PING_INTERVAL_OK_MS;
                if (now - last_ping_ms >= ping_interval)
                {
                    last_ping_ms = now;
                    if (RMW_RET_OK == rmw_uros_ping_agent(50, 2))
                    {
                        consecutive_ping_errors = 0;
                    }
                    else
                    {
                        consecutive_ping_errors++;
                        if (consecutive_ping_errors >= 2 || consecutive_pub_errors >= MAX_CONSECUTIVE_PUB_ERRORS)
                        {
                            fullStop();
                            state = AGENT_DISCONNECTED;
                        }
                    }
                    // Re-check command watchdog immediately after ping returns
                    enforceCommandWatchdog(millis());
                }
            }
#endif
            if (state == AGENT_CONNECTED) 
            {
                rcl_ret_t spin_rc = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(5));
                if (spin_rc == RCL_RET_OK)
                {
                    consecutive_spin_errors = 0;
                }
                else if (spin_rc != RCL_RET_TIMEOUT)
                {
                    if (consecutive_spin_errors < 255) consecutive_spin_errors++;
                    if (consecutive_spin_errors >= MAX_CONSECUTIVE_SPIN_ERRORS)
                    {
                        if (consecutive_connect_fails < 3) consecutive_connect_fails++;
                        fullStop();
                        state = AGENT_DISCONNECTED;
                    }
                }
                // Re-check command watchdog immediately after spin_some returns
                enforceCommandWatchdog(millis());
            }
            break;
        }
        case AGENT_DISCONNECTED:
            syslog(LOG_INFO, "%s agent disconnected %lu", __FUNCTION__, millis());
            fullStop();
            destroyEntities();
            state = WAITING_AGENT;
            last_ping_ms = millis();
            break;
        default:
            state = WAITING_AGENT;
            break;
    }
    runWifis();
    runOta();
#ifdef USE_STATUS_RGB_LED
    status_led.update(resolveRobotLedState(millis()), millis());
#endif
#ifdef WDT_TIMEOUT
    esp_task_wdt_reset();
#endif
#ifdef BOARD_LOOP // board specific loop
    BOARD_LOOP
#endif
}

void controlCallback(rcl_timer_t * timer, int64_t last_call_time) 
{
    RCLC_UNUSED(last_call_time);
    if (timer != NULL) 
    {
       last_control_cb_ms = millis();
       moveBase();
       publishData();
    }
}

void twistCallback(const void * msgin) 
{
    RCLC_UNUSED(msgin);
#ifndef USE_STATUS_RGB_LED
    digitalWrite(LED_PIN, !digitalRead(LED_PIN));
#endif

    prev_cmd_time = millis();
    if (state == AGENT_CONNECTED && imu_ready && mag_ready)
    {
        motion_enabled = true;
    }
}

bool createEntities()
{
    syslog(LOG_INFO, "%s %lu", __FUNCTION__, millis());
    entities = EntityInitFlags{};
    last_failed_step = 0;
    time_synced = false;
    consecutive_pub_errors = 0;
    consecutive_ping_errors = 0;
    consecutive_spin_errors = 0;
    last_pub_ok_ms = millis();

    // Ensure no stale velocity command or accumulated PID integral can execute on reconnect
    fullStop();
    prev_cmd_time = 0;
    last_control_cb_ms = millis();

    // Zero-initialize all RCL structures before (re)initialization
    support = {};
    node = rcl_get_zero_initialized_node();
    odom_publisher = rcl_get_zero_initialized_publisher();
    imu_publisher = rcl_get_zero_initialized_publisher();
#ifndef USE_FAKE_MAG
    mag_publisher = rcl_get_zero_initialized_publisher();
#endif
#if defined(BATTERY_PIN) || defined(USE_INA219)
    battery_publisher = rcl_get_zero_initialized_publisher();
#endif
#ifdef ECHO_PIN
    range_publisher = rcl_get_zero_initialized_publisher();
#endif
#if defined(USE_BMP280)
    pressure_publisher = rcl_get_zero_initialized_publisher();
    temperature_publisher = rcl_get_zero_initialized_publisher();
    humidity_publisher = rcl_get_zero_initialized_publisher();
#endif
    twist_subscriber = rcl_get_zero_initialized_subscription();
    control_timer = rcl_get_zero_initialized_timer();
    executor = rclc_executor_get_zero_initialized_executor();

    allocator = rcl_get_default_allocator();

    // 1. create init_options & support
    last_failed_step = 1;
    RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
    entities.support = true;

    // 2. create node
    last_failed_step = 2;
    RCCHECK(rclc_node_init_default(&node, NODE_NAME, "", &support));
    entities.node = true;

    // 3. create odometry publisher
    last_failed_step = 3;
    RCCHECK(rclc_publisher_init_default( 
        &odom_publisher, 
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(nav_msgs, msg, Odometry),
        TOPIC_PREFIX "odom/unfiltered"
    ));
    entities.odom_pub = true;

    // 4. create IMU publisher
    last_failed_step = 4;
    RCCHECK(rclc_publisher_init_default( 
        &imu_publisher, 
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
    // if we have magnetomter, use imu/data_raw for madgwick filter
#ifndef USE_FAKE_MAG
        TOPIC_PREFIX "imu/data_raw"
#else
        TOPIC_PREFIX "imu/data"
#endif
    ));
    entities.imu_pub = true;

#ifndef USE_FAKE_MAG
    last_failed_step = 5;
    RCCHECK(rclc_publisher_init_default(
        &mag_publisher,
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, MagneticField),
        TOPIC_PREFIX "imu/mag"
    ));
    entities.mag_pub = true;
#endif
#if defined(BATTERY_PIN) || defined(USE_INA219)
    // create battery publisher
    last_failed_step = 6;
    RCCHECK(rclc_publisher_init_default(
    &battery_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, BatteryState),
    TOPIC_PREFIX "battery"
    ));
    entities.battery_pub = true;
#endif
#ifdef ECHO_PIN
    // create range publisher
    last_failed_step = 7;
    RCCHECK(rclc_publisher_init_default(
    &range_publisher,
    &node,
    ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Range),
    TOPIC_PREFIX "sonar"
    ));
    entities.range_pub = true;
#endif
#if defined(USE_BMP280)
    if (env_present)
    {
        last_failed_step = 8;
        RCCHECK(rclc_publisher_init_default(
            &pressure_publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, FluidPressure),
            TOPIC_PREFIX "pressure"));
        entities.pressure_pub = true;
        RCCHECK(rclc_publisher_init_default(
            &temperature_publisher, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Temperature),
            TOPIC_PREFIX "temperature"));
        entities.temperature_pub = true;
        if (envHasHumidity())
        {
            RCCHECK(rclc_publisher_init_default(
                &humidity_publisher, &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, RelativeHumidity),
                TOPIC_PREFIX "humidity"));
            entities.humidity_pub = true;
        }
    }
#endif
    // 9. create twist command subscriber
    last_failed_step = 9;
    RCCHECK(rclc_subscription_init_default( 
        &twist_subscriber, 
        &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        TOPIC_PREFIX "cmd_vel"
    ));
    entities.twist_sub = true;

    // 10. synchronize time with the agent before starting control timer / publishing
    last_failed_step = 10;
    if (!syncTime())
    {
        return false;
    }

    // 11. create timer for actuating the motors at 50 Hz (1000/20)
    last_failed_step = 11;
    const unsigned int control_timeout = CONTROL_TIMER;
    RCCHECK(rclc_timer_init_default( 
        &control_timer, 
        &support,
        RCL_MS_TO_NS(control_timeout),
        (rcl_timer_callback_t) controlCallback
    ));
    entities.control_timer = true;

    // 12. create executor and attach handles
    last_failed_step = 12;
    RCCHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
    entities.executor = true;

    last_failed_step = 13;
    RCCHECK(rclc_executor_add_subscription(
        &executor, 
        &twist_subscriber, 
        &twist_msg, 
        &twistCallback, 
        ON_NEW_DATA
    ));

    last_failed_step = 14;
    RCCHECK(rclc_executor_add_timer(&executor, &control_timer));

    last_failed_step = 0;
    prev_odom_update = millis();
#ifndef USE_STATUS_RGB_LED
    digitalWrite(LED_PIN, HIGH);
#endif

    return true;
}

bool destroyEntities()
{
    syslog(LOG_INFO, "%s %lu", __FUNCTION__, millis());
    if (entities.support)
    {
        rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support.context);
        if (rmw_context != NULL)
        {
            (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0);
        }
    }

    if (entities.executor)
    {
        RCSOFTCHECK(rclc_executor_fini(&executor));
        entities.executor = false;
    }
    if (entities.control_timer)
    {
        RCSOFTCHECK(rcl_timer_fini(&control_timer));
        entities.control_timer = false;
    }
    if (entities.twist_sub && entities.node)
    {
        RCSOFTCHECK(rcl_subscription_fini(&twist_subscriber, &node));
        entities.twist_sub = false;
    }
#if defined(USE_BMP280)
    if (entities.humidity_pub && entities.node)
    {
        RCSOFTCHECK(rcl_publisher_fini(&humidity_publisher, &node));
        entities.humidity_pub = false;
    }
    if (entities.temperature_pub && entities.node)
    {
        RCSOFTCHECK(rcl_publisher_fini(&temperature_publisher, &node));
        entities.temperature_pub = false;
    }
    if (entities.pressure_pub && entities.node)
    {
        RCSOFTCHECK(rcl_publisher_fini(&pressure_publisher, &node));
        entities.pressure_pub = false;
    }
#endif
#ifdef ECHO_PIN
    if (entities.range_pub && entities.node)
    {
        RCSOFTCHECK(rcl_publisher_fini(&range_publisher, &node));
        entities.range_pub = false;
    }
#endif
#if defined(BATTERY_PIN) || defined(USE_INA219)
    if (entities.battery_pub && entities.node)
    {
        RCSOFTCHECK(rcl_publisher_fini(&battery_publisher, &node));
        entities.battery_pub = false;
    }
#endif
#ifndef USE_FAKE_MAG
    if (entities.mag_pub && entities.node)
    {
        RCSOFTCHECK(rcl_publisher_fini(&mag_publisher, &node));
        entities.mag_pub = false;
    }
#endif
    if (entities.imu_pub && entities.node)
    {
        RCSOFTCHECK(rcl_publisher_fini(&imu_publisher, &node));
        entities.imu_pub = false;
    }
    if (entities.odom_pub && entities.node)
    {
        RCSOFTCHECK(rcl_publisher_fini(&odom_publisher, &node));
        entities.odom_pub = false;
    }
    if (entities.node)
    {
        RCSOFTCHECK(rcl_node_fini(&node));
        entities.node = false;
    }
    if (entities.support)
    {
        RCSOFTCHECK(rclc_support_fini(&support));
        entities.support = false;
    }

    time_synced = false;
#ifndef USE_STATUS_RGB_LED
    digitalWrite(LED_PIN, LOW);
#endif
    
    return true;
}

void fullStop()
{
    motion_enabled = false;
    twist_msg.linear.x = 0.0;
    twist_msg.linear.y = 0.0;
    twist_msg.angular.z = 0.0;

    motor1_pid.reset();
    motor2_pid.reset();
    motor3_pid.reset();
    motor4_pid.reset();

    motor1_controller.brake();
    motor2_controller.brake();
    motor3_controller.brake();
    motor4_controller.brake();
}

void moveBase()
{
    // Always read current encoder speeds so odometry stays continuous even while braked
    float current_rpm1 = motor1_encoder.getRPM();
    float current_rpm2 = motor2_encoder.getRPM();
    float current_rpm3 = motor3_encoder.getRPM();
    float current_rpm4 = motor4_encoder.getRPM();

    // Hold safe braked state (without PID override) if no valid command, command timed out,
    // or an explicit zero-velocity stop command (0, 0, 0) was received
    if (!motion_enabled || ((millis() - prev_cmd_time) >= CMD_WATCHDOG_MS) || !hasNonZeroTwist())
    {
        fullStop();
#ifndef USE_STATUS_RGB_LED
        digitalWrite(LED_PIN, HIGH);
#endif
    }
    else
    {
        // get the required rpm for each motor based on required velocities, and base used
        Kinematics::rpm req_rpm = kinematics.getRPM(
            twist_msg.linear.x, 
            twist_msg.linear.y, 
            twist_msg.angular.z
        );

        // the required rpm is capped at -/+ MAX_RPM to prevent the PID from having too much error
        // the PWM value sent to the motor driver is the calculated PID based on required RPM vs measured RPM
        motor1_controller.spin(motor1_pid.compute(req_rpm.motor1, current_rpm1));
        motor2_controller.spin(motor2_pid.compute(req_rpm.motor2, current_rpm2));
        motor3_controller.spin(motor3_pid.compute(req_rpm.motor3, current_rpm3));
        motor4_controller.spin(motor4_pid.compute(req_rpm.motor4, current_rpm4));
    }

    Kinematics::velocities current_vel = kinematics.getVelocities(
        current_rpm1, 
        current_rpm2, 
        current_rpm3, 
        current_rpm4
    );

    unsigned long now = millis();
    float vel_dt = (now - prev_odom_update) / 1000.0;
    prev_odom_update = now;
    odometry.update(
        vel_dt, 
        current_vel.linear_x, 
        current_vel.linear_y, 
        current_vel.angular_z
    );
}

void publishData()
{
    static unsigned skip_dip = 0;
    odom_msg = odometry.getData();
    imu_msg = imu.getData();
#ifdef USE_FAKE_IMU
    imu_msg.angular_velocity.z = odom_msg.twist.twist.angular.z;
#endif
    mag_msg = mag.getData();
#ifdef MAG_BIAS
    const float mag_bias[3] = MAG_BIAS;
    mag_msg.magnetic_field.x -= mag_bias[0];
    mag_msg.magnetic_field.y -= mag_bias[1];
    mag_msg.magnetic_field.z -= mag_bias[2];
#endif

    struct timespec time_stamp = {0, 0};
    if (!getTimeChecked(&time_stamp))
    {
        if (consecutive_pub_errors < 255) consecutive_pub_errors++;
        return;
    }

    odom_msg.header.stamp.sec = time_stamp.tv_sec;
    odom_msg.header.stamp.nanosec = time_stamp.tv_nsec;

    imu_msg.header.stamp.sec = time_stamp.tv_sec;
    imu_msg.header.stamp.nanosec = time_stamp.tv_nsec;

#ifndef USE_FAKE_MAG
    mag_msg.header.stamp.sec = time_stamp.tv_sec;
    mag_msg.header.stamp.nanosec = time_stamp.tv_nsec;
#endif

    rcl_ret_t rc_imu = rcl_publish(&imu_publisher, &imu_msg, NULL);
#ifndef USE_FAKE_MAG
    RCSOFTCHECK(rcl_publish(&mag_publisher, &mag_msg, NULL));
#endif
    rcl_ret_t rc_odom = rcl_publish(&odom_publisher, &odom_msg, NULL);
    if (rc_imu == RCL_RET_OK && rc_odom == RCL_RET_OK)
    {
        consecutive_pub_errors = 0;
        consecutive_connect_fails = 0;
        last_pub_ok_ms = millis();
    }
    else if (consecutive_pub_errors < 255)
    {
        consecutive_pub_errors++;
    }
#if defined(BATTERY_PIN) || defined(USE_INA219)
    battery_msg = getBattery();
    battery_msg.header.stamp.sec = time_stamp.tv_sec;
    battery_msg.header.stamp.nanosec = time_stamp.tv_nsec;
#ifdef BATTERY_DIP
    if (!skip_dip && battery_msg.voltage > 1.0  && battery_msg.voltage < prev_voltage * BATTERY_DIP) {
        RCSOFTCHECK(rcl_publish(&battery_publisher, &battery_msg, NULL));
    syslog(LOG_WARNING, "%s voltage dip %.2f", __FUNCTION__, battery_msg.voltage);
        skip_dip = 5;
    }
    if (skip_dip) skip_dip--;
#endif
    battery_msg.voltage = prev_voltage = battery_msg.voltage * 0.01 + prev_voltage * 0.99;
    // PHASE 40 ms — keep /battery off the cycle /sonar and /pressure ride on.
    EXECUTE_EVERY_N_MS_PHASED(BATTERY_TIMER, 40, {
        getBatteryPercentage(&battery_msg);
        RCSOFTCHECK(rcl_publish(&battery_publisher, &battery_msg, NULL)) });
#endif
#ifdef ECHO_PIN
    EXECUTE_EVERY_N_MS(RANGE_TIMER, {
        range_msg = getRange();
        range_msg.header.stamp.sec = time_stamp.tv_sec;
        range_msg.header.stamp.nanosec = time_stamp.tv_nsec;
        RCSOFTCHECK(rcl_publish(&range_publisher, &range_msg, NULL)) });
#endif
#if defined(USE_BMP280)
    // PHASE 60 ms — the barometer's 1 Hz burst lands between the /sonar (≈20 ms)
    // and /battery (40 ms) cycles, not on top of them.
    if (env_present)
        EXECUTE_EVERY_N_MS_PHASED(ENV_TIMER, 60, {
            EnvData e = readEnv();
            if (e.valid)
            {
                pressure_msg.header.stamp.sec = time_stamp.tv_sec;
                pressure_msg.header.stamp.nanosec = time_stamp.tv_nsec;
                pressure_msg.fluid_pressure = e.pressure;
                temperature_msg.header.stamp = pressure_msg.header.stamp;
                temperature_msg.temperature = e.temperature;
                RCSOFTCHECK(rcl_publish(&pressure_publisher, &pressure_msg, NULL));
                RCSOFTCHECK(rcl_publish(&temperature_publisher, &temperature_msg, NULL));
                if (envHasHumidity())
                {
                    humidity_msg.header.stamp = pressure_msg.header.stamp;
                    humidity_msg.relative_humidity = e.humidity;
                    RCSOFTCHECK(rcl_publish(&humidity_publisher, &humidity_msg, NULL));
                }
            }
        });
#endif
}

bool syncTime()
{
    const int timeout_ms = 300;
    const int max_attempts = 3;

    for (int attempt = 0; attempt < max_attempts; attempt++)
    {
        if (RMW_RET_OK == rmw_uros_sync_session(timeout_ms) && rmw_uros_epoch_synchronized())
        {
#if (_POSIX_TIMERS > 0)
            int64_t time_ns = rmw_uros_epoch_nanos();
            if (time_ns > 0)
            {
                timespec tp;
                tp.tv_sec = time_ns / 1000000000;
                tp.tv_nsec = time_ns % 1000000000;
                if (clock_settime(CLOCK_REALTIME, &tp) == 0)
                {
                    time_synced = true;
                    return true;
                }
            }
#else
            unsigned long long ros_time_ms = rmw_uros_epoch_millis();
            if (ros_time_ms > 0)
            {
                time_offset = ros_time_ms - millis();
                time_synced = true;
                return true;
            }
#endif
        }
    }
    time_synced = false;
    return false;
}

bool getTimeChecked(struct timespec *tp)
{
    if (tp == NULL || !time_synced)
    {
        return false;
    }
    tp->tv_sec = 0;
    tp->tv_nsec = 0;
#if (_POSIX_TIMERS > 0)
    if (clock_gettime(CLOCK_REALTIME, tp) != 0)
    {
        return false;
    }
    return (tp->tv_sec > 0 && tp->tv_nsec >= 0 && tp->tv_nsec < 1000000000L);
#else
    unsigned long long now = millis() + time_offset;
    tp->tv_sec = now / 1000;
    tp->tv_nsec = (now % 1000) * 1000000;
    return (tp->tv_sec > 0);
#endif
}

struct timespec getTime()
{
    struct timespec tp = {0, 0};
    (void)getTimeChecked(&tp);
    return tp;
}

void rclErrorLoop() 
{
    while(true)
    {
        flashLED(2); // flash 2 times
        runOta();
    }
}

void flashLED(int n_times)
{
#ifndef USE_STATUS_RGB_LED
    for(int i=0; i<n_times; i++)
    {
        digitalWrite(LED_PIN, HIGH);
        delay(150);
        digitalWrite(LED_PIN, LOW);
        delay(150);
    }
    delay(1000);
#else
    (void)n_times;
#endif
}
