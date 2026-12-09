#include <stdio.h>
#include <string.h>
#include <math.h>
#include <stdlib.h>
#include <unistd.h>
#include <sys/socket.h>
#include <netinet/in.h>
#include <arpa/inet.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/event_groups.h"
#include "freertos/semphr.h"
#include "esp_system.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_log.h"
#include "nvs_flash.h"
#include "esp_timer.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "driver/i2c.h"

#include "vl53l5cx_api.h"

#include <rcl/rcl.h>
#include <rcl/error_handling.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

#include <std_msgs/msg/string.h>
#include <std_msgs/msg/int32.h>

#define TAG "BULLDOZER_MICROROS"

// ==========================================
// === Router & micro-ROS Settings ==========
// ==========================================
#define TARGET_SSID         "Project"
#define TARGET_PASS         "formula1"
#define AGENT_IP            "10.42.0.1"
#define AGENT_PORT          "8888"

// ==========================================
// === VL53L5CX ToF & Hard-Stop Settings ====
// ==========================================
#define TOF_I2C_PORT        I2C_NUM_0
#define TOF_SDA_PIN         GPIO_NUM_25   // Red wire
#define TOF_SCL_PIN         GPIO_NUM_32   // White wire
#define TOF_I2C_FREQ_HZ     400000

#define TOF_CREEP_MARGIN_MM 100           // Auto-creep within LIMIT + 100 mm
#define TOF_HYSTERESIS_MM   15            // Re-enable forward once > LIMIT + 15 mm
#define TOF_DEBOUNCE_FRAMES 2             // Consecutive frames <= LIMIT to trigger

static VL53L5CX_Configuration tof_dev;
static VL53L5CX_ResultsData   tof_results;
static volatile int16_t       latest_front_dist_mm  = -1;   // -1 = sensor not ready
static volatile int16_t       forward_stop_limit_mm = 0;    // 0 = disabled
static volatile bool          forward_blocked       = false;

// ==========================================
// === Hardware Pinout Configuration ========
// ==========================================
#define MOTOR_L_IN1         GPIO_NUM_23
#define MOTOR_L_IN2         GPIO_NUM_22
#define MOTOR_R_IN3         GPIO_NUM_21
#define MOTOR_R_IN4         GPIO_NUM_19

#define CAM_SERVO_PIN       GPIO_NUM_4
#define ARM_L_SERVO_PIN     GPIO_NUM_18
#define ARM_R_SERVO_PIN     GPIO_NUM_5
#define CUP_SERVO_PIN       GPIO_NUM_17
#define CLAW_SERVO_PIN      GPIO_NUM_16

#define CH_SERVO_CAM        LEDC_CHANNEL_0
#define CH_SERVO_ARM_L      LEDC_CHANNEL_1
#define CH_SERVO_ARM_R      LEDC_CHANNEL_2
#define CH_SERVO_CUP        LEDC_CHANNEL_3
#define CH_SERVO_CLAW       LEDC_CHANNEL_4

#define CH_MOT_L_IN1        LEDC_CHANNEL_5
#define CH_MOT_L_IN2        LEDC_CHANNEL_6
#define CH_MOT_R_IN3        LEDC_CHANNEL_7

#define SERVO_TIMER         LEDC_TIMER_0
#define MOTOR_TIMER         LEDC_TIMER_1

#define SERVO_FREQ_HZ       50
#define SERVO_DUTY_RES      LEDC_TIMER_14_BIT

// Lower PWM frequency (200 Hz) improves low-speed torque on DC gearmotors
#define MOTOR_FREQ_HZ       200
#define MOTOR_DUTY_RES      LEDC_TIMER_8_BIT
#define MOTOR_MAX_DUTY      255

// 3-Gear & Pulsed Creep Tuning
#define DUTY_GEAR1_PCT      155           // Gear 1 (~61%)
#define DUTY_GEAR2_PCT      255           // Gear 2 (100%)
#define CREEP_DUTY_THRESH   120           // Incoming duty <= 120 activates Gear 3 creep

#define CREEP_PULSE_DUTY    155           // Straight pulse strength (raise to ~170 if it stalls)
#define CREEP_SPIN_DUTY     180           // Skid-steer turn pulse strength
#define CREEP_ON_MS         65            // Pulse ON duration (lower = smaller steps)
#define CREEP_OFF_MS        135           // Active-brake pause between pulses
#define BRAKE_HOLD_MS       100           // Active-brake duration on every stop

#define DRIVE_TIMEOUT_US    160000

static int current_drive_duty = DUTY_GEAR2_PCT;
static bool creep_gear_locked = false;

static SemaphoreHandle_t motor_mutex = NULL;
static int64_t last_drive_cmd_time   = 0;
static bool    motors_active         = false;
static bool    moving_forward        = false;

// Pulsed creep & active brake state
static bool    creep_driving         = false;
static int     creep_target_l        = 0;
static int     creep_target_r        = 0;
static bool    creep_in_pulse        = false;
static int64_t creep_phase_start_us  = 0;

static bool    braking_active        = false;
static int64_t brake_end_time_us     = 0;

typedef struct {
    float arm_l_down;
    float arm_l_up;
    float arm_r_down;
    float arm_r_up;
} arm_calib_t;

static arm_calib_t arm_cal = {
    .arm_l_down = 138.0f,
    .arm_l_up   = 42.0f,
    .arm_r_down = 34.0f,
    .arm_r_up   = 122.0f
};

typedef struct {
    float target;
    float current;
    float max_step;
} servo_channel_state_t;

#define PHONE_TILT_DEFAULT_DEG 30.0f   // boot angle; keep in sync with config/approach.json phone.tilt_deg
static servo_channel_state_t servo_cam   = { .target = PHONE_TILT_DEFAULT_DEG, .current = PHONE_TILT_DEFAULT_DEG, .max_step = 32.0f };
static servo_channel_state_t servo_arm_l = { .target = 99.6f,  .current = 99.6f,  .max_step = 7.5f };
static servo_channel_state_t servo_arm_r = { .target = 69.2f,  .current = 69.2f,  .max_step = 7.5f };
static servo_channel_state_t servo_cup   = { .target = 90.0f,  .current = 90.0f,  .max_step = 10.0f };
static servo_channel_state_t servo_claw  = { .target = 90.0f,  .current = 90.0f,  .max_step = 10.0f };

static float intent_cam          = PHONE_TILT_DEFAULT_DEG;
static float intent_cup          = 90.0f;
static float intent_claw         = 90.0f;
static float current_arm_percent = 40.0f;

static int64_t cam_clearance_ready_time = 1;
static portMUX_TYPE angle_mux = portMUX_INITIALIZER_UNLOCKED;

static EventGroupHandle_t wifi_event_group;
#define WIFI_CONNECTED_BIT BIT0

static inline uint32_t angle_to_ticks(float angle) {
    if (angle < 0.0f)   angle = 0.0f;
    if (angle > 180.0f) angle = 180.0f;
    float pulse_us = 500.0f + (angle / 180.0f) * 2000.0f;
    return (uint32_t)(pulse_us / 1.2207f);
}

static void apply_raw_servo(ledc_channel_t ch, float angle) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, ch, angle_to_ticks(angle));
    ledc_update_duty(LEDC_LOW_SPEED_MODE, ch);
}

// ============================================================
// === Low-Level Motor PWM, Coast & Active Brake ==============
// ============================================================
static void apply_motor_pwm_raw(int left_pwm, int right_pwm) {
    if (left_pwm > 255) left_pwm = 255;
    if (left_pwm < -255) left_pwm = -255;
    if (right_pwm > 255) right_pwm = 255;
    if (right_pwm < -255) right_pwm = -255;

    if (left_pwm >= 0) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN1, left_pwm);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN2, 0);
    } else {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN1, 0);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN2, -left_pwm);
    }

    if (right_pwm == 0) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_R_IN3, 0);
        gpio_set_level(MOTOR_R_IN4, 0);
    } else if (right_pwm > 0) {
        ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_R_IN3, right_pwm);
        gpio_set_level(MOTOR_R_IN4, 0);
    } else {
        int inverted_pwm = 255 - (-right_pwm);
        ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_R_IN3, inverted_pwm);
        gpio_set_level(MOTOR_R_IN4, 1);
    }

    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN1);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN2);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_MOT_R_IN3);
}

static void apply_motor_coast_raw(void) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN1, 0);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN2, 0);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_R_IN3, 0);
    gpio_set_level(MOTOR_R_IN4, 0);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN1);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN2);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_MOT_R_IN3);
}

// Active electromagnetic brake: both H-bridge inputs HIGH on each track
static void apply_motor_brake_raw(void) {
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN1, 255);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN2, 255);
    ledc_set_duty(LEDC_LOW_SPEED_MODE, CH_MOT_R_IN3, 255);
    gpio_set_level(MOTOR_R_IN4, 1);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN1);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_MOT_L_IN2);
    ledc_update_duty(LEDC_LOW_SPEED_MODE, CH_MOT_R_IN3);
}

static void engage_active_brake_locked(int64_t now_us) {
    bool was_moving = motors_active;
    motors_active  = false;
    moving_forward = false;
    creep_driving  = false;
    creep_target_l = 0;
    creep_target_r = 0;

    if (was_moving) {
        apply_motor_brake_raw();
        braking_active    = true;
        brake_end_time_us = now_us + (int64_t)BRAKE_HOLD_MS * 1000;
    } else if (!braking_active) {
        apply_motor_coast_raw();
    }
}

static void drive_stop(void) {
    xSemaphoreTake(motor_mutex, portMAX_DELAY);
    engage_active_brake_locked(esp_timer_get_time());
    xSemaphoreGive(motor_mutex);
}

static void handle_drive_action(char *action_str) {
    if (action_str == NULL || strlen(action_str) == 0) return;

    // Configure hardware forward stop limit: "LIMIT:50" or "LIMIT:0" (off)
    if (strncmp(action_str, "LIMIT:", 6) == 0) {
        int lim = atoi(action_str + 6);
        if (lim < 0) lim = 0;
        if (lim > 2000) lim = 2000;
        forward_stop_limit_mm = (int16_t)lim;
        if (lim == 0) {
            forward_blocked = false;
        }
        ESP_LOGI(TAG, "TOF forward hard-stop limit set to: %d mm", lim);
        return;
    }

    // Explicit gear switch: "GEAR:1", "GEAR:2", "GEAR:3" (Creep)
    if (strncmp(action_str, "GEAR:", 5) == 0) {
        int gear = atoi(action_str + 5);
        xSemaphoreTake(motor_mutex, portMAX_DELAY);
        if (gear == 3) {
            creep_gear_locked = true;
            ESP_LOGI(TAG, "Gear 3 (CREEP) enabled");
        } else if (gear == 1) {
            creep_gear_locked = false;
            current_drive_duty = DUTY_GEAR1_PCT;
            ESP_LOGI(TAG, "Gear 1 (61%%) enabled");
        } else if (gear == 2) {
            creep_gear_locked = false;
            current_drive_duty = DUTY_GEAR2_PCT;
            ESP_LOGI(TAG, "Gear 2 (100%%) enabled");
        }
        xSemaphoreGive(motor_mutex);
        return;
    }

    if (strcmp(action_str, "STOP") == 0) {
        drive_stop();
        return;
    }

    int duty = current_drive_duty;
    bool duty_explicit_creep = false;

    char *colon_ptr = strchr(action_str, ':');
    if (colon_ptr != NULL) {
        *colon_ptr = '\0';
        int parsed_duty = atoi(colon_ptr + 1);
        if (parsed_duty > 0 && parsed_duty <= 255) {
            duty = parsed_duty;
            current_drive_duty = parsed_duty;
            if (parsed_duty <= CREEP_DUTY_THRESH) {
                duty_explicit_creep = true;
            }
        }
    }

    char *cmd = action_str;
    bool is_fwd_cmd = (strcmp(cmd, "FORWARD") == 0 ||
                       strcmp(cmd, "FWD_LEFT") == 0 ||
                       strcmp(cmd, "FWD_RIGHT") == 0);
    bool is_turn_cmd = (strcmp(cmd, "SPIN_LEFT") == 0 ||
                        strcmp(cmd, "SPIN_RIGHT") == 0 ||
                        strcmp(cmd, "FWD_LEFT") == 0 ||
                        strcmp(cmd, "FWD_RIGHT") == 0 ||
                        strcmp(cmd, "REV_LEFT") == 0 ||
                        strcmp(cmd, "REV_RIGHT") == 0);

    // Direction signs: left/right in {-1, 0, +1}
    int dir_l = 0, dir_r = 0;
    if      (strcmp(cmd, "FORWARD") == 0)    { dir_l =  1; dir_r = -1; }
    else if (strcmp(cmd, "REVERSE") == 0)    { dir_l = -1; dir_r =  1; }
    else if (strcmp(cmd, "SPIN_LEFT") == 0)  { dir_l =  1; dir_r =  1; }
    else if (strcmp(cmd, "SPIN_RIGHT") == 0) { dir_l = -1; dir_r = -1; }
    else if (strcmp(cmd, "FWD_LEFT") == 0)   { dir_l =  1; dir_r =  0; }
    else if (strcmp(cmd, "FWD_RIGHT") == 0)  { dir_l =  0; dir_r = -1; }
    else if (strcmp(cmd, "REV_LEFT") == 0)   { dir_l = -1; dir_r =  0; }
    else if (strcmp(cmd, "REV_RIGHT") == 0)  { dir_l =  0; dir_r =  1; }
    else return;

    int16_t lim  = forward_stop_limit_mm;
    int16_t dist = latest_front_dist_mm;
    bool in_tof_creep = (is_fwd_cmd && lim > 0 && dist > 0 && dist <= (lim + TOF_CREEP_MARGIN_MM));

    xSemaphoreTake(motor_mutex, portMAX_DELAY);
    int64_t now = esp_timer_get_time();

    if (is_fwd_cmd && forward_blocked) {
        engage_active_brake_locked(now);
        xSemaphoreGive(motor_mutex);
        return;
    }

    bool use_creep = creep_gear_locked || duty_explicit_creep || in_tof_creep;
    last_drive_cmd_time = now;
    moving_forward      = is_fwd_cmd;
    motors_active       = true;
    braking_active      = false;

    if (use_creep) {
        int pulse_duty = is_turn_cmd ? CREEP_SPIN_DUTY : CREEP_PULSE_DUTY;
        int target_l   = dir_l * pulse_duty;
        int target_r   = dir_r * pulse_duty;

        // Start a fresh pulse immediately on first press or direction change
        if (!creep_driving || target_l != creep_target_l || target_r != creep_target_r) {
            creep_driving        = true;
            creep_target_l       = target_l;
            creep_target_r       = target_r;
            creep_in_pulse       = true;
            creep_phase_start_us = now;
            apply_motor_pwm_raw(creep_target_l, creep_target_r);
            ESP_LOGI(TAG, "CREEP: %s | PULSE_DUTY: %d", cmd, pulse_duty);
        }
    } else {
        creep_driving = false;
        apply_motor_pwm_raw(dir_l * duty, dir_r * duty);
        ESP_LOGI(TAG, "CMD: %s | DUTY: %d", cmd, duty);
    }

    xSemaphoreGive(motor_mutex);
}

// ============================================================
// === Piecewise Smooth Linear Interpolation Functions ========
// ============================================================
static inline float lerp(float a, float b, float t) {
    return a + t * (b - a);
}

static inline bool is_cam_in_lenient_zone(float cam_deg) {
    return ((cam_deg >= 0.0f && cam_deg <= 35.0f) || (cam_deg >= 160.0f && cam_deg <= 180.0f));
}

static float calc_smooth_claw_max(float arm_pct, float cam_deg) {
    float max_c;
    if (arm_pct <= 45.0f) max_c = 180.0f;
    else if (arm_pct <= 55.0f) max_c = lerp(180.0f, 156.0f, (arm_pct - 45.0f) / (55.0f - 45.0f));
    else if (arm_pct <= 60.0f) max_c = lerp(156.0f, 151.0f, (arm_pct - 55.0f) / (60.0f - 55.0f));
    else if (arm_pct <= 70.0f) max_c = lerp(151.0f, 135.0f, (arm_pct - 60.0f) / (70.0f - 60.0f));
    else if (arm_pct <= 80.0f) max_c = lerp(135.0f, 120.0f, (arm_pct - 70.0f) / (80.0f - 70.0f));
    else if (arm_pct <= 90.0f) max_c = lerp(120.0f, 100.0f, (arm_pct - 80.0f) / (90.0f - 80.0f));
    else if (arm_pct <= 100.0f) max_c = lerp(100.0f, 90.0f, (arm_pct - 90.0f) / (100.0f - 90.0f));
    else max_c = 90.0f;

    if (is_cam_in_lenient_zone(cam_deg)) {
        max_c += (180.0f - max_c) * 0.25f;
    }
    return max_c;
}

static float calc_smooth_cup_min(float arm_pct, float cam_deg) {
    float min_c;
    if (arm_pct <= 70.0f) min_c = 0.0f;
    else if (arm_pct <= 80.0f) min_c = lerp(15.0f, 30.0f, (arm_pct - 70.0f) / 10.0f);
    else if (arm_pct <= 90.0f) min_c = lerp(30.0f, 55.0f, (arm_pct - 80.0f) / 10.0f);
    else if (arm_pct <= 100.0f) min_c = lerp(55.0f, 60.0f, (arm_pct - 90.0f) / 10.0f);
    else min_c = 60.0f;

    if (is_cam_in_lenient_zone(cam_deg)) {
        min_c *= 0.75f;
    }
    return min_c;
}

static void calc_smooth_phone_intervals(float arm_pct, float *low_max, float *high_min) {
    if (arm_pct <= 70.0f) {
        *low_max = 180.0f;
        *high_min = 0.0f;
    } else if (arm_pct <= 80.0f) {
        float t = (arm_pct - 70.0f) / 10.0f;
        *low_max = lerp(115.0f, 100.0f, t);
        *high_min = 145.0f;
    } else if (arm_pct <= 90.0f) {
        float t = (arm_pct - 80.0f) / 10.0f;
        *low_max = lerp(100.0f, 95.0f, t);
        *high_min = 145.0f;
    } else {
        float t = (arm_pct - 90.0f) / 10.0f;
        if (t > 1.0f) t = 1.0f;
        *low_max = lerp(95.0f, 70.0f, t);
        *high_min = lerp(145.0f, 160.0f, t);
    }
}

static void govern_joint_limits_smooth(int64_t now_us) {
    float arm = current_arm_percent;
    float cam = servo_cam.current;

    float min_cup = calc_smooth_cup_min(arm, cam);
    servo_cup.target = (intent_cup < min_cup) ? min_cup : intent_cup;

    float max_claw = calc_smooth_claw_max(arm, cam);
    servo_claw.target = (intent_claw > max_claw) ? max_claw : intent_claw;

    float low_max, high_min;
    calc_smooth_phone_intervals(arm, &low_max, &high_min);

    if (arm <= 70.0f) {
        if (cam_clearance_ready_time == 0) {
            cam_clearance_ready_time = now_us + 1000000;
        } else if (now_us >= cam_clearance_ready_time) {
            servo_cam.target = intent_cam;
        } else {
            servo_cam.target = intent_cam;
        }
    } else {
        cam_clearance_ready_time = 0;
        bool in_lower = (servo_cam.current <= low_max);
        bool in_upper = (servo_cam.current >= high_min);

        if (in_lower) {
            servo_cam.target = (intent_cam > low_max) ? low_max : intent_cam;
        } else if (in_upper) {
            servo_cam.target = (intent_cam < high_min) ? high_min : intent_cam;
        } else {
            servo_cam.target = intent_cam;
        }
    }
}

static void servo_smoothing_task(void *pvParameters) {
    while (1) {
        int64_t now = esp_timer_get_time();
        taskENTER_CRITICAL(&angle_mux);

        govern_joint_limits_smooth(now);

        if (fabsf(servo_cam.current - servo_cam.target) > 0.1f) {
            float delta = servo_cam.target - servo_cam.current;
            servo_cam.current += (fabsf(delta) <= servo_cam.max_step) ? delta : ((delta > 0) ? servo_cam.max_step : -servo_cam.max_step);
            apply_raw_servo(CH_SERVO_CAM, servo_cam.current);
        }

        if (fabsf(servo_arm_l.current - servo_arm_l.target) > 0.1f) {
            float delta = servo_arm_l.target - servo_arm_l.current;
            servo_arm_l.current += (fabsf(delta) <= servo_arm_l.max_step) ? delta : ((delta > 0) ? servo_arm_l.max_step : -servo_arm_l.max_step);
            apply_raw_servo(CH_SERVO_ARM_L, servo_arm_l.current);
        }

        if (fabsf(servo_arm_r.current - servo_arm_r.target) > 0.1f) {
            float delta = servo_arm_r.target - servo_arm_r.current;
            servo_arm_r.current += (fabsf(delta) <= servo_arm_r.max_step) ? delta : ((delta > 0) ? servo_arm_r.max_step : -servo_arm_r.max_step);
            apply_raw_servo(CH_SERVO_ARM_R, servo_arm_r.current);
        }

        if (fabsf(servo_cup.current - servo_cup.target) > 0.1f) {
            float delta = servo_cup.target - servo_cup.current;
            servo_cup.current += (fabsf(delta) <= servo_cup.max_step) ? delta : ((delta > 0) ? servo_cup.max_step : -servo_cup.max_step);
            apply_raw_servo(CH_SERVO_CUP, servo_cup.current);
        }

        if (fabsf(servo_claw.current - servo_claw.target) > 0.1f) {
            float delta = servo_claw.target - servo_claw.current;
            servo_claw.current += (fabsf(delta) <= servo_claw.max_step) ? delta : ((delta > 0) ? servo_claw.max_step : -servo_claw.max_step);
            apply_raw_servo(CH_SERVO_CLAW, servo_claw.current);
        }

        taskEXIT_CRITICAL(&angle_mux);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

static bool check_and_apply_arm_percent(float target_pct) {
    if (target_pct < 0.0f)   target_pct = 0.0f;
    if (target_pct > 100.0f) target_pct = 100.0f;

    taskENTER_CRITICAL(&angle_mux);
    float cur_cam = servo_cam.current;

    if (cur_cam >= 115.0f && cur_cam <= 145.0f) {
        if (target_pct > 70.0f) {
            target_pct = 70.0f;
        }
    }

    if (target_pct > 70.0f) {
        float low_max, high_min;
        calc_smooth_phone_intervals(target_pct, &low_max, &high_min);
        if (cur_cam > low_max && cur_cam < high_min) {
            target_pct = 70.0f;
        }
    }

    current_arm_percent = target_pct;
    float p = current_arm_percent / 100.0f;
    servo_arm_l.target = arm_cal.arm_l_down - p * (arm_cal.arm_l_down - arm_cal.arm_l_up);
    servo_arm_r.target = arm_cal.arm_r_down + p * (arm_cal.arm_r_up - arm_cal.arm_r_down);

    taskEXIT_CRITICAL(&angle_mux);
    return true;
}

static bool check_and_apply_cam_intent(float target_deg) {
    if (target_deg < 0.0f)   target_deg = 0.0f;
    if (target_deg > 180.0f) target_deg = 180.0f;

    taskENTER_CRITICAL(&angle_mux);
    float arm = current_arm_percent;
    float cur_cam = servo_cam.current;

    if (arm > 70.0f) {
        float low_max, high_min;
        calc_smooth_phone_intervals(arm, &low_max, &high_min);

        bool in_lower = (cur_cam <= low_max);
        if (in_lower) {
            if (target_deg > low_max) target_deg = low_max;
        } else {
            if (target_deg < high_min) target_deg = high_min;
        }
    }

    intent_cam = target_deg;
    servo_cam.target = target_deg;

    taskEXIT_CRITICAL(&angle_mux);
    return true;
}

static void init_actuators(void) {
    motor_mutex = xSemaphoreCreateMutex();
    configASSERT(motor_mutex != NULL);

    ledc_timer_config_t servo_t = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_num        = SERVO_TIMER,
        .duty_resolution  = SERVO_DUTY_RES,
        .freq_hz          = SERVO_FREQ_HZ,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&servo_t));

    ledc_timer_config_t motor_t = {
        .speed_mode       = LEDC_LOW_SPEED_MODE,
        .timer_num        = MOTOR_TIMER,
        .duty_resolution  = MOTOR_DUTY_RES,
        .freq_hz          = MOTOR_FREQ_HZ,
        .clk_cfg          = LEDC_AUTO_CLK
    };
    ESP_ERROR_CHECK(ledc_timer_config(&motor_t));

    float start_arm_l = arm_cal.arm_l_down - 0.40f * (arm_cal.arm_l_down - arm_cal.arm_l_up);
    float start_arm_r = arm_cal.arm_r_down + 0.40f * (arm_cal.arm_r_up - arm_cal.arm_r_down);

    ledc_channel_config_t servos[] = {
        { .gpio_num = CAM_SERVO_PIN,   .channel = CH_SERVO_CAM,   .duty = angle_to_ticks(PHONE_TILT_DEFAULT_DEG) },
        { .gpio_num = ARM_L_SERVO_PIN, .channel = CH_SERVO_ARM_L, .duty = angle_to_ticks(start_arm_l) },
        { .gpio_num = ARM_R_SERVO_PIN, .channel = CH_SERVO_ARM_R, .duty = angle_to_ticks(start_arm_r) },
        { .gpio_num = CUP_SERVO_PIN,   .channel = CH_SERVO_CUP,   .duty = angle_to_ticks(90.0f) },
        { .gpio_num = CLAW_SERVO_PIN,  .channel = CH_SERVO_CLAW,  .duty = angle_to_ticks(90.0f) },
    };

    for (int i = 0; i < 5; i++) {
        servos[i].speed_mode = LEDC_LOW_SPEED_MODE;
        servos[i].timer_sel  = SERVO_TIMER;
        servos[i].intr_type  = LEDC_INTR_DISABLE;
        servos[i].hpoint     = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&servos[i]));
    }

    ledc_channel_config_t motors[] = {
        { .gpio_num = MOTOR_L_IN1, .channel = CH_MOT_L_IN1 },
        { .gpio_num = MOTOR_L_IN2, .channel = CH_MOT_L_IN2 },
        { .gpio_num = MOTOR_R_IN3, .channel = CH_MOT_R_IN3 }
    };
    for (int i = 0; i < 3; i++) {
        motors[i].speed_mode = LEDC_LOW_SPEED_MODE;
        motors[i].timer_sel  = MOTOR_TIMER;
        motors[i].intr_type  = LEDC_INTR_DISABLE;
        motors[i].duty       = 0;
        motors[i].hpoint     = 0;
        ESP_ERROR_CHECK(ledc_channel_config(&motors[i]));
    }

    gpio_config_t io_conf = {
        .pin_bit_mask = (1ULL << MOTOR_R_IN4),
        .mode = GPIO_MODE_OUTPUT,
        .pull_down_en = 0,
        .pull_up_en = 0,
        .intr_type = GPIO_INTR_DISABLE
    };
    gpio_config(&io_conf);
    gpio_set_level(MOTOR_R_IN4, 0);

    apply_raw_servo(CH_SERVO_CAM, PHONE_TILT_DEFAULT_DEG);
    apply_raw_servo(CH_SERVO_ARM_L, start_arm_l);
    apply_raw_servo(CH_SERVO_ARM_R, start_arm_r);
    apply_raw_servo(CH_SERVO_CUP, 90.0f);
    apply_raw_servo(CH_SERVO_CLAW, 90.0f);
}

// ============================================================
// === VL53L5CX ToF Ranging & Hard-Stop Reflex Task ===========
// ============================================================
static int16_t get_front_distance_mm(const VL53L5CX_ResultsData *res) {
    int16_t min1 = 4000, min2 = 4000;

    // Center crop: rows 1..4 (skip bottom floor rows), cols 2..5 (middle 4)
    for (int r = 1; r <= 4; r++) {
        for (int c = 2; c <= 5; c++) {
            int idx = (r * 8 + c) * VL53L5CX_NB_TARGET_PER_ZONE;
            uint8_t st = res->target_status[idx];
            int16_t d  = res->distance_mm[idx];

            if ((st == 5 || st == 9) && d > 15) {
                if (d < min1) {
                    min2 = min1;
                    min1 = d;
                } else if (d < min2) {
                    min2 = d;
                }
            }
        }
    }
    return min2;
}

static void tof_task(void *pvParameters) {
    i2c_config_t i2c_conf = {
        .mode = I2C_MODE_MASTER,
        .sda_io_num = TOF_SDA_PIN,
        .scl_io_num = TOF_SCL_PIN,
        .sda_pullup_en = GPIO_PULLUP_ENABLE,
        .scl_pullup_en = GPIO_PULLUP_ENABLE,
        .master.clk_speed = TOF_I2C_FREQ_HZ,
    };

    if (i2c_param_config(TOF_I2C_PORT, &i2c_conf) != ESP_OK ||
        i2c_driver_install(TOF_I2C_PORT, i2c_conf.mode, 0, 0, 0) != ESP_OK) {
        ESP_LOGE(TAG, "VL53L5CX I2C init failed; disabling ToF task");
        vTaskDelete(NULL);
        return;
    }

    tof_dev.platform.address = VL53L5CX_DEFAULT_I2C_ADDRESS;
    tof_dev.platform.port    = TOF_I2C_PORT;

    uint8_t isAlive = 0;
    if (vl53l5cx_is_alive(&tof_dev, &isAlive) != 0 || !isAlive) {
        ESP_LOGW(TAG, "VL53L5CX not detected on I2C (SDA=%d, SCL=%d); continuing without ToF",
                 TOF_SDA_PIN, TOF_SCL_PIN);
        vTaskDelete(NULL);
        return;
    }

    ESP_LOGI(TAG, "VL53L5CX detected. Uploading firmware (~2s)...");
    if (vl53l5cx_init(&tof_dev) != 0) {
        ESP_LOGE(TAG, "VL53L5CX ULD init failed");
        vTaskDelete(NULL);
        return;
    }

    uint8_t status = vl53l5cx_set_resolution(&tof_dev, VL53L5CX_RESOLUTION_8X8);
    status |= vl53l5cx_set_ranging_frequency_hz(&tof_dev, 10);
    if (status != 0) {
        ESP_LOGE(TAG, "VL53L5CX config failed (status=%u)", status);
        vTaskDelete(NULL);
        return;
    }

    vl53l5cx_start_ranging(&tof_dev);
    ESP_LOGI(TAG, "VL53L5CX 8x8 @ 10Hz active.");

    int close_hits = 0;
    while (1) {
        uint8_t isReady = 0;
        if (vl53l5cx_check_data_ready(&tof_dev, &isReady) == 0 && isReady) {
            if (vl53l5cx_get_ranging_data(&tof_dev, &tof_results) == 0) {
                int16_t dist = get_front_distance_mm(&tof_results);
                latest_front_dist_mm = dist;

                int16_t lim = forward_stop_limit_mm;
                if (lim <= 0) {
                    close_hits = 0;
                    forward_blocked = false;
                } else if (dist <= lim) {
                    if (++close_hits >= TOF_DEBOUNCE_FRAMES) {
                        if (!forward_blocked) {
                            ESP_LOGW(TAG, "HARD STOP triggered: %d mm <= %d mm", dist, lim);
                        }
                        forward_blocked = true;
                    }
                } else if (dist > lim + TOF_HYSTERESIS_MM) {
                    close_hits = 0;
                    if (forward_blocked) {
                        ESP_LOGI(TAG, "Hard stop cleared: %d mm", dist);
                    }
                    forward_blocked = false;
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(20));
    }
}

// ----------------------------------------------------
// DRIVE CALLBACK: /bulldozer/drive_cmd
// ----------------------------------------------------
void drive_callback(const void * msgin) {
    const std_msgs__msg__String * msg = (const std_msgs__msg__String *)msgin;
    if (!msg || !msg->data.data) return;

    char buf[32];
    strncpy(buf, msg->data.data, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = '\0';

    handle_drive_action(buf);
}

// ----------------------------------------------------
// ARM / MANIPULATOR CALLBACK: /bulldozer/arm_cmd
// ----------------------------------------------------
// Parses "<PREFIX><number>" (e.g. "ARM:40.5"). Returns true and the value if well formed.
static bool parse_abs_arg(const char *cmd, const char *prefix, float *value) {
    size_t n = strlen(prefix);
    if (strncmp(cmd, prefix, n) != 0) return false;
    char *end = NULL;
    float v = strtof(cmd + n, &end);
    if (end == cmd + n || *end != '\0' || !isfinite(v)) return false;
    *value = v;
    return true;
}

void arm_callback(const void * msgin) {
    const std_msgs__msg__String * msg = (const std_msgs__msg__String *)msgin;
    if (!msg || !msg->data.data) return;
    const char *cmd = msg->data.data;
    float abs_value;

    // Absolute targets (used by recorded-motion replay). Firmware collision limits still apply.
    if (parse_abs_arg(cmd, "ARM:", &abs_value)) {
        check_and_apply_arm_percent(abs_value);  // clamps to 0..100 and the phone-clearance rules
        return;
    }
    if (parse_abs_arg(cmd, "CUP:", &abs_value)) {
        taskENTER_CRITICAL(&angle_mux);
        intent_cup = fminf(180.0f, fmaxf(0.0f, abs_value));
        taskEXIT_CRITICAL(&angle_mux);
        return;
    }
    if (parse_abs_arg(cmd, "CLAW:", &abs_value)) {
        taskENTER_CRITICAL(&angle_mux);
        intent_claw = fminf(180.0f, fmaxf(0.0f, abs_value));
        taskEXIT_CRITICAL(&angle_mux);
        return;
    }

    if (strcmp(cmd, "ARM_UP") == 0) {
        check_and_apply_arm_percent(current_arm_percent + 2.25f);
    } else if (strcmp(cmd, "ARM_DOWN") == 0) {
        check_and_apply_arm_percent(current_arm_percent - 2.25f);
    } else if (strcmp(cmd, "CUP_UP") == 0) {
        taskENTER_CRITICAL(&angle_mux);
        intent_cup = fmaxf(0.0f, intent_cup - 3.5f);
        taskEXIT_CRITICAL(&angle_mux);
    } else if (strcmp(cmd, "CUP_DOWN") == 0) {
        taskENTER_CRITICAL(&angle_mux);
        intent_cup = fminf(180.0f, intent_cup + 3.5f);
        taskEXIT_CRITICAL(&angle_mux);
    } else if (strcmp(cmd, "CLAW_CLOSE") == 0) {
        taskENTER_CRITICAL(&angle_mux);
        intent_claw = fminf(180.0f, intent_claw + 3.5f);
        taskEXIT_CRITICAL(&angle_mux);
    } else if (strcmp(cmd, "CLAW_OPEN") == 0) {
        taskENTER_CRITICAL(&angle_mux);
        intent_claw = fmaxf(0.0f, intent_claw - 3.5f);
        taskEXIT_CRITICAL(&angle_mux);
    } else if (strncmp(cmd, "CAM:", 4) == 0) {
        char *end = NULL;
        float deg = strtof(cmd + 4, &end);
        if (end != cmd + 4 && isfinite(deg)) {
            check_and_apply_cam_intent(deg);
        }
    } else if (strcmp(cmd, "CAM_UP") == 0) {
        check_and_apply_cam_intent(intent_cam + 8.0f);
    } else if (strcmp(cmd, "CAM_DOWN") == 0) {
        check_and_apply_cam_intent(intent_cam - 8.0f);
    }
}

static void wifi_event_handler(void* arg, esp_event_base_t event_base, int32_t event_id, void* event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        xEventGroupClearBits(wifi_event_group, WIFI_CONNECTED_BIT);
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        xEventGroupSetBits(wifi_event_group, WIFI_CONNECTED_BIT);
    }
}

static void wifi_init_sta(void) {
    wifi_event_group = xEventGroupCreate();
    ESP_ERROR_CHECK(esp_netif_init());
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));

    ESP_ERROR_CHECK(esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL));
    ESP_ERROR_CHECK(esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL));

    wifi_config_t wifi_config = {
        .sta = {
            .ssid = TARGET_SSID,
            .password = TARGET_PASS,
            .threshold.authmode = WIFI_AUTH_WPA2_PSK,
        },
    };
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_STA));
    ESP_ERROR_CHECK(esp_wifi_set_config(WIFI_IF_STA, &wifi_config));
    ESP_ERROR_CHECK(esp_wifi_start());
    esp_wifi_set_max_tx_power(78);
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));

    ESP_LOGI(TAG, "Connecting to Wi-Fi: %s...", TARGET_SSID);
    xEventGroupWaitBits(wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);
    ESP_LOGI(TAG, "Wi-Fi Connected successfully.");
}

// Handles watchdog timeout, ToF hard-stop, pulsed creep cycling, and brake release
void safety_watchdog_task(void *pvParameters) {
    while (1) {
        int64_t now = esp_timer_get_time();

        xSemaphoreTake(motor_mutex, portMAX_DELAY);

        if (motors_active) {
            bool timed_out = (now - last_drive_cmd_time > DRIVE_TIMEOUT_US);
            bool hit_limit = (moving_forward && forward_blocked);

            if (timed_out || hit_limit) {
                engage_active_brake_locked(now);
            } else if (creep_driving) {
                int64_t elapsed_ms = (now - creep_phase_start_us) / 1000;
                if (creep_in_pulse && elapsed_ms >= CREEP_ON_MS) {
                    creep_in_pulse       = false;
                    creep_phase_start_us = now;
                    apply_motor_brake_raw();
                } else if (!creep_in_pulse && elapsed_ms >= CREEP_OFF_MS) {
                    creep_in_pulse       = true;
                    creep_phase_start_us = now;
                    apply_motor_pwm_raw(creep_target_l, creep_target_r);
                }
            }
        } else if (braking_active && now >= brake_end_time_us) {
            braking_active = false;
            apply_motor_coast_raw();
        }

        xSemaphoreGive(motor_mutex);
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void micro_ros_task(void * arg) {
    rcl_allocator_t allocator = rcl_get_default_allocator();
    rclc_support_t support;
    rcl_init_options_t init_options;
    rcl_node_t node;

    rcl_subscription_t cmd_drive_sub;
    rcl_subscription_t cmd_arm_sub;
    rcl_publisher_t tof_pub;
    rcl_publisher_t joint_pub;
    rclc_executor_t executor;

    std_msgs__msg__String drive_msg;
    std_msgs__msg__String arm_msg;
    std_msgs__msg__Int32 tof_msg;
    std_msgs__msg__String joint_msg;
    char drive_buffer[32];
    char arm_buffer[32];
    char joint_buffer[96];

    drive_msg.data.data = drive_buffer;
    drive_msg.data.capacity = sizeof(drive_buffer);
    drive_msg.data.size = 0;

    arm_msg.data.data = arm_buffer;
    arm_msg.data.capacity = sizeof(arm_buffer);
    arm_msg.data.size = 0;

    joint_msg.data.data = joint_buffer;
    joint_msg.data.capacity = sizeof(joint_buffer);
    joint_msg.data.size = 0;

    while (1) {
        xEventGroupWaitBits(wifi_event_group, WIFI_CONNECTED_BIT, pdFALSE, pdTRUE, portMAX_DELAY);

        init_options = rcl_get_zero_initialized_init_options();
        if (rcl_init_options_init(&init_options, allocator) != RCL_RET_OK) {
            vTaskDelay(pdMS_TO_TICKS(1000));
            continue;
        }

        rmw_init_options_t* rmw_options = rcl_init_options_get_rmw_init_options(&init_options);
        rmw_uros_options_set_udp_address(AGENT_IP, AGENT_PORT, rmw_options);

        ESP_LOGI(TAG, "Connecting to micro-ROS agent at %s:%s...", AGENT_IP, AGENT_PORT);
        while (rmw_uros_ping_agent_options(100, 2, rmw_options) != RMW_RET_OK) {
            if (!(xEventGroupGetBits(wifi_event_group) & WIFI_CONNECTED_BIT)) break;
            vTaskDelay(pdMS_TO_TICKS(1000));
        }

        if (!(xEventGroupGetBits(wifi_event_group) & WIFI_CONNECTED_BIT)) {
            (void)rcl_init_options_fini(&init_options);
            continue;
        }

        ESP_LOGI(TAG, "Connected to Agent. Setting up Node...");
        ESP_ERROR_CHECK(rclc_support_init_with_options(&support, 0, NULL, &init_options, &allocator));
        ESP_ERROR_CHECK(rclc_node_init_default(&node, "bulldozer_hardware_brain", "", &support));

        ESP_ERROR_CHECK(rclc_subscription_init_default(
            &cmd_drive_sub, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
            "/bulldozer/drive_cmd"));

        ESP_ERROR_CHECK(rclc_subscription_init_default(
            &cmd_arm_sub, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
            "/bulldozer/arm_cmd"));

        ESP_ERROR_CHECK(rclc_publisher_init_default(
            &tof_pub, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32),
            "/bulldozer/front_dist_mm"));

        // Commanded (slewed) servo positions, "cam=..,cam_target=..,arm=..,cup=..,claw=.."
        ESP_ERROR_CHECK(rclc_publisher_init_default(
            &joint_pub, &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
            "/bulldozer/joint_state"));

        ESP_ERROR_CHECK(rclc_executor_init(&executor, &support.context, 2, &allocator));
        ESP_ERROR_CHECK(rclc_executor_add_subscription(&executor, &cmd_drive_sub, &drive_msg, &drive_callback, ON_NEW_DATA));
        ESP_ERROR_CHECK(rclc_executor_add_subscription(&executor, &cmd_arm_sub, &arm_msg, &arm_callback, ON_NEW_DATA));

        ESP_LOGI(TAG, "micro-ROS Ready: drive_cmd, arm_cmd, front_dist_mm, joint_state active");

        uint32_t ping_counter = 0;
        uint32_t tof_pub_counter = 0;
        uint32_t joint_pub_counter = 5;  // offset so the two publishers interleave
        while (1) {
            rcl_ret_t rc = rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
            if (rc != RCL_RET_OK && rc != RCL_RET_TIMEOUT) break;

            if (++tof_pub_counter >= 10) {
                tof_pub_counter = 0;
                tof_msg.data = (int32_t)latest_front_dist_mm;
                (void)rcl_publish(&tof_pub, &tof_msg, NULL);
            }

            if (++joint_pub_counter >= 10) {
                joint_pub_counter = 0;
                taskENTER_CRITICAL(&angle_mux);
                float cam = servo_cam.current, cam_target = servo_cam.target;
                float arm = current_arm_percent, cup = servo_cup.current, claw = servo_claw.current;
                taskEXIT_CRITICAL(&angle_mux);
                int n = snprintf(joint_buffer, sizeof(joint_buffer),
                                 "cam=%.1f,cam_target=%.1f,arm=%.1f,cup=%.1f,claw=%.1f",
                                 cam, cam_target, arm, cup, claw);
                if (n > 0 && n < (int)sizeof(joint_buffer)) {
                    joint_msg.data.size = (size_t)n;
                    (void)rcl_publish(&joint_pub, &joint_msg, NULL);
                }
            }

            if (++ping_counter >= 200) {
                ping_counter = 0;
                if (!(xEventGroupGetBits(wifi_event_group) & WIFI_CONNECTED_BIT) ||
                    rmw_uros_ping_agent_options(100, 1, rmw_options) != RMW_RET_OK) {
                    ESP_LOGW(TAG, "Heartbeat lost, resetting transport...");
                    break;
                }
            }
            vTaskDelay(pdMS_TO_TICKS(10));
        }

        drive_stop();
        (void)rclc_executor_fini(&executor);
        (void)rcl_publisher_fini(&tof_pub, &node);
        (void)rcl_publisher_fini(&joint_pub, &node);
        (void)rcl_subscription_fini(&cmd_drive_sub, &node);
        (void)rcl_subscription_fini(&cmd_arm_sub, &node);
        (void)rcl_node_fini(&node);
        (void)rclc_support_fini(&support);
        (void)rcl_init_options_fini(&init_options);
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}

void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    init_actuators();
    wifi_init_sta();

    xTaskCreatePinnedToCore(servo_smoothing_task, "servo_slew", 2048, NULL, 6, NULL, 1);
    xTaskCreatePinnedToCore(safety_watchdog_task, "watchdog", 2048, NULL, 10, NULL, 1);
    xTaskCreatePinnedToCore(tof_task, "tof_task", 4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(micro_ros_task, "uros_task", 4096 * 4, NULL, 5, NULL, 0);
}