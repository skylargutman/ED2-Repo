#include <Arduino.h>
#include "driver/pcnt.h"
#include <cmath>

// ======================== PIN DEFINITIONS ========================
// IBT-2 Motor Driver
#define PIN_RPWM        18  // Forward / Right PWM
#define PIN_LPWM        19  // Reverse / Left PWM
#define PIN_R_EN        21  // Right Enable
#define PIN_L_EN        22  // Left Enable
#define RUN_PIN         0

// Limit Switch (Active LOW with internal/external pull-up)
#define PIN_LIMIT_SW    4

// Encoder Pins (Rod Shaft Encoder - PCNT_UNIT_0)
#define ENC_ROD_A       34
#define ENC_ROD_B       35

// Encoder Pins (Pendulum Body Encoder - PCNT_UNIT_1)
#define ENC_BODY_A      32
#define ENC_BODY_B      33

// ======================== MOTOR CONFIG ========================
#define PWM_FREQ        20000 // 20 kHz (silent)
#define PWM_RES         10    // 10-bit resolution: 0 to 1023
#define PWM_MAX         1023
#define MOTOR_DEADBAND  80    // Minimum PWM to overcome stiction

// ======================== CONTROL CONSTANTS ====================
#define LOOP_RATE_HZ    500
#define DT              (1.0f / LOOP_RATE_HZ)

// Fall threshold (if pendulum tips past this in balance mode, trip safety)
#define FALL_ANGLE_COUNTS 12000

#define LIMIT_SIGNAL HIGH

enum SystemState {
    STATE_IDLE,
    STATE_HOMING,
    STATE_MANUAL,
    STATE_BALANCE,
    STATE_EMERGENCY_STOP
};

bool should_run_balance = false;
volatile SystemState currentState = STATE_IDLE;

// Encoder tracking
volatile int32_t rod_position = 0;
volatile int32_t body_position = 0;
int32_t rod_min_limit = 0;
int32_t rod_max_limit = 0;
int32_t rod_center = 0;

// Manual control parameters
float manual_pwm_target = 0;
uint32_t manual_duration_ms = 0;
uint32_t manual_start_time = 0;

// Balance controller gains (State Feedback: u = -Kx)
// States: [theta (body), theta_dot, x (rod), x_dot]
/*
// For two weights, with 3 threads showing at the bottom.
float Kp_rod = 10.0f;
float Kp_body = 75.0f;
float Ki_rod = 15.0f;
float Ki_body = 80.0f;
float Kd_rod = 15.0f;
float Kd_body = 20.0f;
float scale_d = 1.0f/10000.0f;
*/

// For a single weight, with 3 threads showing at the bottom.
float Kp_rod = 7.5f;
float Kp_body = 57.5f;
float Ki_rod = 10.5f;
float Ki_body = 75.0f;
float Kd_rod = 15.0f;
float Kd_body = 20.0f;
float scale_d = 1.0f/20000.0f;

// Telemetry decimation
uint16_t telemetry_counter = 0;
// ======================== HARDWARE PCNT INIT ====================
void init_pcnt(pcnt_unit_t unit, int gpio_a, int gpio_b) {
    pcnt_config_t pcnt_config = {
        .pulse_gpio_num = gpio_a,
        .ctrl_gpio_num = gpio_b,
        .lctrl_mode = PCNT_MODE_REVERSE,
        .hctrl_mode = PCNT_MODE_KEEP,
        .pos_mode = PCNT_COUNT_INC,
        .neg_mode = PCNT_COUNT_DEC,
        .counter_h_lim = 32767,
        .counter_l_lim = -32768,
        .unit = unit,
        .channel = PCNT_CHANNEL_0,
    };
    pcnt_unit_config(&pcnt_config);
    pcnt_counter_pause(unit);
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);
}

int16_t get_pcnt_count(pcnt_unit_t unit) {
    int16_t count;
    pcnt_get_counter_value(unit, &count);
    return count;
}

// ======================== MOTOR FUNCTIONS =======================
void setMotorOutput(float percent) {
    // Clamp
    if (percent > 100.0f) percent = 100.0f;
    if (percent < -100.0f) percent = -100.0f;

    // Emergency cutoff or very low demand
    if (abs(percent) < 0.5f || currentState == STATE_EMERGENCY_STOP) {
        ledcWrite(PIN_RPWM, 0);
        ledcWrite(PIN_LPWM, 0);
        return;
    }

    uint32_t duty = (uint32_t)(MOTOR_DEADBAND + (abs(percent) / 100.0f) * (PWM_MAX - MOTOR_DEADBAND));
    if (duty > PWM_MAX) duty = PWM_MAX;

    if (percent > 0) { // Drive Right
        ledcWrite(PIN_RPWM, duty);
        ledcWrite(PIN_LPWM, 0);
    } else {           // Drive Left
        ledcWrite(PIN_RPWM, 0);
        ledcWrite(PIN_LPWM, duty);
    }
}

// ======================== HOMING STATE MACHINE ==================
enum HomingPhase {
    HOME_START,
    HOME_CLEAR_INITIAL,
    HOME_SEEK_LEFT,
    HOME_DEBOUNCE_LEFT,
    HOME_SEEK_RIGHT,
    HOME_DEBOUNCE_RIGHT,
    HOME_COMPLETE
};

HomingPhase homingStep = HOME_START;
uint32_t homing_timer = 0;

void runHoming() {
    bool limit_active = (digitalRead(PIN_LIMIT_SW) == LIMIT_SIGNAL);

    switch (homingStep) {
        case HOME_START:
            Serial.println("[HOMING] Starting homing sequence...");
            if (limit_active) {
                Serial.println("[HOMING] Currently on limit switch. Backing off right...");
                setMotorOutput(20.0f); // Move right slowly
                homingStep = HOME_CLEAR_INITIAL;
                homing_timer = millis();
            } else {
                setMotorOutput(-20.0f); // Move left
                homingStep = HOME_SEEK_LEFT;
            }
            break;

        case HOME_CLEAR_INITIAL:
            if (!limit_active) {
                setMotorOutput(0);
                delay(100);
                setMotorOutput(-20.0f);
                homingStep = HOME_SEEK_LEFT;
            } else if (millis() - homing_timer > 3000) {
                Serial.println("[ERROR] Failed to clear limit switch.");
                currentState = STATE_EMERGENCY_STOP;
            }
            break;

        case HOME_SEEK_LEFT:
            if (limit_active) {
                setMotorOutput(0);
                pcnt_counter_clear(PCNT_UNIT_0);
                rod_position = 0;
                rod_min_limit = 0;
                Serial.println("[HOMING] Left limit identified and zeroed.");
                homing_timer = millis();
                homingStep = HOME_DEBOUNCE_LEFT;
            }
            break;

        case HOME_DEBOUNCE_LEFT:
            if (millis() - homing_timer > 500) {
                Serial.println("[HOMING] Seeking right limit...");
                setMotorOutput(20.0f);
                homingStep = HOME_SEEK_RIGHT;
            }
            break;

        case HOME_SEEK_RIGHT:
            // Ensure we traveled off the left switch before checking right limit
            if (rod_position > 500 && limit_active) {
                setMotorOutput(0);
                rod_max_limit = rod_position;
                rod_center = rod_max_limit / 2;
                Serial.printf("[HOMING] Right limit found at count: %d. Range: %d\n", rod_max_limit, rod_max_limit);
                homing_timer = millis();
                homingStep = HOME_DEBOUNCE_RIGHT;
            }
            break;

        case HOME_DEBOUNCE_RIGHT:
            if (millis() - homing_timer > 500) {
                Serial.println("[HOMING] Completed successfully. Setting state to IDLE.");
                currentState = STATE_IDLE;
            }
            break;

        default:
            break;
    }
}

// ======================== HIGH-RATE CONTROL LOOP =================
void controlLoopTask(void* pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(1000 / LOOP_RATE_HZ);

    int32_t last_body_pos = 0;
    int32_t last_rod_pos = 0;

    float total_body_error = 0;
    float total_rod_error = 0;

    float prev_body_error = 0;
    float prev_rod_error = 0;

    float time_step = 0;
    float curr_time_step = 0;

    float d_body = 0;
    float d_rod = 0;

    float control_effort = 0; 

    for (;;) {
        // Read hardware encoder counts
                



        // Compute derivatives (Euler approximation)
        //float body_velocity = (float)(body_position - last_body_pos) * time_step;
        //float rod_velocity  = (float)(rod_position - last_rod_pos) * time_step ;


        // Check hardware limit trip during operational modes
        if (digitalRead(PIN_LIMIT_SW) == LIMIT_SIGNAL && currentState != STATE_HOMING && currentState != STATE_IDLE && currentState != STATE_EMERGENCY_STOP) {
            setMotorOutput(0);
            currentState = STATE_EMERGENCY_STOP;
            Serial.println("[FAULT] Limit switch triggered during runtime!");
        }

        switch (currentState) {
            case STATE_IDLE:
                setMotorOutput(0);
                break;

            case STATE_HOMING:
                runHoming();
                break;

            case STATE_MANUAL:
                if (millis() - manual_start_time >= manual_duration_ms) {
                    setMotorOutput(0);
                    currentState = STATE_IDLE;
                    Serial.println("[MANUAL] Move complete.");
                } else {
                    setMotorOutput(manual_pwm_target);
                }
                break;

            case STATE_BALANCE: {
                // Safety trip if pendulum drops beyond recoverable angle
                rod_position += get_pcnt_count(PCNT_UNIT_0);
                pcnt_counter_clear(PCNT_UNIT_0);

                body_position += get_pcnt_count(PCNT_UNIT_1);
                pcnt_counter_clear(PCNT_UNIT_1);

                time_step = (float)(millis() - curr_time_step)/1000.0f;
                curr_time_step = millis();

                float rod_error = (float)(rod_position - rod_center);
                float body_error = (float)(body_position);

                d_rod = (float)(rod_error - prev_rod_error) / time_step;
                d_body = (float)(body_error - prev_body_error) / time_step;

//                Serial.printf("Prev rod error: %f\n", prev_rod_error);
//                Serial.printf("Rod error: %f\n", rod_error);
//
//                Serial.printf("Prev body error: %f\n", prev_body_error);
//                Serial.printf("Body error: %f\n", body_error);
//

                last_body_pos = body_position;
                last_rod_pos  = rod_position;

                prev_body_error = body_error;

                prev_rod_error = rod_error;
                if (abs(body_position) > FALL_ANGLE_COUNTS) {
                    Serial.printf("%d\n", body_position);
                    setMotorOutput(0);
                    currentState = STATE_EMERGENCY_STOP;
                    Serial.println("[SAFETY] Fall detected! Pendulum angle limit breached.");
                    break;
                }

                // Balance control law: u = - (K_theta*theta + K_theta_dot*theta_dot + K_x*x + K_x_dot*x_dot)

                total_rod_error += rod_error * time_step; 
                total_body_error += body_error * time_step;

                //if(!(total_body_error >= 2500.0f && body_error > 0) && !(total_body_error <= -2500.0f && body_error < 0))
                //{
                //    total_body_error += body_error * time_step;
                //}

                //if(!(total_rod_error >= 12000.0f && rod_error > 0) && !(total_rod_error <= -12000.0f && rod_error < 0))
                //{
                //    total_rod_error += rod_error * time_step;
                //}


                float control_rod = (Kp_rod * rod_error) + ( Ki_rod * total_rod_error) + (Kd_rod * d_rod * scale_d);
                float control_body = (Kp_body * body_error) + (Ki_body * total_body_error) + (Kd_body * d_body * scale_d);

                if(!(std::abs(control_effort) >= 20000.0f && ((total_rod_error < 0 && total_body_error > 0) || (total_rod_error > 0 && total_body_error < 0))))
                {
                    control_effort = control_rod + control_body;
                }


                // Serial.printf("[TELEM] Setting motor output to %.4f\n", control_effort);
                setMotorOutput(-control_effort);
                break;
            }

            case STATE_EMERGENCY_STOP:
            default:
                setMotorOutput(0);
                break;
        }

        // Decimated Telemetry Logging (every 200 ms)
        if (++telemetry_counter >= (LOOP_RATE_HZ / 5)) {
            telemetry_counter = 0;
            if (currentState == STATE_BALANCE || currentState == STATE_MANUAL) {
                Serial.printf("{\"type\": \"telemetry\", \"control\": \"%f\", \"body_pos\": \"%d\", \"rod_pos\": \"%d\"}\n", control_effort, body_position, rod_position);
            }
        }

        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

// ======================== CLI PARSER =============================
void processCLICommand(String cmd) {
    cmd.trim();
    if (cmd.length() == 0) return;

    if (cmd.equalsIgnoreCase("stop")) {
        currentState = STATE_EMERGENCY_STOP;
        setMotorOutput(0);
        Serial.println("SYSTEM STOPPED.");
    } 
    else if (cmd.equalsIgnoreCase("home")) {
        homingStep = HOME_START;
        currentState = STATE_HOMING;
    } 
    else if (cmd.startsWith("mp ")) {
        // Syntax: mp <percent> <duration_sec>
        int firstSpace = cmd.indexOf(' ');
        int secondSpace = cmd.indexOf(' ', firstSpace + 1);
        if (secondSpace > 0) {
            float pwm = cmd.substring(firstSpace + 1, secondSpace).toFloat();
            float duration = cmd.substring(secondSpace + 1).toFloat();
            manual_pwm_target = pwm;
            manual_duration_ms = (uint32_t)(duration * 1000.0f);
            manual_start_time = millis();
            currentState = STATE_MANUAL;
            Serial.printf("[MANUAL] Driving at %.1f%% for %.2f s\n", pwm, duration);
        }
    } 
    else if (cmd.equalsIgnoreCase("calibrate")) {
        body_position = 0;
        rod_position = 0;
        Serial.println("Body and rod position set and held at 0. Can begin balancing sequence");
    }
    else if (cmd.startsWith("balance")) {
        currentState = STATE_BALANCE;
        Serial.println("[BALANCE] Active. Ensure pendulum was near vertical!");
    }
    else if (cmd.equalsIgnoreCase("status")) {
        bool limit_active = (digitalRead(PIN_LIMIT_SW) == LIMIT_SIGNAL);
        Serial.printf("[TELEM] Rod: %d | Body: %d\n", rod_position, body_position);
        if (limit_active) Serial.println("[TELEM] Limit active!");
    }
    else if (cmd.equalsIgnoreCase("reset")) {
        ESP.restart();
    }
    else if (cmd.startsWith("rod")) {
        int firstSpace = cmd.indexOf(' ');
        if (firstSpace > 0) {
            float val = cmd.substring(firstSpace + 1, cmd.length()).toFloat();
            rod_position += val;
        }
    }
    else if (cmd.startsWith("body")) {
        int firstSpace = cmd.indexOf(' ');
        if (firstSpace > 0) {
            float val = cmd.substring(firstSpace + 1, cmd.length()).toFloat();
            body_position += val;
        }
    }
    else {
        Serial.println("Unknown command. Available: reset, home, mp <pwm> <sec>, balance, calibrate, stop");
    }
}

// ======================== SETUP / LOOP ===========================
void setup() {
    Serial.begin(115200);

    // Motor Driver Setup
    pinMode(RUN_PIN, INPUT_PULLUP);
    pinMode(PIN_R_EN, OUTPUT);
    pinMode(PIN_L_EN, OUTPUT);
    digitalWrite(PIN_R_EN, HIGH);
    digitalWrite(PIN_L_EN, HIGH);


    ledcAttach(PIN_RPWM, PWM_FREQ, PWM_RES);
    ledcAttach(PIN_LPWM, PWM_FREQ, PWM_RES);
    setMotorOutput(0);

    // Limit Switches
    pinMode(PIN_LIMIT_SW, INPUT_PULLUP);

    // Quadrature Decoders
    init_pcnt(PCNT_UNIT_0, ENC_ROD_A, ENC_ROD_B);
    init_pcnt(PCNT_UNIT_1, ENC_BODY_A, ENC_BODY_B);

    // Launch High-Rate RTOS Control Task on Core 1
    xTaskCreatePinnedToCore(
        controlLoopTask,
        "ControlLoop",
        4096,
        NULL,
        configMAX_PRIORITIES - 1, // Max priority
        NULL,
        1
    );

    Serial.println("\n--- ECP 505 Pendulum Controller Initialized ---");
}

void loop() {
    // Process CLI in main task (Core 0)
    if(should_run_balance)
    {
        should_run_balance = false;
        currentState = STATE_BALANCE;
    }
    if(digitalRead(RUN_PIN) == LOW)
    {
        Serial.printf("Run pin has been activated, attempting to balance ...\n");
        body_position = 0;
        rod_position = 0;
        should_run_balance = true;
    }


    if (Serial.available()) {
        String input = Serial.readStringUntil('\n');
        Serial.println("Received '" + input + "'");

        processCLICommand(input);
    }
}
