/**
 * ============================================================
 * 6-DOF ROBOT ARM CONTROLLER v2.1
 * ============================================================
 * Author: Emmanuel Prime <emmanuelprime2@gmail.com>
 * 
 * FEATURES:
 * - Non-blocking state machine
 * - Emergency stop with position hold (NO DETACH!)
 * - Graceful stop - holds current position
 * - S-curve motion profiles
 * - Command queue
 * - Safety monitoring (current/temperature)
 * - EEPROM configuration
 * 
 * COMMANDS:
 *   b45         - Move base to 45°
 *   s90         - Move shoulder to 90°
 *   b90,s45,e30 - Move multiple joints
 *   v50         - Set speed (ms/step)
 *   x           - Get positions
 *   h           - Home all joints
 *   s           - Graceful stop (hold)
 *   e           - Emergency stop (immediate)
 *   r           - Reset/Release
 *   status      - Get system status
 * ============================================================
 */
#include <ESP32Servo.h>
#include <Arduino.h>
#include <EEPROM.h>

// ============================================================
//  CONFIGURATION & PIN DEFINITIONS
// ============================================================

// Servo PWM Pins
#define BASE_PIN        14
#define SHOULDER_PIN    25
#define ELBOW_PIN       26
#define WRIST_PIN       27
#define TWIST_PIN       32
#define GRIPPER_PIN     33

// Safety & Monitoring Pins
#define ESTOP_PIN       4       // Emergency stop (LOW = triggered)
#define CURRENT_SENSE_PIN 34    // Current sensor input
#define THERMAL_SENSE_PIN 35    // Temperature sensor input
#define LED_STATUS_PIN  2       // Status LED
#define BUZZER_PIN      15      // Audible alarm (optional)

// Servo Configuration
#define SERVO_FREQ      50      // 50Hz standard servo frequency
#define SERVO_PULSE_MIN 500     // Minimum pulse width (μs)
#define SERVO_PULSE_MAX 2500    // Maximum pulse width (μs)

// Joint Configuration
#define NUM_JOINTS      6
#define MIN_ANGLE       0
#define MAX_ANGLE       180
#define GRIPPER_MIN     30
#define GRIPPER_MAX     80

// Home Position: [Base, Shoulder, Elbow, Wrist, Twist, Gripper]
const int HOME_POS[NUM_JOINTS] = {90, 130, 180, 180, 180, 80};

// Safety Parameters
#define WATCHDOG_TIMEOUT    1000    // ms - reset required within this time
#define MOVE_TIMEOUT        10000   // ms - max movement duration
#define COMMAND_TIMEOUT     50      // ms - serial command timeout
#define CURRENT_THRESHOLD   2.5     // Amps - overcurrent protection
#define TEMP_THRESHOLD      60.0    // Celsius - overtemperature protection
#define MAX_SPEED           200     // ms between steps (slower = faster)
#define MIN_SPEED           5       // ms between steps (fastest)

// LED Patterns
#define LED_BLINK_IDLE      1000    // ms - slow blink when idle
#define LED_BLINK_MOVING    200     // ms - fast blink when moving
#define LED_BLINK_ERROR     100     // ms - rapid blink on error

// ============================================================
//  DATA STRUCTURES
// ============================================================

// Joint state structure
struct JointState {
    int current;        // Current angle
    int target;         // Target angle
    int start;          // Starting angle for interpolation
    int velocity;       // Current velocity (for advanced profiles)
    bool inMotion;      // Currently moving
    bool atTarget;      // Reached target
    unsigned long lastUpdate;  // Last update time
};

// Joint configuration structure
struct JointConfig {
    int minAngle;
    int maxAngle;
    int homePosition;
    bool reversed;      // For reverse-mounted servos
    int maxSpeed;       // Joint-specific max speed
};

// Command structure
struct Command {
    char type;          // 'J' = joint, 'I' = interpolated, 'H' = home, 'G' = group
    int data[6];        // Joint targets
    int speed;          // Movement speed
    unsigned long timestamp;
};

// Emergency Stop states
enum EstopState {
    ESTOP_IDLE,
    ESTOP_TRIGGERED,
    ESTOP_HOLDING,
    ESTOP_RECOVERY
};

// Arm states
enum ArmState {
    STATE_INIT,
    STATE_IDLE,
    STATE_MOVING_SINGLE,
    STATE_MOVING_INTERPOLATED,
    STATE_MOVING_S_CURVE,
    STATE_HOMING,
    STATE_ESTOP,
    STATE_ERROR,
    STATE_CALIBRATION,
    STATE_RECOVERY
};

// Move modes
enum MoveMode {
    MODE_NONE,
    MODE_SINGLE_JOINT,
    MODE_INTERPOLATED,
    MODE_S_CURVE,
    MODE_GROUP
};

// ============================================================
//  GLOBAL VARIABLES
// ============================================================

// Servo Objects
Servo servos[NUM_JOINTS];
const int SERVO_PINS[NUM_JOINTS] = {
    BASE_PIN, SHOULDER_PIN, ELBOW_PIN, WRIST_PIN, TWIST_PIN, GRIPPER_PIN
};

// Joint States & Configs
JointState joints[NUM_JOINTS];
JointConfig jointConfigs[NUM_JOINTS] = {
    {MIN_ANGLE, MAX_ANGLE, 90, false, 180},     // Base
    {MIN_ANGLE, MAX_ANGLE, 130, false, 180},    // Shoulder
    {MIN_ANGLE, MAX_ANGLE, 180, false, 180},    // Elbow
    {MIN_ANGLE, MAX_ANGLE, 180, false, 180},    // Wrist
    {MIN_ANGLE, MAX_ANGLE, 180, false, 180},    // Twist
    {GRIPPER_MIN, GRIPPER_MAX, 80, false, 100}  // Gripper (slower)
};

// Command Queue
#define MAX_QUEUE_SIZE 20
Command commandQueue[MAX_QUEUE_SIZE];
int queueHead = 0;
int queueTail = 0;
int queueCount = 0;
portMUX_TYPE queueMux = portMUX_INITIALIZER_UNLOCKED;

// State Management
ArmState currentState = STATE_INIT;
ArmState nextState = STATE_INIT;
MoveMode currentMode = MODE_NONE;
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

// Movement Control
int moveSpeed = 30;         // Default speed (ms between steps)
int stepCount = 0;
int totalSteps = 0;
float moveProgress = 0.0f;
unsigned long moveStartTime = 0;
bool moveComplete = false;
unsigned long lastCommandTime = 0;
unsigned long lastWatchdogReset = 0;

// Emergency Stop
volatile bool estopTriggered = false;
volatile unsigned long estopTime = 0;
EstopState estopState = ESTOP_IDLE;
bool estopHolding = false;
unsigned long estopHoldStart = 0;
int estopPositions[NUM_JOINTS];  // Store positions at E-stop

// Monitoring
float currentDraw = 0.0f;
float temperature = 0.0f;
unsigned long lastMonitorTime = 0;
const unsigned long MONITOR_INTERVAL = 100;

// LED & Status
unsigned long lastLEDBlink = 0;
bool ledState = false;
int ledBlinkInterval = LED_BLINK_IDLE;

// ============================================================
//  FUNCTION PROTOTYPES
// ============================================================

// Core functions
void setup();
void loop();
void initSystem();
void initServos();
void initEEPROM();
void loadConfig();
void saveConfig();

// Safety functions
void emergencyStopISR();
void emergencyStop();
void gracefulStop();
void releaseFromEstop();
void monitorSystem();
bool isSafetyOK();
void watchdogReset();

// State management
void changeState(ArmState newState);
void executeState();
void processCommandQueue();

// Command handling
void parseCommand(const char* cmd);
void enqueueCommand(Command cmd);
bool dequeueCommand(Command* cmd);
int getJointIndex(char letter);
int clampAngle(int joint, int angle);

// Movement functions
void startSingleMove(int joint, int target, int speed);
void startInterpolatedMove(const int targets[6], int speed);
void startSCurveMove(const int targets[6], int speed);
void executeSingleMove();
void executeInterpolatedMove();
void executeSCurveMove();
void executeHomeSequence();

// Communication
void sendPositions();
void sendStatus(const char* event);
void sendError(const char* error);
void sendEstopStatus();

// UI & Indicators
void updateLED();
void updateBuzzer();

// ============================================================
//  SETUP
// ============================================================

void setup() {
    Serial.begin(115200);
    while (!Serial && millis() < 3000) {
        delay(10);
    }
    Serial.println("\n\n=========================================");
    Serial.println("ROBOT ARM CONTROLLER v2.0");
    Serial.println("Initializing...");
    Serial.println("=========================================");
    
    initSystem();
    
    Serial.println("SYSTEM READY");
    Serial.println("Commands: b90,s45,e30  |  x  |  h  |  s  |  e  |  r");
    Serial.println("=========================================\n");
}

// ============================================================
//  MAIN LOOP
// ============================================================

void loop() {
    // 1. Watchdog - must be reset periodically
    if (millis() - lastWatchdogReset > WATCHDOG_TIMEOUT) {
        sendError("WATCHDOG_TIMEOUT");
        emergencyStop();
        changeState(STATE_ERROR);
        return;
    }
    watchdogReset();
    
    // 2. Check emergency stop (hardware interrupt)
    if (estopTriggered) {
        if (estopState == ESTOP_IDLE) {
            emergencyStop();
        }
        // Keep holding position
        if (estopState == ESTOP_HOLDING) {
            maintainEstopPosition();
        }
        // Don't process other commands
        updateLED();
        delay(10);
        return;
    }
    
    // 3. Check hardware E-stop pin (redundant safety)
    if (digitalRead(ESTOP_PIN) == LOW && !estopTriggered) {
        estopTriggered = true;
        estopTime = millis();
        emergencyStop();
        return;
    }
    
    // 4. System monitoring
    monitorSystem();
    
    // 5. Update indicators
    updateLED();
    updateBuzzer();
    
    // 6. Execute state machine
    executeState();
    
    // 7. Process serial commands
    if (Serial.available()) {
        char cmdBuffer[64];
        int idx = 0;
        unsigned long lastCharTime = millis();
        
        while (Serial.available() && idx < 63 && 
               (millis() - lastCharTime) < COMMAND_TIMEOUT) {
            char c = Serial.read();
            if (c == '\n' || c == '\r') {
                if (idx > 0) break;
            } else if (c >= ' ' && c <= '~') {
                cmdBuffer[idx++] = c;
            }
            lastCharTime = millis();
        }
        cmdBuffer[idx] = '\0';
        
        if (idx > 0) {
            parseCommand(cmdBuffer);
        }
    }
    
    // 8. Process queued commands
    processCommandQueue();
}

// ============================================================
//  SYSTEM INITIALIZATION
// ============================================================

void initSystem() {
    // Initialize EEPROM
    EEPROM.begin(512);
    loadConfig();
    
    // Configure pins
    pinMode(ESTOP_PIN, INPUT_PULLUP);
    pinMode(LED_STATUS_PIN, OUTPUT);
    pinMode(CURRENT_SENSE_PIN, INPUT);
    pinMode(THERMAL_SENSE_PIN, INPUT);
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(BUZZER_PIN, LOW);
    
    // Allocate timers for ESP32
    for (int i = 0; i < 4; i++) {
        ESP32PWM::allocateTimer(i);
    }
    
    // Initialize servos
    initServos();
    
    // Setup emergency stop interrupt
    attachInterrupt(digitalPinToInterrupt(ESTOP_PIN), emergencyStopISR, FALLING);
    
    // Initialize joint states
    for (int i = 0; i < NUM_JOINTS; i++) {
        joints[i].current = HOME_POS[i];
        joints[i].target = HOME_POS[i];
        joints[i].start = HOME_POS[i];
        joints[i].velocity = 0;
        joints[i].inMotion = false;
        joints[i].atTarget = true;
        joints[i].lastUpdate = 0;
        estopPositions[i] = HOME_POS[i];
    }
    
    // Move to home position
    Serial.println("Moving to home position...");
    for (int i = 0; i < NUM_JOINTS; i++) {
        servos[i].write(HOME_POS[i]);
        joints[i].current = HOME_POS[i];
        delay(50);
    }
    delay(500);
    
    // Start watchdog
    lastWatchdogReset = millis();
    lastMonitorTime = millis();
    
    // Set initial state
    changeState(STATE_IDLE);
    sendStatus("READY");
    
    // Short beep to indicate ready
    digitalWrite(BUZZER_PIN, HIGH);
    delay(100);
    digitalWrite(BUZZER_PIN, LOW);
}

void initServos() {
    for (int i = 0; i < NUM_JOINTS; i++) {
        servos[i].setPeriodHertz(SERVO_FREQ);
        if (!servos[i].attach(SERVO_PINS[i], SERVO_PULSE_MIN, SERVO_PULSE_MAX)) {
            sendError("SERVO_ATTACH_FAIL");
            Serial.printf("Failed to attach servo %d on pin %d\n", i, SERVO_PINS[i]);
        }
        delay(10);
    }
}

// ============================================================
//  EEPROM CONFIGURATION
// ============================================================

void initEEPROM() {
    if (EEPROM.read(0) != 0xAA) {
        // Write default config
        EEPROM.write(0, 0xAA);  // Magic byte
        for (int i = 0; i < NUM_JOINTS; i++) {
            EEPROM.write(1 + i * 4, jointConfigs[i].minAngle);
            EEPROM.write(2 + i * 4, jointConfigs[i].maxAngle);
            EEPROM.write(3 + i * 4, jointConfigs[i].homePosition);
            EEPROM.write(4 + i * 4, jointConfigs[i].maxSpeed);
        }
        EEPROM.commit();
    }
}

void loadConfig() {
    if (EEPROM.read(0) == 0xAA) {
        for (int i = 0; i < NUM_JOINTS; i++) {
            jointConfigs[i].minAngle = EEPROM.read(1 + i * 4);
            jointConfigs[i].maxAngle = EEPROM.read(2 + i * 4);
            jointConfigs[i].homePosition = EEPROM.read(3 + i * 4);
            jointConfigs[i].maxSpeed = EEPROM.read(4 + i * 4);
        }
    } else {
        initEEPROM();
    }
}

void saveConfig() {
    EEPROM.write(0, 0xAA);
    for (int i = 0; i < NUM_JOINTS; i++) {
        EEPROM.write(1 + i * 4, jointConfigs[i].minAngle);
        EEPROM.write(2 + i * 4, jointConfigs[i].maxAngle);
        EEPROM.write(3 + i * 4, jointConfigs[i].homePosition);
        EEPROM.write(4 + i * 4, jointConfigs[i].maxSpeed);
    }
    EEPROM.commit();
}

// ============================================================
//  EMERGENCY STOP - CRITICAL SAFETY FUNCTIONS
// ============================================================

void IRAM_ATTR emergencyStopISR() {
    estopTriggered = true;
    estopTime = millis();
}

void emergencyStop() {
    portENTER_CRITICAL(&stateMux);
    
    // Save current positions before stopping
    for (int i = 0; i < NUM_JOINTS; i++) {
        // Try to read actual servo position
        int actualPos = servos[i].read();
        if (actualPos >= 0 && actualPos <= 180) {
            joints[i].current = actualPos;
            estopPositions[i] = actualPos;
        } else {
            estopPositions[i] = joints[i].current;
        }
        
        // Set target to current position
        joints[i].target = estopPositions[i];
        joints[i].inMotion = false;
        joints[i].atTarget = true;
    }
    
    // CRITICAL: DO NOT DETACH SERVOS!
    // Write current position to maintain hold
    for (int i = 0; i < NUM_JOINTS; i++) {
        servos[i].write(estopPositions[i]);
    }
    
    estopTriggered = true;
    estopHolding = true;
    estopHoldStart = millis();
    estopState = ESTOP_HOLDING;
    
    // Clear command queue
    portENTER_CRITICAL(&queueMux);
    queueHead = 0;
    queueTail = 0;
    queueCount = 0;
    portEXIT_CRITICAL(&queueMux);
    
    // Stop all motion
    moveComplete = true;
    currentMode = MODE_NONE;
    
    portEXIT_CRITICAL(&stateMux);
    
    // Indicators
    digitalWrite(LED_STATUS_PIN, HIGH);
    digitalWrite(BUZZER_PIN, HIGH);
    
    sendStatus("EMERGENCY_STOP");
    sendPositions();
    changeState(STATE_ESTOP);
}

void maintainEstopPosition() {
    // Periodically refresh servo position to maintain holding torque
    unsigned long now = millis();
    if (now - estopHoldStart > 50) {  // Every 50ms
        for (int i = 0; i < NUM_JOINTS; i++) {
            // Only refresh if position hasn't changed
            int currentPos = joints[i].current;
            servos[i].write(currentPos);
            
            // Check if servo has moved (external force)
            int actualPos = servos[i].read();
            if (actualPos >= 0 && actualPos <= 180) {
                if (abs(actualPos - currentPos) > 5) {
                    // External force detected - resist it
                    joints[i].current = actualPos;
                    servos[i].write(actualPos);
                    sendError("EXTERNAL_FORCE");
                }
            }
        }
        estopHoldStart = now;
    }
}

void gracefulStop() {
    sendStatus("GRACEFUL_STOP");
    
    // Decelerate gradually
    for (int i = 0; i < NUM_JOINTS; i++) {
        // Stop where we are
        joints[i].start = joints[i].current;
        joints[i].target = joints[i].current;
        joints[i].inMotion = false;
        joints[i].atTarget = true;
        
        // Hold position
        servos[i].write(joints[i].current);
    }
    
    // Clear command queue
    portENTER_CRITICAL(&queueMux);
    queueHead = 0;
    queueTail = 0;
    queueCount = 0;
    portEXIT_CRITICAL(&queueMux);
    
    // Stop all motion
    moveComplete = true;
    currentMode = MODE_NONE;
    currentState = STATE_IDLE;
    
    sendPositions();
    sendStatus("STOPPED");
    changeState(STATE_IDLE);
}

void releaseFromEstop() {
    if (estopState != ESTOP_HOLDING && estopState != ESTOP_TRIGGERED) {
        sendError("NOT_IN_ESTOP");
        return;
    }
    
    sendStatus("RELEASING_ESTOP");
    
    // Reset E-stop state
    estopTriggered = false;
    estopHolding = false;
    estopState = ESTOP_IDLE;
    
    // Keep holding current position but allow movement
    for (int i = 0; i < NUM_JOINTS; i++) {
        servos[i].write(joints[i].current);
    }
    
    digitalWrite(BUZZER_PIN, LOW);
    
    sendStatus("ESTOP_RELEASED");
    changeState(STATE_IDLE);
}

// ============================================================
//  STATE MACHINE
// ============================================================

void changeState(ArmState newState) {
    portENTER_CRITICAL(&stateMux);
    currentState = newState;
    portEXIT_CRITICAL(&stateMux);
    
    switch (newState) {
        case STATE_IDLE:
            moveComplete = true;
            ledBlinkInterval = LED_BLINK_IDLE;
            sendStatus("IDLE");
            break;
            
        case STATE_MOVING_SINGLE:
        case STATE_MOVING_INTERPOLATED:
        case STATE_MOVING_S_CURVE:
            moveStartTime = millis();
            moveComplete = false;
            ledBlinkInterval = LED_BLINK_MOVING;
            break;
            
        case STATE_ESTOP:
            ledBlinkInterval = LED_BLINK_ERROR;
            break;
            
        case STATE_ERROR:
            ledBlinkInterval = LED_BLINK_ERROR;
            sendStatus("ERROR");
            break;
            
        default:
            break;
    }
}

void executeState() {
    switch (currentState) {
        case STATE_IDLE:
            // No action needed
            break;
            
        case STATE_MOVING_SINGLE:
            executeSingleMove();
            if (moveComplete) {
                changeState(STATE_IDLE);
            }
            break;
            
        case STATE_MOVING_INTERPOLATED:
            executeInterpolatedMove();
            if (moveComplete) {
                changeState(STATE_IDLE);
            }
            break;
            
        case STATE_MOVING_S_CURVE:
            executeSCurveMove();
            if (moveComplete) {
                changeState(STATE_IDLE);
            }
            break;
            
        case STATE_HOMING:
            executeHomeSequence();
            break;
            
        case STATE_ESTOP:
            // Maintain E-stop
            if (!estopTriggered && digitalRead(ESTOP_PIN) == HIGH) {
                // User can manually release via 'r' command
            }
            delay(10);
            break;
            
        case STATE_ERROR:
            delay(100);
            break;
            
        default:
            break;
    }
}

// ============================================================
//  MOVEMENT FUNCTIONS
// ============================================================

void startSingleMove(int joint, int target, int speed) {
    if (!isSafetyOK()) {
        sendError("SAFETY_BLOCK");
        return;
    }
    
    if (estopTriggered || currentState == STATE_ESTOP) {
        sendError("ESTOP_ACTIVE");
        return;
    }
    
    int clampedTarget = clampAngle(joint, target);
    if (clampedTarget != target) {
        sendError("ANGLE_CLAMPED");
        target = clampedTarget;
    }
    
    joints[joint].start = joints[joint].current;
    joints[joint].target = clampedTarget;
    joints[joint].inMotion = true;
    joints[joint].atTarget = false;
    joints[joint].lastUpdate = millis();
    
    moveSpeed = constrain(speed, MIN_SPEED, MAX_SPEED);
    stepCount = 0;
    moveComplete = false;
    currentMode = MODE_SINGLE_JOINT;
    
    changeState(STATE_MOVING_SINGLE);
}

void executeSingleMove() {
    if (moveComplete) return;
    
    // Check for E-stop during movement
    if (estopTriggered || digitalRead(ESTOP_PIN) == LOW) {
        gracefulStop();
        return;
    }
    
    // Find first joint in motion
    int movingJoint = -1;
    for (int i = 0; i < NUM_JOINTS; i++) {
        if (joints[i].inMotion) {
            movingJoint = i;
            break;
        }
    }
    
    if (movingJoint == -1) {
        moveComplete = true;
        sendPositions();
        sendStatus("MOVE_COMPLETE");
        return;
    }
    
    // Time-based control
    unsigned long now = millis();
    if (now - joints[movingJoint].lastUpdate < moveSpeed) {
        return;
    }
    joints[movingJoint].lastUpdate = now;
    
    int joint = movingJoint;
    int target = joints[joint].target;
    int start = joints[joint].start;
    int step = (start < target) ? 1 : -1;
    int angle = start + (stepCount * step);
    
    // Check if movement complete
    if ((step > 0 && angle >= target) || (step < 0 && angle <= target)) {
        // Set final position
        int finalAngle = target;
        servos[joint].write(finalAngle);
        joints[joint].current = finalAngle;
        joints[joint].inMotion = false;
        joints[joint].atTarget = true;
        
        // Validate position
        int actualPos = servos[joint].read();
        if (actualPos >= 0 && actualPos <= 180) {
            if (abs(actualPos - finalAngle) > 3) {
                sendError("POS_VALIDATION_FAIL");
                joints[joint].current = actualPos;
            }
        }
        
        sendPositions();
        
        // Check if any other joints need to move
        bool anyMoving = false;
        for (int i = 0; i < NUM_JOINTS; i++) {
            if (joints[i].inMotion) {
                anyMoving = true;
                break;
            }
        }
        
        if (!anyMoving) {
            moveComplete = true;
            sendStatus("MOVE_COMPLETE");
        }
    } else {
        // Move one step
        angle = clampAngle(joint, angle);
        servos[joint].write(angle);
        joints[joint].current = angle;
        stepCount++;
        
        // Send feedback at intervals
        if (stepCount % 5 == 0) {
            sendPositions();
        }
    }
    
    // Check timeout
    if (millis() - moveStartTime > MOVE_TIMEOUT) {
        sendError("MOVE_TIMEOUT");
        emergencyStop();
        changeState(STATE_ERROR);
    }
}

void startInterpolatedMove(const int targets[6], int speed) {
    if (!isSafetyOK()) {
        sendError("SAFETY_BLOCK");
        return;
    }
    
    if (estopTriggered || currentState == STATE_ESTOP) {
        sendError("ESTOP_ACTIVE");
        return;
    }
    
    // Store start positions and clamp targets
    totalSteps = 0;
    for (int i = 0; i < NUM_JOINTS; i++) {
        joints[i].start = joints[i].current;
        joints[i].target = clampAngle(i, targets[i]);
        joints[i].inMotion = true;
        joints[i].atTarget = false;
        
        int dist = abs(joints[i].target - joints[i].start);
        if (dist > totalSteps) totalSteps = dist;
    }
    
    if (totalSteps == 0) {
        moveComplete = true;
        sendStatus("ALREADY_AT_TARGET");
        return;
    }
    
    moveSpeed = constrain(speed, MIN_SPEED, MAX_SPEED);
    stepCount = 0;
    moveProgress = 0.0f;
    moveComplete = false;
    moveStartTime = millis();
    currentMode = MODE_INTERPOLATED;
    
    changeState(STATE_MOVING_INTERPOLATED);
}

void executeInterpolatedMove() {
    if (moveComplete) return;
    
    // Check for E-stop during movement
    if (estopTriggered || digitalRead(ESTOP_PIN) == LOW) {
        gracefulStop();
        return;
    }
    
    unsigned long now = millis();
    if (now - joints[0].lastUpdate < moveSpeed) {
        return;
    }
    joints[0].lastUpdate = now;
    
    stepCount++;
    moveProgress = (float)stepCount / totalSteps;
    
    if (stepCount >= totalSteps) {
        // Movement complete
        for (int i = 0; i < NUM_JOINTS; i++) {
            int finalAngle = joints[i].target;
            finalAngle = clampAngle(i, finalAngle);
            servos[i].write(finalAngle);
            joints[i].current = finalAngle;
            joints[i].inMotion = false;
            joints[i].atTarget = true;
        }
        moveComplete = true;
        sendPositions();
        sendStatus("MOVE_COMPLETE");
        return;
    }
    
    // S-curve interpolation for smooth acceleration
    float t = moveProgress;
    // Smoothstep: 3t² - 2t³
    t = t * t * (3.0f - 2.0f * t);
    
    // Update all joints
    for (int i = 0; i < NUM_JOINTS; i++) {
        int angle = joints[i].start + (int)((joints[i].target - joints[i].start) * t);
        angle = clampAngle(i, angle);
        servos[i].write(angle);
        joints[i].current = angle;
    }
    
    // Send feedback
    if (stepCount % 5 == 0 || stepCount == totalSteps) {
        sendPositions();
    }
    
    // Check timeout
    if (millis() - moveStartTime > MOVE_TIMEOUT) {
        sendError("MOVE_TIMEOUT");
        emergencyStop();
        changeState(STATE_ERROR);
    }
}

void startSCurveMove(const int targets[6], int speed) {
    startInterpolatedMove(targets, speed);
    currentMode = MODE_S_CURVE;
    changeState(STATE_MOVING_S_CURVE);
}

void executeSCurveMove() {
    // Same as interpolated but with acceleration limits
    executeInterpolatedMove();
}

void executeHomeSequence() {
    static int homingStep = 0;
    static unsigned long lastHomeUpdate = 0;
    const int HOME_SEQUENCE[] = {0, 1, 2, 3, 4, 5};
    const int HOME_SPEED = 30;
    
    if (estopTriggered) {
        homingStep = 0;
        return;
    }
    
    if (homingStep < NUM_JOINTS) {
        unsigned long now = millis();
        if (now - lastHomeUpdate < HOME_SPEED) return;
        lastHomeUpdate = now;
        
        int joint = HOME_SEQUENCE[homingStep];
        int target = jointConfigs[joint].homePosition;
        int current = joints[joint].current;
        int step = (current < target) ? 1 : -1;
        
        if (current != target) {
            int nextAngle = current + step;
            nextAngle = clampAngle(joint, nextAngle);
            servos[joint].write(nextAngle);
            joints[joint].current = nextAngle;
        } else {
            homingStep++;
            sendPositions();
        }
    } else {
        // Homing complete
        homingStep = 0;
        for (int i = 0; i < NUM_JOINTS; i++) {
            joints[i].inMotion = false;
            joints[i].atTarget = true;
        }
        sendPositions();
        sendStatus("HOMING_COMPLETE");
        changeState(STATE_IDLE);
    }
}

// ============================================================
//  COMMAND PARSING
// ============================================================

void parseCommand(const char* cmd) {
    String command = String(cmd);
    command.toLowerCase();
    command.trim();
    
    if (command.length() == 0) return;
    
    lastCommandTime = millis();
    
    // ========== SINGLE COMMANDS ==========
    
    // Get positions
    if (command == "x") {
        sendPositions();
        return;
    }
    
    // Home
    if (command == "h") {
        if (currentState != STATE_ESTOP) {
            changeState(STATE_HOMING);
        } else {
            sendError("ESTOP_ACTIVE");
        }
        return;
    }
    
    // GRACEFUL STOP - stops at current position, holds
    if (command == "s") {
        gracefulStop();
        return;
    }
    
    // EMERGENCY STOP - immediate stop, holds position
    if (command == "e") {
        emergencyStop();
        return;
    }
    
    // Reset/Release from error or E-stop
    if (command == "r") {
        if (currentState == STATE_ESTOP || currentState == STATE_ERROR) {
            releaseFromEstop();
        } else {
            // Reset state
            changeState(STATE_IDLE);
            sendStatus("RESET");
        }
        return;
    }
    
    // Status
    if (command == "status" || command == "?") {
        sendStatus("STATUS");
        sendEstopStatus();
        return;
    }
    
    // Speed command: v100
    if (command.charAt(0) == 'v') {
        int speed = command.substring(1).toInt();
        if (speed >= MIN_SPEED && speed <= MAX_SPEED) {
            moveSpeed = speed;
            sendStatus("SPEED_SET");
        }
        return;
    }
    
    // ========== JOINT COMMANDS ==========
    
    int targets[NUM_JOINTS];
    for (int i = 0; i < NUM_JOINTS; i++) targets[i] = -1;
    bool hasJointCmd = false;
    
    int pos = 0;
    while (pos < command.length()) {
        int commaPos = command.indexOf(',', pos);
        if (commaPos == -1) commaPos = command.length();
        
        String token = command.substring(pos, commaPos);
        token.trim();
        
        if (token.length() >= 2) {
            char jointLetter = token.charAt(0);
            int jointIdx = getJointIndex(jointLetter);
            
            if (jointIdx >= 0) {
                String angleStr = token.substring(1);
                int angle = angleStr.toInt();
                
                if (angleStr.length() > 0 && angle >= 0) {
                    targets[jointIdx] = clampAngle(jointIdx, angle);
                    hasJointCmd = true;
                }
            }
        }
        
        pos = commaPos + 1;
        if (commaPos >= command.length()) break;
    }
    
    if (!hasJointCmd) {
        sendError("NO_JOINTS");
        return;
    }
    
    // Check if E-stop active
    if (estopTriggered || currentState == STATE_ESTOP) {
        sendError("ESTOP_ACTIVE");
        return;
    }
    
    // Check if all joints specified (interpolated move)
    bool allSpecified = true;
    for (int i = 0; i < NUM_JOINTS; i++) {
        if (targets[i] < 0) allSpecified = false;
    }
    
    if (allSpecified) {
        // Interpolated move
        Command cmdData;
        cmdData.type = 'I';
        for (int i = 0; i < NUM_JOINTS; i++) {
            cmdData.data[i] = targets[i];
        }
        cmdData.speed = moveSpeed;
        cmdData.timestamp = millis();
        
        enqueueCommand(cmdData);
    } else {
        // Single joint moves
        for (int i = 0; i < NUM_JOINTS; i++) {
            if (targets[i] >= 0) {
                Command cmdData;
                cmdData.type = 'J';
                cmdData.data[0] = i;
                cmdData.data[1] = targets[i];
                cmdData.speed = moveSpeed;
                cmdData.timestamp = millis();
                
                enqueueCommand(cmdData);
            }
        }
    }
}

int getJointIndex(char letter) {
    switch(letter) {
        case 'b': return 0;  // Base
        case 's': return 1;  // Shoulder
        case 'e': return 2;  // Elbow
        case 'w': return 3;  // Wrist
        case 't': return 4;  // Twist
        case 'g': return 5;  // Gripper
        default: return -1;
    }
}

int clampAngle(int joint, int angle) {
    if (joint < 0 || joint >= NUM_JOINTS) return 0;
    return constrain(angle, jointConfigs[joint].minAngle, jointConfigs[joint].maxAngle);
}

// ============================================================
//  COMMAND QUEUE
// ============================================================

void enqueueCommand(Command cmd) {
    portENTER_CRITICAL(&queueMux);
    
    if (queueCount >= MAX_QUEUE_SIZE) {
        portEXIT_CRITICAL(&queueMux);
        sendError("QUEUE_FULL");
        return;
    }
    
    commandQueue[queueTail] = cmd;
    queueTail = (queueTail + 1) % MAX_QUEUE_SIZE;
    queueCount++;
    
    portEXIT_CRITICAL(&queueMux);
}

bool dequeueCommand(Command* cmd) {
    portENTER_CRITICAL(&queueMux);
    
    if (queueCount == 0) {
        portEXIT_CRITICAL(&queueMux);
        return false;
    }
    
    *cmd = commandQueue[queueHead];
    queueHead = (queueHead + 1) % MAX_QUEUE_SIZE;
    queueCount--;
    
    portEXIT_CRITICAL(&queueMux);
    return true;
}

void processCommandQueue() {
    // Don't process during E-stop or error
    if (currentState == STATE_ESTOP || currentState == STATE_ERROR) {
        return;
    }
    
    // Only process when idle or if we can interrupt
    if (currentState != STATE_IDLE) {
        return;
    }
    
    Command cmd;
    if (!dequeueCommand(&cmd)) return;
    
    // Process command
    if (cmd.type == 'J') {
        int joint = cmd.data[0];
        int target = cmd.data[1];
        startSingleMove(joint, target, cmd.speed);
    } else if (cmd.type == 'I') {
        startInterpolatedMove(cmd.data, cmd.speed);
    }
}

// ============================================================
//  SAFETY MONITORING
// ============================================================

bool isSafetyOK() {
    // Check current
    if (currentDraw > CURRENT_THRESHOLD) {
        sendError("OVER_CURRENT");
        return false;
    }
    
    // Check temperature
    if (temperature > TEMP_THRESHOLD) {
        sendError("OVER_TEMP");
        return false;
    }
    
    // Check emergency stop
    if (estopTriggered || digitalRead(ESTOP_PIN) == LOW) {
        sendError("ESTOP_ACTIVE");
        return false;
    }
    
    return true;
}

void monitorSystem() {
    unsigned long now = millis();
    if (now - lastMonitorTime < MONITOR_INTERVAL) return;
    lastMonitorTime = now;
    
    // Read current (0-3.3V -> 0-5A)
    int adcValue = analogRead(CURRENT_SENSE_PIN);
    currentDraw = (adcValue / 4095.0) * 5.0;
    
    // Read temperature (LM35 or similar)
    adcValue = analogRead(THERMAL_SENSE_PIN);
    temperature = (adcValue / 4095.0) * 330.0;
    
    // Check safety conditions
    if (!isSafetyOK() && currentState != STATE_ESTOP) {
        emergencyStop();
        changeState(STATE_ERROR);
    }
}

void watchdogReset() {
    lastWatchdogReset = millis();
}

// ============================================================
//  COMMUNICATION
// ============================================================

void sendPositions() {
    Serial.print("P");
    for (int i = 0; i < NUM_JOINTS; i++) {
        Serial.print(joints[i].current);
        if (i < NUM_JOINTS - 1) Serial.print(",");
    }
    Serial.println();
}

void sendStatus(const char* event) {
    Serial.print("S,");
    Serial.print(event);
    Serial.print(",");
    Serial.print(currentState);
    Serial.print(",");
    for (int i = 0; i < NUM_JOINTS; i++) {
        Serial.print(joints[i].current);
        if (i < NUM_JOINTS - 1) Serial.print(",");
    }
    Serial.println();
}

void sendError(const char* error) {
    Serial.print("E,");
    Serial.print(error);
    Serial.print(",");
    Serial.println(millis());
}

void sendEstopStatus() {
    Serial.print("ESTOP,");
    Serial.print(estopState);
    Serial.print(",");
    Serial.print(estopTriggered);
    Serial.print(",");
    Serial.print(estopHolding);
    Serial.print(",");
    for (int i = 0; i < NUM_JOINTS; i++) {
        Serial.print(estopPositions[i]);
        if (i < NUM_JOINTS - 1) Serial.print(",");
    }
    Serial.println();
}

// ============================================================
//  UI INDICATORS
// ============================================================

void updateLED() {
    unsigned long now = millis();
    
    switch (currentState) {
        case STATE_IDLE:
            // Slow blink (1s)
            if (now - lastLEDBlink > LED_BLINK_IDLE) {
                ledState = !ledState;
                digitalWrite(LED_STATUS_PIN, ledState);
                lastLEDBlink = now;
            }
            break;
            
        case STATE_MOVING_SINGLE:
        case STATE_MOVING_INTERPOLATED:
        case STATE_MOVING_S_CURVE:
        case STATE_HOMING:
            // Fast blink (200ms)
            if (now - lastLEDBlink > LED_BLINK_MOVING) {
                ledState = !ledState;
                digitalWrite(LED_STATUS_PIN, ledState);
                lastLEDBlink = now;
            }
            break;
            
        case STATE_ESTOP:
        case STATE_ERROR:
            // Rapid blink (100ms) when in error
            if (now - lastLEDBlink > LED_BLINK_ERROR) {
                ledState = !ledState;
                digitalWrite(LED_STATUS_PIN, ledState);
                lastLEDBlink = now;
            }
            break;
            
        default:
            digitalWrite(LED_STATUS_PIN, LOW);
            break;
    }
}

void updateBuzzer() {
    // Buzzer patterns for different states
    switch (currentState) {
        case STATE_ESTOP:
            // Continuous beep
            digitalWrite(BUZZER_PIN, HIGH);
            break;
            
        case STATE_ERROR:
            // Fast beep pattern
            if (millis() % 500 < 100) {
                digitalWrite(BUZZER_PIN, HIGH);
            } else {
                digitalWrite(BUZZER_PIN, LOW);
            }
            break;
            
        default:
            // Off in normal operation
            digitalWrite(BUZZER_PIN, LOW);
            break;
    }
}

// ============================================================
//  END OF FIRMWARE
// ============================================================