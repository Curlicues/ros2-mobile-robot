#include <Arduino.h>
// #include <LiquidCrystal_I2C.h>

// #include "esp-now.h"
// #include "lcd_display.h"

#define LEFT_MOTOR_A 41   // Цифровой выход (левый мотор). Если 0 - едем вперед
#define LEFT_MOTOR_B 42   // Цифровой выход (левый мотор). Если 0 - едем назад
#define RIGHT_MOTOR_A 40  // Цифровой выход (правый мотор). Если 0 - едем вперед
#define RIGHT_MOTOR_B 39

#define LEFT_ENCODER_A 16
#define LEFT_ENCODER_B 15
#define RIGHT_ENCODER_A 4
#define RIGHT_ENCODER_B 5

#define LEFT_PWM 1
#define RIGHT_PWM 38
#define LEFT_CHANNEL 0
#define RIGHT_CHANNEL 1
/**
 * Глобальные переменные для хранения текущего счёта тиков (импульсов)
 * энкодеров. Используется тип long, т.к. значения могут быть достаточно
 * большими при длительной работе. Ключевое слово volatile указывает, что данные
 * могут изменяться асинхронно (в прерываниях).
 */
volatile long left_encoder_value = 0;
volatile long right_encoder_value = 0;
long last_left_encoder = 0;
long last_right_encoder = 0;

long last_speed_left_encoder = 0, last_speed_right_encoder = 0;
// float leftWheelSpeed = 0.0, rightWheelSpeed = 0.0;
float vlSpeedFiltered = 0.0, vrSpeedFiltered = 0.0;
uint32_t lastSpeedTime = 0;

float targetLeftWheelSpeed = 0, targetRightWheelSpeed = 0;

float xPos = 0.0, yPos = 0.0, theta = 0.0;

const float WHEEL_DIAMETER = 67.0;
const float WHEEL_BASE = 187.0;
const float ENCODER_RESOLUTION = 616.0;
const float MM_PER_TICK = (PI * WHEEL_DIAMETER) / ENCODER_RESOLUTION;
const float ALPHA = 0.2;  // Коэффициент фильтрации скорости

// Глобальные коэффициенты PID – их можно обновлять через UART
float pidKp = 0.1;
float pidKi = 0.3;
float pidKd = 0;
float pidKff = 0.48;

// Глобальные PID-состояния
float errorLeftIntegral = 0;
float errorRightIntegral = 0;
float prevErrorLeft = 0;
float prevErrorRight = 0;
uint32_t lastPIDTime = 0;

// Переменные компенсации прямолинейного движения
bool goingStraight =
    false;  // Флаг, указывающий, что робот едет прямо (угловая скорость ≈ 0)
long leftBase =
    0;  // Значение left_encoder_value в момент начала прямолинейного движения
long rightBase =
    0;  // Значение right_encoder_value в момент начала прямолинейного движения

float distanceOverMovement = 0.0;
float prevXPos = 0.0, prevYPos = 0.0, prevTheta = 0.0;
float commandDistance = 0.0;

void processCommand(String command);
void setMotorsPWM(int leftA, int leftB, int rightA, int rightB);
void setRobotVelocity(float linearVelocity, float angularVelocity);
bool parseSetCoeff(const String& command, float* Kp, float* Ki, float* Kd,
                   float* Kff);
bool parseSetPWM(const String& command, int* leftA_PWM, int* leftB_PWM,
                 int* rightA_PWM, int* rightB_PWM);
bool parseSetPose(const String& command, float* x, float* y, float* th);
bool parseSetSpeed(const String& command, int* speedLeft, int* speedRight);
bool parseSetRobotVelocity(const String& command, float* linearVelocity,
                           float* angularVelocity);
bool parseMotionParameter(const String& command, float* distance);
void computeWheelsPID();
void updateOdometry();
void computeSpeed();
void resetPID();
void computeDistance();

/**
 * Обработчики прерываний для энкодеров:
 * - left_interrupt() изменяет счётчик левого энкодера в зависимости от
 * состояния второго канала (LEFT_ENCODER_B).
 * - right_interrupt() аналогично обрабатывает импульсы правого энкодера,
 * используя RIGHT_ENCODER_B.
 *
 * Логика:
 *   Если на втором канале энкодера HIGH — увеличиваем счётчик, иначе
 * уменьшаем. Это классический способ определения направления вращения по
 * двум каналам энкодера.
 */
void left_interrupt() {
  digitalRead(LEFT_ENCODER_B) ? left_encoder_value++ : left_encoder_value--;
}
void right_interrupt() {
  digitalRead(RIGHT_ENCODER_B) ? right_encoder_value++ : right_encoder_value--;
}

void setup() {
  Serial.begin(115200);
  delay(1000);
  Serial.println("System started");

  /**
   * Подключение функций-прерываний (interrupt service routines, ISR) к выводам
   * энкодеров. digitalPinToInterrupt(ПИН) преобразует номер пина в номер
   * прерывания, которое мы хотим отлавливать. Событие RISING означает вызов
   * прерывания при переходе сигнала с LOW на HIGH.
   */
  attachInterrupt(digitalPinToInterrupt(LEFT_ENCODER_A), left_interrupt,
                  RISING);
  attachInterrupt(digitalPinToInterrupt(RIGHT_ENCODER_A), right_interrupt,
                  RISING);

  // Настройка выводов для управления моторами как выходы (OUTPUT).
  pinMode(LEFT_MOTOR_A, OUTPUT);
  pinMode(LEFT_MOTOR_B, OUTPUT);
  pinMode(RIGHT_MOTOR_A, OUTPUT);
  pinMode(RIGHT_MOTOR_B, OUTPUT);

  digitalWrite(LEFT_MOTOR_A, HIGH);
  digitalWrite(LEFT_MOTOR_B, LOW);
  digitalWrite(RIGHT_MOTOR_A, HIGH);
  digitalWrite(RIGHT_MOTOR_B, LOW);

  // Настройка выводов энкодеров как входы (INPUT).
  pinMode(LEFT_ENCODER_A, INPUT);
  pinMode(LEFT_ENCODER_B, INPUT);
  pinMode(RIGHT_ENCODER_A, INPUT);
  pinMode(RIGHT_ENCODER_B, INPUT);

  ledcSetup(LEFT_CHANNEL, 1000, 8);  // 8 бит = значения от 0 до 255
  ledcAttachPin(LEFT_PWM, LEFT_CHANNEL);
  ledcSetup(RIGHT_CHANNEL, 1000, 8);
  ledcAttachPin(RIGHT_PWM, RIGHT_CHANNEL);
}

void loop() {
  if (Serial.available()) {
    String command = Serial.readStringUntil('\n');
    processCommand(command);
  }

  static uint32_t PIDTimer = 0;
  if (millis() - PIDTimer > 50) {
    computeSpeed();
    updateOdometry();
    computeWheelsPID();
    PIDTimer = millis();
  }

  static uint32_t printTimer = 0;
  if (millis() - printTimer > 200) {
    if (commandDistance<=distanceOverMovement):
      setMotorsPWM(0, 0, 0, 0);
    Serial.printf("POS X=%.2f Y=%.2f Th=%.2f ", xPos, yPos, theta);
    Serial.printf("ENC L=%ld R=%ld ", left_encoder_value, right_encoder_value);
    Serial.printf("SPD L=%.2f mm/s R=%.2f mm/s\n", vlSpeedFiltered,
                  vrSpeedFiltered);
    Serial.printf("Target L=%.2f mm/s R=%.2f mm/s\n", targetLeftWheelSpeed,
                  targetRightWheelSpeed);
    Serial.printf("Last Distance=%.2f m\n", distanceOverMovement);
    computeDistance();

    printTimer = millis();
    // if(targetLeftWheelSpeed<0.01)
    //   targetLeftWheelSpeed = 0;
    // if(targetRightWheelSpeed<0.01)
    //   targetRightWheelSpeed = 0;
  }
}

void computeWheelsPID() {
  // Ограничение интегральной составляющей (anti-windup)
  const float integralLimit = 100.0;

  // Добавляем переменные для отслеживания предыдущих целевых скоростей
  static float lastTargetLeft = 0.0;
  static float lastTargetRight = 0.0;

  // Сброс интегральной составляющей при изменении целевой скорости
  // (anti-windup)
  if (targetLeftWheelSpeed != lastTargetLeft) {
    resetPID();
    lastTargetLeft = targetLeftWheelSpeed;
  }
  if (targetRightWheelSpeed != lastTargetRight) {
    resetPID();
    lastTargetRight = targetRightWheelSpeed;
  }
  if (targetLeftWheelSpeed == 0 && targetRightWheelSpeed == 0) {
    resetPID();
  }

  // Вычисляем интервал dt (в секундах)
  uint32_t now = millis();
  float dt = (now - lastPIDTime) / 1000.0f;
  // Если dt слишком мал, задаём минимальное значение, чтобы избежать деления на
  // 0
  if (dt < 0.001f) dt = 0.001f;
  lastPIDTime = now;

  // Ошибки для левого и правого колес: разница между требуемой и измеренной
  // скоростью (в мм/с)
  float errorLeft = targetLeftWheelSpeed - vlSpeedFiltered;
  float errorRight = targetRightWheelSpeed - vrSpeedFiltered;

  // Обновляем интегральную составляющую
  errorLeftIntegral += errorLeft * dt;
  errorRightIntegral += errorRight * dt;
  // Ограничиваем интеграл, чтобы избежать «windup»
  errorLeftIntegral =
      constrain(errorLeftIntegral, -integralLimit, integralLimit);
  errorRightIntegral =
      constrain(errorRightIntegral, -integralLimit, integralLimit);

  // Вычисляем производную ошибки
  float derivativeLeft = (errorLeft - prevErrorLeft) / dt;
  float derivativeRight = (errorRight - prevErrorRight) / dt;

  // Сохраняем текущие ошибки для следующего цикла
  prevErrorLeft = errorLeft;
  prevErrorRight = errorRight;

  // Вычисляем PID-выход для каждого колеса
  float pidLeft =
      pidKp * errorLeft + pidKi * errorLeftIntegral + pidKd * derivativeLeft;
  float pidRight =
      pidKp * errorRight + pidKi * errorRightIntegral + pidKd * derivativeRight;

  // Добавляем feedforward для улучшения динамики управления
  float outputLeft = pidLeft + pidKff * targetLeftWheelSpeed;
  float outputRight = pidRight + pidKff * targetRightWheelSpeed;

  // --- Компенсация прямолинейного движения ---
  if (goingStraight && fabs(targetLeftWheelSpeed) > 1.0 &&
      fabs(targetRightWheelSpeed) > 1.0) {
    // Вычисляем накопленное смещение от базового значения, зафиксированного при
    // старте прямолинейного движения
    long leftTicks = left_encoder_value - leftBase;
    long rightTicks = right_encoder_value - rightBase;
    long diff = leftTicks -
                rightTicks;  // если diff > 0, левое колесо продвинулось дальше
    float KencStraight = 3.0f;  // Подберите опытным путём
    float corr = KencStraight * (float)diff;
    // Применяем корректировку: по 50% для каждого колеса
    outputLeft -= corr * 0.5f;
    outputRight += corr * 0.5f;
  }
  // --- Конец компенсации ---

  // Преобразуем рассчитанный выход в значения ШИМ для управления направлением и
  // скоростью. Если выход положительный – движение вперёд, если отрицательный –
  // назад.
  int leftA_PWM = 0, leftB_PWM = 0;
  int rightA_PWM = 0, rightB_PWM = 0;

  if (outputLeft >= 0) {
    leftA_PWM = 0;
    leftB_PWM = constrain((int)outputLeft, 0, 255);
  } else {
    leftA_PWM = constrain((int)(-outputLeft), 0, 255);
    leftB_PWM = 0;
  }

  if (outputRight >= 0) {
    rightA_PWM = 0;
    rightB_PWM = constrain((int)outputRight, 0, 255);
  } else {
    rightA_PWM = constrain((int)(-outputRight), 0, 255);
    rightB_PWM = 0;
  }

  // Передаём рассчитанные значения ШИМ в моторы
  setMotorsPWM(leftA_PWM, leftB_PWM, rightA_PWM, rightB_PWM);
}

void processCommand(String command) {
  distanceOverMovement = 0.0, prevXPos = xPos, prevYPos = yPos, prevTheta = theta;
  
  command.trim();
  if (command.startsWith("SET_PWM")) {
    int leftA_PWM = 0, leftB_PWM = 0, rightA_PWM = 0, rightB_PWM = 0;
    if (parseSetPWM(command, &leftA_PWM, &leftB_PWM, &rightA_PWM,
                    &rightB_PWM)) {
      targetLeftWheelSpeed =
          leftA_PWM > leftB_PWM ? -leftA_PWM / pidKff : leftB_PWM / pidKff;
      targetRightWheelSpeed =
          rightA_PWM > rightB_PWM ? -rightA_PWM / pidKff : rightB_PWM / pidKff;
      setMotorsPWM(leftA_PWM, leftB_PWM, rightA_PWM, rightB_PWM);
      Serial.print("OK: Set PWM");
    }
    return;
  } else if (command.startsWith("SET_POSE")) {
    float x, y, th;
    if (parseSetPose(command, &x, &y, &th)) {
      xPos = x;
      yPos = y;
      theta = th;
      Serial.println("OK: Pose set");
    }
  } else if (command.startsWith("SET_WHEELS_SPEED")) {
    int leftSpeed = 0, rightSpeed = 0;
    if (parseSetSpeed(command, &leftSpeed, &rightSpeed)) {
      targetLeftWheelSpeed = leftSpeed, targetRightWheelSpeed = rightSpeed;
    }
    return;
  } else if (command.startsWith("SET_COEFF")) {
    float newKp, newKi, newKd, newKff;
    if (parseSetCoeff(command, &newKp, &newKi, &newKd, &newKff)) {
      pidKp = newKp;
      pidKi = newKi;
      pidKd = newKd;
      pidKff = newKff;
      Serial.println("OK: Coefficients updated");
    } else {
      Serial.println("ERROR: Invalid coefficients");
    }
  } else if (command.startsWith("SET_ROBOT_VELOCITY")) {
    float linVel = 0.0, angVel = 0.0;
    if (parseSetRobotVelocity(command, &linVel, &angVel)) {
      setRobotVelocity(linVel, angVel);
      Serial.println("OK: Robot velocity set");
    } else {
      Serial.println("ERROR: Invalid robot velocity command");
    }
  } else if (command.startsWith("FRONT")) {
    if (parseMotionParameter(command, &commandDistance)) {
      Serial.println("OK: <<FRONT>> command is running!");
    } else {
      Serial.println("ERROR: Invalid robot velocity command");
    }
    float linVel = 20.0, angVel = 0.0;
    setRobotVelocity(linVel, angVel);
  } else if (command.startsWith("BACK")) {
    if (parseMotionParameter(command, &commandDistance)) {
      Serial.println("OK: <<BACK>> command is running!");
    } else {
      Serial.println("ERROR: Invalid robot velocity command");
    }
    float linVel = -20.0, angVel = 0.0;
    setRobotVelocity(linVel, angVel);
  } else if (command.startsWith("ROTATE_LEFT")) {
    if (parseMotionParameter(command, &commandDistance)) {
      Serial.println("OK: <<ROTATE_LEFT>> command is running!");
    } else {
      Serial.println("ERROR: Invalid robot velocity command");
    }
    float linVel = 0.0, angVel = 1.0;
    setRobotVelocity(linVel, angVel);
  } else if (command.startsWith("ROTATE_RIGHT")) {
    if (parseMotionParameter(command, &commandDistance)) {
      Serial.println("OK: <<ROTATE_RIGHT>> command is running!");
    } else {
      Serial.println("ERROR: Invalid robot velocity command");
    }
    float linVel = 0.0, angVel = -1.0;
    setRobotVelocity(linVel, angVel);
  } 
  else if (command.startsWith("STOP")) {
    setMotorsPWM(0, 0, 0, 0);
  } else {
    Serial.println("ERROR: Unknown command");
  }
}

// Парсинг команд UART
bool parseSetCoeff(const String& command, float* Kp, float* Ki, float* Kd,
                   float* Kff) {
  int index1 = command.indexOf(' ');
  if (index1 == -1) return false;
  int index2 = command.indexOf(' ', index1 + 1);
  if (index2 == -1) return false;
  int index3 = command.indexOf(' ', index2 + 1);
  if (index3 == -1) return false;
  int index4 = command.indexOf(' ', index3 + 1);
  if (index4 == -1) return false;

  *Kp = command.substring(index1 + 1, index2).toFloat();
  *Ki = command.substring(index2 + 1, index3).toFloat();
  *Kd = command.substring(index3 + 1, index4).toFloat();
  *Kff = command.substring(index4 + 1).toFloat();
  return true;
}

bool parseSetPose(const String& command, float* x, float* y, float* th) {
  int index1 = command.indexOf(' ');
  if (index1 == -1) return false;
  int index2 = command.indexOf(' ', index1 + 1);
  if (index2 == -1) return false;
  int index3 = command.indexOf(' ', index2 + 1);
  if (index3 == -1) return false;

  *x = command.substring(index1 + 1, index2).toFloat();
  *y = command.substring(index2 + 1, index3).toFloat();
  *th = command.substring(index3 + 1).toFloat();
  return true;
}

bool parseSetPWM(const String& command, int* leftA_PWM, int* leftB_PWM,
                 int* rightA_PWM, int* rightB_PWM) {
  int index1 = command.indexOf(' ');
  if (index1 == -1) return false;
  int index2 = command.indexOf(' ', index1 + 1);
  if (index2 == -1) return false;
  int index3 = command.indexOf(' ', index2 + 1);
  if (index3 == -1) return false;
  int index4 = command.indexOf(' ', index3 + 1);
  if (index4 == -1) return false;

  *leftA_PWM = command.substring(index1 + 1, index2).toInt();
  *leftB_PWM = command.substring(index2 + 1, index3).toInt();
  *rightA_PWM = command.substring(index3 + 1, index4).toInt();
  *rightB_PWM = command.substring(index4 + 1).toInt();
  return true;
}

bool parseSetSpeed(const String& command, int* speedLeft, int* speedRight) {
  int index1 = command.indexOf(' ');
  if (index1 == -1) return false;
  int index2 = command.indexOf(' ', index1 + 1);
  if (index2 == -1) return false;

  *speedLeft = command.substring(index1 + 1, index2).toInt();
  *speedRight = command.substring(index2 + 1).toInt();

  return true;
}

bool parseSetRobotVelocity(const String& command, float* linearVelocity,
                           float* angularVelocity) {
  int index1 = command.indexOf(' ');
  if (index1 == -1) return false;
  int index2 = command.indexOf(' ', index1 + 1);
  if (index2 == -1) return false;
  *linearVelocity = command.substring(index1 + 1, index2).toFloat();
  *angularVelocity = command.substring(index2 + 1).toFloat();
  return true;
}

// Функция для установки скорости робота (линейной и угловой) linearVelocity в
// мм/с, angularVelocity в рад/с
void setRobotVelocity(float linearVelocity, float angularVelocity) {
  // Если оба параметра (линейная и угловая скорости) близки к нулю – остановка
  // робота
  if (fabs(linearVelocity) < 10 && fabs(angularVelocity) < 0.1) {
    targetLeftWheelSpeed = 0;
    targetRightWheelSpeed = 0;
    vlSpeedFiltered = 0;
    vrSpeedFiltered = 0;
    resetPID();
    goingStraight = false;
    return;
  }

  // Если угловая скорость почти нулевая, считаем, что едем прямо
  if (fabs(angularVelocity) < 0.0001f) {
    goingStraight = true;
    leftBase =
        left_encoder_value;  // фиксируем текущее значение для левого энкодера
    rightBase =
        right_encoder_value;  // фиксируем текущее значение для правого энкодера
  } else {
    goingStraight = false;
  }

  // Вычисляем целевые скорости для левого и правого колёс по обратной
  // кинематике
  targetLeftWheelSpeed = linearVelocity - (angularVelocity * WHEEL_BASE / 2.0);
  targetRightWheelSpeed = linearVelocity + (angularVelocity * WHEEL_BASE / 2.0);
}

void setMotorsPWM(int leftA, int leftB, int rightA, int rightB) {
  digitalWrite(LEFT_MOTOR_A, constrain(leftA, 0, 1));
  digitalWrite(LEFT_MOTOR_B, constrain(leftB, 0, 1));
  digitalWrite(RIGHT_MOTOR_A, constrain(rightA, 0, 1));
  digitalWrite(RIGHT_MOTOR_B, constrain(rightB, 0, 1));

  ledcWrite(LEFT_CHANNEL, max(leftA, leftB));
  ledcWrite(RIGHT_CHANNEL, max(rightA, rightB));
}

void updateOdometry() {
  long deltaLeft = left_encoder_value - last_left_encoder;
  long deltaRight = right_encoder_value - last_right_encoder;
  last_left_encoder = left_encoder_value;
  last_right_encoder = right_encoder_value;

  float distLeft = deltaLeft * MM_PER_TICK;
  float distRight = deltaRight * MM_PER_TICK;
  float deltaS = (distLeft + distRight) / 2.0;
  float deltaTheta = (distRight - distLeft) / WHEEL_BASE;

  theta += deltaTheta;
  xPos += deltaS * cos(theta);
  yPos += deltaS * sin(theta);

  // if (vlSpeedFiltered == 0 && vrSpeedFiltered == 0):
  //   distanceOverMovement = 0.0;
}

void computeSpeed() {
  uint32_t now = millis();

  float dt = (now - lastSpeedTime) / 1000.0f;  // dt в секундах
  if (dt <= 0) return;                         // Защита от деления на 0

  long deltaLeft = left_encoder_value - last_speed_left_encoder;
  float wlSpeed = ((float)deltaLeft / ENCODER_RESOLUTION) * 360.0f / dt;
  float vlSpeed = (wlSpeed / 360.0f) * (PI * WHEEL_DIAMETER);
  vlSpeedFiltered = ALPHA * vlSpeed + (1.0f - ALPHA) * vlSpeedFiltered;
  last_speed_left_encoder = left_encoder_value;

  // Serial.printf("Left: ΔEnc=%ld, dt=%.6f, Speed=%.2f mm/s\n", deltaLeft,
  // dtL, vlSpeedFiltered);
  // } else if (dtL > 0.005 && left_encoder_value == last_speed_left_encoder) {
  //   vlSpeedFiltered = 0;
  // }

  long deltaRight = right_encoder_value - last_speed_right_encoder;
  float wrSpeed = ((float)deltaRight / ENCODER_RESOLUTION) * 360.0f / dt;
  float vrSpeed = (wrSpeed / 360.0f) * (PI * WHEEL_DIAMETER);
  vrSpeedFiltered = ALPHA * vrSpeed + (1.0f - ALPHA) * vrSpeedFiltered;
  last_speed_right_encoder = right_encoder_value;
  lastSpeedTime = now;

  // Serial.printf("Right: ΔEnc=%ld, dt=%.6f, Speed=%.2f mm/s\n", deltaRight,
  // dtR, vrSpeedFiltered);

  // else if (dtR > 0.005 && right_encoder_value == last_speed_right_encoder) {
  //   vrSpeedFiltered = 0;
  // }
}

// Функция сброса PID-переменных (интегральная и дифференциальная составляющие,
// а также фильтрованные скорости)
void resetPID() {
  errorLeftIntegral = 0;
  errorRightIntegral = 0;
  prevErrorLeft = 0;
  prevErrorRight = 0;
  vlSpeedFiltered = 0;
  vrSpeedFiltered = 0;
  lastPIDTime = millis();
}

void computeDistance() {
  distanceOverMovement+=((xPos-prevXPos)**2+(yPos-prevYPos)**2)**(1/2)

  prevXPos = xPos, prevYPos = yPos, prevTheta = theta;
}

bool parseMotionParameter(const String& command, float* distance) {
  int index1 = command.indexOf(' ');
  if (index1 == -1) return false;
  *distance = command.substring(index1 + 1).toFloat();
  return true;
}