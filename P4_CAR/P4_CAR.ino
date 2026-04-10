#include <Arduino.h>
#include <ESP_Panel_Library.h>
#include <lvgl.h>
#include "lvgl_v8_port.h"

// 音频与文件系统
#include <Audio.h>
#include <SD_MMC.h>
#include <FS.h>
#include <es8311.h>
#include <Wire.h>
#include <HardwareSerial.h>

// ==========================================
// 1. 引脚宏定义区
// ==========================================
#define SERVO1_PIN 22  // 方向舵 (前轮转向)
#define SERVO2_PIN 21  // 云台水平
#define SERVO3_PIN 20  // 云台俯仰

// TB6612 电机引脚
#define STBY 2
#define PWMA 3
#define AIN1 4
#define AIN2 5
#define PWMB 32
#define BIN1 33
#define BIN2 36

// 安全的 ESP32-P4 串口通信引脚 (连接 OpenMV)
#define OPENMV_RX 48
#define OPENMV_TX 47

// 音频及其他系统引脚
#define I2S_DOUT 9
#define I2S_BCLK 12
#define I2S_LRC 10
#define I2S_MCLK 13
#define I2C_SDA 7
#define I2C_SCL 8
#define PA_ENABLE 53

#define SDMMC_CLK 43
#define SDMMC_CMD 44
#define SDMMC_D0 39
#define SDMMC_D1 40
#define SDMMC_D2 41
#define SDMMC_D3 42

// ==========================================
// 2. 全局状态与常量参数
// ==========================================
volatile bool is_motor_on = false;
volatile bool is_spk_on = false;
volatile int current_mode = 1;

// ====== [统一的舵机状态机架构] ======
enum ServoMode {
  SERVO_MODE_TRACK,   // 巡线：云台自动回正(90, 25)
  SERVO_MODE_SWEEP,   // 扫图：执行找图扫掠动画(抬头95，水平0-180)
  SERVO_MODE_SWEEPR,  // 90-0
  SERVO_MODE_CUSTOM,  // 自定义：前往指定角度 (如 Mission 2 避免提前看线)
  SERVO_MODE_MANUAL   // 手动：LVGL界面滑块控制，系统暂停接管
};
volatile ServoMode current_servo_mode = SERVO_MODE_TRACK;

int servo_angles[3] = { 90, 90, 25 };  // 实时角度缓存
volatile int final_steer_angle = 90;   // 最终转向目标 (Servo 0)
volatile int custom_pan_angle = 90;    // 自定义水平目标 (Servo 1)
volatile int custom_tilt_angle = 25;   // 自定义俯仰目标 (Servo 2)

int current_control_servo = 0;  // LVGL界面用的索引
const int SERVO2_SPEED_MS = 20;
// ==========================================

volatile int current_error = 0;
volatile int current_target_angle = 90;

volatile const char *pending_audio = nullptr;
volatile bool trigger_pink_flash = false;

// 状态机全局变量
volatile int mission1_state = 0;
volatile int mission2_state = 0;
volatile int mission3_state = 0;
volatile int mission4_state = 0;
volatile unsigned long m2_timer = 0;

// 视觉解析全局变量
volatile bool sees_line = false;
volatile int current_target = 0;  // 用于记录 Mode 2 下识别到的目标：0=没看到，1=F1，2=F2，3=F3
volatile bool is_deflected_stable = false;
volatile bool is_straight_stable = false;

//舵机完成Flag
volatile bool is_sweep_done = false;
volatile bool is_back_done = true;

esp_panel::board::Board *board = nullptr;
Audio audio;
ES8311 es;
HardwareSerial MySerial(1);

// LVGL 屏幕与控件对象
lv_obj_t *boot_scr, *main_scr, *loading_bar, *servo_scr, *angle_label, *angle_slider;
lv_obj_t *motor_scr, *openmv_data_label, *steer_angle_label, *motor_switch;
lv_obj_t *mission1_scr, *mission2_scr, *mission3_scr, *mission4_scr;
lv_timer_t *motor_ui_timer;

// OpenMV 发送指令队列句柄
QueueHandle_t openmv_tx_queue = NULL;

// ==========================================
// 3. 屏幕闪烁特效函数 (LVGL 动画机制)
// ==========================================
static void flash_anim_exec_cb(void *var, int32_t v) {
  lv_obj_set_style_bg_opa((lv_obj_t *)var, v, 0);
}
static void flash_anim_ready_cb(lv_anim_t *a) {
  lv_obj_del((lv_obj_t *)a->var);
}

void flash_screen_pink() {
  lv_obj_t *flash_obj = lv_obj_create(lv_layer_top());
  lv_obj_remove_style_all(flash_obj);
  lv_obj_set_size(flash_obj, LV_PCT(100), LV_PCT(100));

  lv_obj_set_style_bg_color(flash_obj, lv_color_hex(0xFF69B4), 0);
  lv_obj_set_style_bg_opa(flash_obj, LV_OPA_COVER, 0);

  lv_anim_t a;
  lv_anim_init(&a);
  lv_anim_set_var(&a, flash_obj);
  lv_anim_set_values(&a, LV_OPA_COVER, LV_OPA_TRANSP);
  lv_anim_set_time(&a, 500);
  lv_anim_set_exec_cb(&a, flash_anim_exec_cb);
  lv_anim_set_ready_cb(&a, flash_anim_ready_cb);
  lv_anim_start(&a);
}

static void global_ui_timer_cb(lv_timer_t *timer) {
  if (trigger_pink_flash) {
    trigger_pink_flash = false;
    flash_screen_pink();
  }
}

// ==========================================
// 4. 底层驱动封装
// ==========================================
void setServoAngle(int servo_id, int angle) {
  int pin = (servo_id == 0) ? SERVO1_PIN : (servo_id == 1 ? SERVO2_PIN : SERVO3_PIN);
  ledcWrite(pin, map(angle, 0, 180, 102, 512));
}

void motor_init() {
  pinMode(AIN1, OUTPUT);
  pinMode(AIN2, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(BIN2, OUTPUT);
  pinMode(PWMA, OUTPUT);
  pinMode(PWMB, OUTPUT);
  pinMode(STBY, OUTPUT);

  digitalWrite(AIN1, 1);
  digitalWrite(AIN2, 0);
  digitalWrite(BIN1, 1);
  digitalWrite(BIN2, 0);
  digitalWrite(STBY, 1);
  analogWrite(PWMA, 0);
  analogWrite(PWMB, 0);
}

void SetPWM(int motor, int pwm) {
  if (motor == 1 && pwm >= 0) {
    digitalWrite(AIN1, 0);
    digitalWrite(AIN2, 1);
    analogWrite(PWMA, pwm);
  } else if (motor == 1 && pwm < 0) {
    digitalWrite(AIN1, 1);
    digitalWrite(AIN2, 0);
    analogWrite(PWMA, -pwm);
  } else if (motor == 2 && pwm >= 0) {
    digitalWrite(BIN1, 0);
    digitalWrite(BIN2, 1);
    analogWrite(PWMB, pwm);
  } else if (motor == 2 && pwm < 0) {
    digitalWrite(BIN1, 1);
    digitalWrite(BIN2, 0);
    analogWrite(PWMB, -pwm);
  }
}

void audio_eof_mp3(const char *info) {
  is_spk_on = false;
}

// ==========================================
// 5. OpenMV 通信辅助函数
// ==========================================
void send_to_openmv(uint8_t cmd) {
  if (openmv_tx_queue != NULL) {
    xQueueSend(openmv_tx_queue, &cmd, 0);
  }
}

// ==========================================
// 6. FreeRTOS 核心任务区
// ==========================================

// 任务 A: 接收和解析 OpenMV 数据 (已优化内存管理)
void task_OpenMV_Receive(void *pt) {
  static char rx_buf[256];
  static int rx_idx = 0;
  static int last_turn_direction = 0;
  int deflect_count = 0;
  int straight_count = 0;

  while (1) {
    while (MySerial.available()) {
      char c = MySerial.read();
      if (c == '\n') {
        rx_buf[rx_idx] = '\0';
        String rx_string = String(rx_buf);

        if (current_mode == 1) {
          // --- Mode 1: 巡线数据解析 ---
          if (rx_string.length() > 2 && rx_string.indexOf('O') != -1) {
            int O_idx = rx_string.indexOf('O');
            int S_idx = rx_string.indexOf('S');

            if (O_idx >= 0 && S_idx > O_idx) {
              int raw_output = rx_string.substring(O_idx + 1, S_idx).toInt();

              if (raw_output >= 100) current_error = -(raw_output - 100);
              else current_error = raw_output;

              sees_line = (raw_output != 0);

              if (sees_line) {
                float steer_sensitivity = 1.3;
                int calculated_angle = 90 - (current_error * steer_sensitivity);
                current_target_angle = constrain(calculated_angle, 45, 135);  //current_target_angle

                if (current_target_angle <= 85) last_turn_direction = -1;
                else if (current_target_angle >= 95) last_turn_direction = 1;
              } else {
                if (last_turn_direction == -1) current_target_angle = 45;
                else if (last_turn_direction == 1) current_target_angle = 135;
                else current_target_angle = 90;
              }

              if (servo_angles[0] <= 75 || servo_angles[0] >= 105) {
                deflect_count++;
                straight_count = 0;
              } else if (servo_angles[0] >= 80 && servo_angles[0] <= 100) {
                straight_count++;
                deflect_count = 0;
              } else {
                deflect_count = 0;
                straight_count = 0;
              }

              is_deflected_stable = (deflect_count >= 5);
              is_straight_stable = (straight_count >= 5);
            }
          }
        } else if (current_mode == 2) {
          // --- Mode 2: 找图数据解析 (纯数据存储) ---
          if (rx_string.indexOf("F1") != -1) {
            Serial.println("🎯 [接收解析] 发现目标: F1");
            current_target = 1;
          } else if (rx_string.indexOf("F2") != -1) {
            Serial.println("🎯 [接收解析] 发现目标: F2");
            current_target = 2;
          } else if (rx_string.indexOf("F3") != -1) {
            Serial.println("🎯 [接收解析] 发现目标: F3");
            current_target = 3;
          }
        }
        rx_idx = 0;
      } else {
        if (rx_idx < sizeof(rx_buf) - 1) {
          rx_buf[rx_idx++] = c;
        }
      }
    }
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// 任务 B: OpenMV 发送任务
void task_OpenMV_Transmit(void *pt) {
  uint8_t cmd_to_send;
  while (1) {
    if (xQueueReceive(openmv_tx_queue, &cmd_to_send, portMAX_DELAY) == pdPASS) {
      MySerial.write(cmd_to_send);
      Serial.printf("📤 [TX Task] 已发送指令给 OpenMV: 0x%02X\n", cmd_to_send);
    }
  }
}

// ==========================================
// [全新统一的舵机控制任务] 替代旧的 Sweep 和 Back 任务
// ==========================================
void task_ServoControl(void *pt) {
  static int sweep_phase = 0;

  while (1) {
    // 1. 处理方向舵机 (Servo 0) - 即时响应
    if (is_motor_on && current_mode == 1 && current_servo_mode != SERVO_MODE_MANUAL) {
      if (servo_angles[0] != final_steer_angle) {
        servo_angles[0] = final_steer_angle;
        setServoAngle(0, final_steer_angle);
      }
    }

    // 2. 处理云台 (Servo 1, Servo 2) - 根据当前架构状态机执行动作
    if (current_servo_mode == SERVO_MODE_MANUAL) {
      // 被UI滑块接管，任务死等不干涉硬件
      vTaskDelay(pdMS_TO_TICKS(50));
    } else if (current_servo_mode == SERVO_MODE_TRACK) {
      // 模式1：平滑归位到 (90, 25)
      sweep_phase = 0;
      bool is_moving = false;

      if (servo_angles[1] < 90) {
        servo_angles[1]++;
        is_moving = true;
      } else if (servo_angles[1] > 90) {
        servo_angles[1]--;
        is_moving = true;
      }

      if (servo_angles[2] < 25) {
        servo_angles[2]++;
        is_moving = true;
      } else if (servo_angles[2] > 25) {
        servo_angles[2]--;
        is_moving = true;
      }

      if (is_moving) {
        setServoAngle(1, servo_angles[1]);
        setServoAngle(2, servo_angles[2]);
        is_back_done = false;
        vTaskDelay(pdMS_TO_TICKS(5));
      } else {
        is_back_done = true;
        vTaskDelay(pdMS_TO_TICKS(20));  // 归位完毕，降频休眠
      }
    } else if (current_servo_mode == SERVO_MODE_CUSTOM) {
      // 模式3：自定义角度平滑移动 (用于 Mission 2 防误触发)
      sweep_phase = 0;
      bool is_moving = false;

      if (servo_angles[1] < custom_pan_angle) {
        servo_angles[1]++;
        is_moving = true;
      } else if (servo_angles[1] > custom_pan_angle) {
        servo_angles[1]--;
        is_moving = true;
      }

      if (servo_angles[2] < custom_tilt_angle) {
        servo_angles[2]++;
        is_moving = true;
      } else if (servo_angles[2] > custom_tilt_angle) {
        servo_angles[2]--;
        is_moving = true;
      }

      if (is_moving) {
        setServoAngle(1, servo_angles[1]);
        setServoAngle(2, servo_angles[2]);
        is_back_done = false;
        vTaskDelay(pdMS_TO_TICKS(10));
      } else {
        is_back_done = true;  // 复用 is_back_done 标志，代表到达指定位置
        vTaskDelay(pdMS_TO_TICKS(20));
      }
    } else if (current_servo_mode == SERVO_MODE_SWEEP) {
      // 模式2：水平扫图动画 (90 -> 180)
      is_back_done = false;
      if (!is_sweep_done) {
        if (sweep_phase == 0) {
          if (servo_angles[2] < 95) {
            servo_angles[2]++;
            setServoAngle(2, servo_angles[2]);
            vTaskDelay(pdMS_TO_TICKS(10));
          } else sweep_phase = 1;
        } else if (sweep_phase == 1) {
          if (servo_angles[1] > 90) {  //
            servo_angles[1]--;
            setServoAngle(1, servo_angles[1]);
            vTaskDelay(pdMS_TO_TICKS(10));
          } else sweep_phase = 2;
        } else if (sweep_phase == 2) {
          if (servo_angles[1] < 180) {
            servo_angles[1]++;
            setServoAngle(1, servo_angles[1]);
            vTaskDelay(pdMS_TO_TICKS(SERVO2_SPEED_MS));
          } else {
            is_sweep_done = true;
            sweep_phase = 0;
          }
        }
      } else {
        vTaskDelay(pdMS_TO_TICKS(50));
      }
    } else if (current_servo_mode == SERVO_MODE_SWEEPR) {
      // 模式4：反向扫图动画 (90 -> 0)
      is_back_done = false;

      if (!is_sweep_done) {
        if (sweep_phase == 0) {
          // 阶段0：抬起相机（Servo 2），防止扫图时扫到车头
          if (servo_angles[2] < 95) {
            servo_angles[2]++;
            setServoAngle(2, servo_angles[2]);
            vTaskDelay(pdMS_TO_TICKS(10));
          } else {
            sweep_phase = 1;
          }
        } else if (sweep_phase == 1) {
          // 阶段1：水平舵机（Servo 1）归位到 90 度起点
          if (servo_angles[1] < 90) {
            servo_angles[1]++;
            setServoAngle(1, servo_angles[1]);
            vTaskDelay(pdMS_TO_TICKS(10));
          } else if (servo_angles[1] > 90) {
            servo_angles[1]--;
            setServoAngle(1, servo_angles[1]);
            vTaskDelay(pdMS_TO_TICKS(10));
          } else {
            sweep_phase = 2;  // 精准到达 90 度，进入扫描阶段
          }
        } else if (sweep_phase == 2) {
          // 阶段2：从 90 度平滑递减到 0 度
          if (servo_angles[1] > 0) {
            servo_angles[1]--;
            setServoAngle(1, servo_angles[1]);
            vTaskDelay(pdMS_TO_TICKS(SERVO2_SPEED_MS));
          } else {
            // 扫描到达 0 度，结束任务
            is_sweep_done = true;
            sweep_phase = 0;  // 为下一次触发重置状态
          }
        }
      } else {
        vTaskDelay(pdMS_TO_TICKS(50));
      }
    }
  }
}

// 任务 C: 主状态机
void task_StateMachine(void *pt) {
  while (1) {
    unsigned long current_time = millis();
    bool override_steering = false;
    int override_angle = 90;

    // [Mission 1 逻辑]
    if (mission1_state > 0) {
      if (mission1_state == 1 && is_deflected_stable) {
        pending_audio = "/B.mp3";
        trigger_pink_flash = true;
        is_deflected_stable = false;
        mission1_state = 2;
      } else if (mission1_state == 2 && is_straight_stable) {
        pending_audio = "/C.mp3";
        trigger_pink_flash = true;
        is_straight_stable = false;
        mission1_state = 3;
      } else if (mission1_state == 3 && is_deflected_stable) {
        pending_audio = "/D.mp3";
        trigger_pink_flash = true;
        is_deflected_stable = false;
        mission1_state = 4;
      } else if (mission1_state == 4 && is_straight_stable) {
        pending_audio = "/A.mp3";
        trigger_pink_flash = true;
        is_straight_stable = false;
        mission1_state = 0;
        is_motor_on = false;
        SetPWM(1, 0);
        SetPWM(2, 0);
        current_target_angle = 90;
        override_steering = true;
        override_angle = 90;
        Serial.println(">>> M1: 任务完成！");
      }
    }

    // [Mission 2 逻辑]
    if (mission2_state > 0) {
      switch (mission2_state) {
        case 1:
          override_steering = true;
          override_angle = 45;
          if (current_time - m2_timer > 800) {
            current_servo_mode = SERVO_MODE_TRACK;  // 让舵机平滑回正
            m2_timer = current_time;
            mission2_state = 2;
            sees_line = false;
          }
          break;
        case 2:
          override_steering = true;
          override_angle = 90;
          if (sees_line || current_time - m2_timer > 4000) {
            m2_timer = current_time;
            mission2_state = 3;
          }
          break;
        case 3:
          if (sees_line && current_time - m2_timer > 1000) {
            pending_audio = "/C.mp3";
            trigger_pink_flash = true;
            m2_timer = current_time;
            mission2_state = 4;
          }
          break;
        case 4:
          if (is_deflected_stable) m2_timer = current_time;
          else {
            is_deflected_stable = false;
            mission2_state = 5;
            m2_timer = current_time;
          }
          break;
        case 5:
          if (is_straight_stable && current_time - m2_timer > 500) {
            pending_audio = "/B.mp3";
            trigger_pink_flash = true;
            m2_timer = current_time;
            is_straight_stable = false;
            mission2_state = 6;
          }
          break;
        case 6:
          override_steering = true;
          override_angle = 135;
          if (current_time - m2_timer > 800) {
            m2_timer = current_time;
            mission2_state = 7;
          }
          break;
        case 7:
          override_steering = true;
          override_angle = 90;
          if (sees_line || current_time - m2_timer > 4000) {
            m2_timer = current_time;
            mission2_state = 8;
          }
          break;
        case 8:
          if (sees_line && current_time - m2_timer > 1000) {
            pending_audio = "/D.mp3";
            trigger_pink_flash = true;
            m2_timer = current_time;
            mission2_state = 9;
          }
          break;
        case 9:
          if (is_straight_stable && current_time - m2_timer > 500) {
            pending_audio = "/A.mp3";
            trigger_pink_flash = true;
            is_straight_stable = false;
            is_motor_on = false;
            SetPWM(1, 0);
            SetPWM(2, 0);
            current_target_angle = 90;
            override_steering = true;
            override_angle = 90;
            mission2_state = 0;
            Serial.println(">>> M2: 任务完成！");
          }
          break;
      }
    }

    // [Mission 3 逻辑]
    if (mission3_state > 0) {
      switch (mission3_state) {
        case 1:
          if (current_time - m2_timer > 1000) {
            current_mode = 2;                       //大脑
            current_servo_mode = SERVO_MODE_SWEEP;  // 脖子 触发扫图动作
            is_sweep_done = false;                  //
            m2_timer = current_time;
            mission3_state = 2;
          }
          break;
        case 2:
          if (current_target != 0) {
            if (current_target == 1) pending_audio = "/A1.mp3";
            else if (current_target == 2) pending_audio = "/A2.mp3";
            else if (current_target == 3) pending_audio = "/A3.mp3";

            trigger_pink_flash = true;
            send_to_openmv(1);
            // current_mode = 1;
            m2_timer = current_time;
            current_target = 0;
            current_servo_mode = SERVO_MODE_TRACK;  // 命令云台低头回正！
            is_back_done = false;
            mission3_state = 3;
          } else if (is_sweep_done == true) {
            send_to_openmv(1);
            // current_mode = 1;
            m2_timer = current_time;
            current_servo_mode = SERVO_MODE_TRACK;  // 命令云台低头回正！
            is_back_done = false;
            mission3_state = 3;
          }
          break;
        case 3:
          // 等待云台完全归位 (此时 is_back_done 会被舵机任务置 true)
          if (is_back_done == true && current_time - m2_timer > 2000) {
            current_mode = 1;  //脑子现在干活
            is_motor_on = true;
            SetPWM(1, 100);
            SetPWM(2, 100);
            mission3_state = 4;
          }
          break;
        case 4:
          if (is_deflected_stable) {
            send_to_openmv(2);
            m2_timer = millis();
            is_deflected_stable = false;
            is_motor_on = false;
            SetPWM(1, 0);
            SetPWM(2, 0);
            mission3_state = 5;
          }
          break;

        case 5:
          if (current_time - m2_timer > 1000) {
            current_mode = 2;
            current_servo_mode = SERVO_MODE_SWEEP;
            is_sweep_done = false;
            m2_timer = current_time;
            mission3_state = 6;
          }
          break;

        case 6:
          if (current_target != 0) {
            if (current_target == 1) pending_audio = "/B1.mp3";
            else if (current_target == 2) pending_audio = "/B2.mp3";
            else if (current_target == 3) pending_audio = "/B3.mp3";

            trigger_pink_flash = true;
            send_to_openmv(1);
            m2_timer = current_time;
            current_target = 0;
            current_servo_mode = SERVO_MODE_TRACK;
            is_back_done = false;
            mission3_state = 7;
          } else if (is_sweep_done == true) {
            send_to_openmv(1);
            // current_mode = 1;
            m2_timer = current_time;
            current_servo_mode = SERVO_MODE_TRACK;
            is_back_done = false;
            mission3_state = 7;
          }
          break;

        case 7:
          if (is_back_done == true && current_time - m2_timer > 2000) {
            current_mode = 1;  //脑子现在干活
            is_motor_on = true;
            SetPWM(1, 100);
            SetPWM(2, 100);
            mission3_state = 8;
          }
          break;

        case 8:
          if (is_straight_stable) {
            send_to_openmv(2);
            m2_timer = millis();
            is_straight_stable = false;
            is_motor_on = false;
            SetPWM(1, 0);
            SetPWM(2, 0);
            mission3_state = 9;
          }
          break;

        case 9:
          if (current_time - m2_timer > 1000) {
            current_mode = 2;
            current_servo_mode = SERVO_MODE_SWEEP;
            is_sweep_done = false;
            m2_timer = current_time;
            mission3_state = 10;
          }
          break;

        case 10:
          if (current_target != 0) {
            if (current_target == 1) pending_audio = "/C1.mp3";
            else if (current_target == 2) pending_audio = "/C2.mp3";
            else if (current_target == 3) pending_audio = "/C3.mp3";

            trigger_pink_flash = true;
            send_to_openmv(1);
            m2_timer = current_time;
            current_target = 0;
            current_servo_mode = SERVO_MODE_TRACK;
            is_back_done = false;
            mission3_state = 11;
          } else if (is_sweep_done == true) {
            send_to_openmv(1);
            // current_mode = 1;
            m2_timer = current_time;
            current_servo_mode = SERVO_MODE_TRACK;
            is_back_done = false;
            mission3_state = 11;
          }
          break;

        case 11:
          if (is_back_done == true && current_time - m2_timer > 2000) {
            current_mode = 1;  //脑子现在干活
            is_motor_on = true;
            SetPWM(1, 100);
            SetPWM(2, 100);
            mission3_state = 12;
          }
          break;

        case 12:
          if (is_deflected_stable) {
            send_to_openmv(2);
            m2_timer = millis();
            is_deflected_stable = false;
            is_motor_on = false;
            SetPWM(1, 0);
            SetPWM(2, 0);
            mission3_state = 13;
          }
          break;

        case 13:
          if (current_time - m2_timer > 1000) {
            current_mode = 2;
            current_servo_mode = SERVO_MODE_SWEEP;
            is_sweep_done = false;
            m2_timer = current_time;
            mission3_state = 14;
          }
          break;

        case 14:
          if (current_target != 0) {
            if (current_target == 1) pending_audio = "/D1.mp3";
            else if (current_target == 2) pending_audio = "/D2.mp3";
            else if (current_target == 3) pending_audio = "/D3.mp3";

            trigger_pink_flash = true;
            send_to_openmv(1);
            m2_timer = current_time;
            current_target = 0;
            current_servo_mode = SERVO_MODE_TRACK;
            is_back_done = false;
            mission3_state = 15;
          } else if (is_sweep_done == true) {
            send_to_openmv(1);
            // current_mode = 1;
            m2_timer = current_time;
            current_servo_mode = SERVO_MODE_TRACK;
            is_back_done = false;
            mission3_state = 15;
          }
          break;

        case 15:
          if (is_back_done == true && current_time - m2_timer > 2000) {
            current_mode = 1;  //脑子现在干活
            is_motor_on = true;
            SetPWM(1, 100);
            SetPWM(2, 100);
            mission3_state = 16;
          }
          break;

        case 16:
          if (is_straight_stable) {
            is_straight_stable = false;
            is_motor_on = false;
            SetPWM(1, 0);
            SetPWM(2, 0);
            pending_audio = "/A.mp3";
            trigger_pink_flash = true;
            mission3_state = 0;
          }
          break;
      }
    }

    // [Mission 4 逻辑]
    if (mission4_state > 0) {
      switch (mission4_state) {
        case 1:
          if (current_time - m2_timer > 1000) {
            current_mode = 2;                       //大脑
            current_servo_mode = SERVO_MODE_SWEEP;  // 脖子 触发扫图动作
            is_sweep_done = false;                  //
            m2_timer = current_time;
            mission4_state = 2;
          }
          break;

        case 2:
          if (current_target != 0) {
            if (current_target == 1) pending_audio = "/A1.mp3";
            else if (current_target == 2) pending_audio = "/A2.mp3";
            else if (current_target == 3) pending_audio = "/A3.mp3";

            trigger_pink_flash = true;
            send_to_openmv(1);
            // current_mode = 1;
            m2_timer = current_time;
            current_target = 0;
            current_servo_mode = SERVO_MODE_CUSTOM;  // 命令云台低头回正！
            is_back_done = false;
            mission4_state = 3;
          } else if (is_sweep_done == true) {
            send_to_openmv(1);
            // current_mode = 1;
            m2_timer = current_time;
            current_servo_mode = SERVO_MODE_CUSTOM;  // 命令云台低头回正！
            is_back_done = false;
            mission4_state = 3;
          }
          break;

        case 3:
          if (is_back_done == true && current_time - m2_timer > 1500) {
            m2_timer = current_time;
            mission4_state = 4;
          }
          break;

        case 4:
          current_mode = 1;  // 🌟 必须加上这句，告诉底层接受方向盘信号！
          override_steering = true;
          override_angle = 45;
          is_motor_on = true;
          SetPWM(1, 100);
          SetPWM(2, 100);
          if (current_time - m2_timer > 700) {
            current_servo_mode = SERVO_MODE_TRACK;  // 让舵机平滑回正
            m2_timer = current_time;
            mission4_state = 5;
            sees_line = false;
          }
          break;

        case 5:
          current_mode = 1;
          override_steering = true;
          override_angle = 90;
          if (sees_line || current_time - m2_timer > 4000) {
            m2_timer = current_time;
            mission4_state = 6;
          }
          break;

        case 6:
          if (sees_line && current_time - m2_timer > 1000) {
            send_to_openmv(2);
            m2_timer = current_time;
            is_motor_on = false;
            SetPWM(1, 0);
            SetPWM(2, 0);

            current_target_angle = 90;
            servo_angles[0] = 90;
            setServoAngle(0, 90);

            mission4_state = 7;
          }
          break;

        case 7:
          if (current_time - m2_timer > 1000) {
            current_mode = 2;
            current_servo_mode = SERVO_MODE_SWEEPR;
            is_sweep_done = false;
            m2_timer = current_time;
            mission4_state = 8;
          }
          break;

        case 8:
          if (current_target != 0) {
            if (current_target == 1) pending_audio = "/C1.mp3";
            else if (current_target == 2) pending_audio = "/C2.mp3";
            else if (current_target == 3) pending_audio = "/C3.mp3";

            trigger_pink_flash = true;
            send_to_openmv(1);
            m2_timer = current_time;
            current_target = 0;
            current_servo_mode = SERVO_MODE_TRACK;  // 命令云台低头回正！
            is_back_done = false;
            mission4_state = 9;
          } else if (is_sweep_done == true) {
            send_to_openmv(1);
            m2_timer = current_time;
            current_servo_mode = SERVO_MODE_TRACK;  // 命令云台低头回正！
            is_back_done = false;
            mission4_state = 9;
          }
          break;

        case 9:
          if (is_back_done == true && current_time - m2_timer > 1500) {
            current_mode = 1;
            is_motor_on = true;
            SetPWM(1, 80);
            SetPWM(2, 80);
            mission4_state = 10;
            m2_timer = current_time;
          }
          break;


        case 10:
          if (is_deflected_stable) {
            is_deflected_stable = false;
            mission4_state = 11;
          } else if (is_straight_stable && current_time - m2_timer > 1400) {
            is_straight_stable = false;
            mission4_state = 10;
          }
          break;

        case 11:
          // if (is_straight_stable) {
          //   send_to_openmv(2);
          //   m2_timer = millis();
          //   is_motor_on = false;
          //   SetPWM(1, 0);
          //   SetPWM(2, 0);
          //   mission4_state = 12;
          // }
          // 【停车前的精准调姿阶段】
          // 1. ⚠️ 降速！给 PID 充足的微调时间，防止摇头过冲

          // 2. 严苛的“完美对中”条件：黑线必须在正中间 (误差 < 15)，且方向盘几乎回正 (85~95)
          if (abs(current_error) < 15 && current_target_angle >= 80 && current_target_angle <= 100) {

            // 3. 必须保持这个完美姿态 300 毫秒才允许刹车！
            if (current_time - m2_timer > 150) {
              send_to_openmv(2);
              m2_timer = millis();
              is_motor_on = false;
              SetPWM(1, 0);
              SetPWM(2, 0);

              // 停车瞬间强制回正方向盘
              current_target_angle = 90;
              servo_angles[0] = 90;
              setServoAngle(0, 90);

              mission4_state = 12;  // 完美停车，进入扫图状态
            }
          } else {
            // ⚠️ 只要有一瞬间歪了，计时器立刻清零，重新考验 300ms！
            m2_timer = current_time;
          }
          break;

        case 12:
          if (current_time - m2_timer > 1000) {
            current_mode = 2;
            current_servo_mode = SERVO_MODE_SWEEPR;
            is_sweep_done = false;
            m2_timer = current_time;
            mission4_state = 13;
          }
          break;

        case 13:
          if (current_target != 0) {
            if (current_target == 1) pending_audio = "/B1.mp3";
            else if (current_target == 2) pending_audio = "/B2.mp3";
            else if (current_target == 3) pending_audio = "/B3.mp3";

            trigger_pink_flash = true;
            send_to_openmv(1);
            m2_timer = current_time;
            current_target = 0;
            current_servo_mode = SERVO_MODE_TRACK;
            is_back_done = false;
            mission4_state = 14;
          } else if (is_sweep_done == true) {
            send_to_openmv(1);
            // current_mode = 1;
            m2_timer = current_time;
            current_servo_mode = SERVO_MODE_TRACK;
            is_back_done = false;
            mission4_state = 14;
          }
          break;

        case 14:
          if (is_back_done == true && current_time - m2_timer > 1500) {
            m2_timer = current_time;
            mission4_state = 15;
          }
          break;

        case 15:
          current_mode = 1;  // 🌟 这里也要加上！
          override_steering = true;
          override_angle = 135;
          is_motor_on = true;
          SetPWM(1, 100);
          SetPWM(2, 100);
          if (current_time - m2_timer > 800) {
            current_servo_mode = SERVO_MODE_TRACK;  // 让舵机平滑回正
            m2_timer = current_time;
            mission4_state = 16;
            sees_line = false;
          }
          break;

          // case 16:
          //   current_mode = 1;
          //   override_steering = true;
          //   override_angle = 90;
          //   if (sees_line || current_time - m2_timer > 4000) {
          //     m2_timer = current_time;
          //     mission4_state = 17;
          //   }
          //   break;

        case 16:
          current_mode = 1;
          SetPWM(1, 80);
          SetPWM(2, 80);
          override_steering = true;
          override_angle = 90;
          if (sees_line || current_time - m2_timer > 4000) {
            m2_timer = current_time;
            mission4_state = 17;
          }

          break;

          // case 17:
          //   // 【精准对中停车逻辑 (复用 B 点的成功经验)】

          //   // 严苛对中条件：误差<15 且 轮子基本回正
          //   if (abs(current_error) < 15 && current_target_angle >= 80 && current_target_angle <= 100) {

          //     // 只要保持这个笔直的姿态 150 毫秒（时间别太长，防止冲过头），就立刻踩死刹车！
          //     if (current_time - m2_timer > 150) {
          //       send_to_openmv(2);
          //       m2_timer = current_time;
          //       is_motor_on = false;
          //       SetPWM(1, 0);
          //       SetPWM(2, 0);

          //       // 停车瞬间强制回正方向盘，保持最帅姿态
          //       current_target_angle = 90;
          //       servo_angles[0] = 90;
          //       setServoAngle(0, 90);

          //       mission4_state = 18;
          //     }
          //   } else {
          //     // 一旦歪了，计时器清零，重新对准
          //     m2_timer = current_time;
          //   }
          //   break;

        case 17:
          if (sees_line && current_time - m2_timer > 1000) {
            send_to_openmv(2);
            m2_timer = current_time;
            is_motor_on = false;
            SetPWM(1, 0);
            SetPWM(2, 0);

            current_target_angle = 90;
            servo_angles[0] = 90;
            setServoAngle(0, 90);
            mission4_state = 18;
          }
          break;

        case 18:
          if (current_time - m2_timer > 1000) {
            current_mode = 2;
            current_servo_mode = SERVO_MODE_SWEEP;
            is_sweep_done = false;
            m2_timer = current_time;
            mission4_state = 19;
          }
          break;

        case 19:
          if (current_target != 0) {
            if (current_target == 1) pending_audio = "/D1.mp3";
            else if (current_target == 2) pending_audio = "/D2.mp3";
            else if (current_target == 3) pending_audio = "/D3.mp3";

            trigger_pink_flash = true;
            send_to_openmv(1);
            m2_timer = current_time;
            current_target = 0;
            current_servo_mode = SERVO_MODE_TRACK;  // 命令云台低头回正！
            is_back_done = false;
            mission4_state = 20;
          } else if (is_sweep_done == true) {
            send_to_openmv(1);
            m2_timer = current_time;
            current_servo_mode = SERVO_MODE_TRACK;  // 命令云台低头回正！
            is_back_done = false;
            mission4_state = 20;
          }
          break;

        case 20:
          if (is_back_done == true && current_time - m2_timer > 1500) {
            current_mode = 1;
            is_motor_on = true;
            SetPWM(1, 80);
            SetPWM(2, 80);
            m2_timer = current_time;
            mission4_state = 21;
          }
          break;

        case 21:
          if (is_straight_stable && current_time - m2_timer > 500) {
            is_straight_stable = false;
            is_motor_on = false;
            SetPWM(1, 0);
            SetPWM(2, 0);
            pending_audio = "/A.mp3";
            trigger_pink_flash = true;
            mission4_state = 0;
          }
          break;
      }
    }


    //--------------------------------------------
    // [极简版 Mode 2 独立扫图逻辑]
    // 条件：当前处于大脑模式 2，且没有在执行 Mission 3
    // if (current_mode == 2 && mission3_state == 0) {
    //   if (current_target != 0) {
    //     // 看到目标：播报并低头复位
    //     if (current_target == 1) pending_audio = "/A1.mp3";
    //     else if (current_target == 2) pending_audio = "/A2.mp3";
    //     else if (current_target == 3) pending_audio = "/A3.mp3";

    //     trigger_pink_flash = true;
    //     send_to_openmv(1);
    //     current_mode = 1;
    //     current_target = 0;
    //     current_servo_mode = SERVO_MODE_TRACK;
    //   } else if (is_sweep_done) {
    //     // 扫完了还没看到：一声不吭地低头复位
    //     send_to_openmv(1);
    //     current_mode = 1;
    //     current_servo_mode = SERVO_MODE_TRACK;
    //   }
    // }

    // 将最终转向意图输出给全局变量，由 task_ServoControl 接管物理输出
    if (current_mode == 1) {
      final_steer_angle = override_steering ? override_angle : current_target_angle;
    }

    vTaskDelay(pdMS_TO_TICKS(10));
  }
}

// 任务 E: 独立音频任务
void task_Audio(void *arg) {
  while (1) {
    if (pending_audio != nullptr) {
      audio.connecttoFS(SD_MMC, (const char *)pending_audio);
      is_spk_on = true;
      pending_audio = nullptr;
    }

    if (is_spk_on) {
      audio.loop();
    }

    vTaskDelay(pdMS_TO_TICKS(2));
  }
}

// 任务 F: UI 刷新任务
void lvgl_port_task(void *arg) {
  while (1) {
    lv_timer_handler();
    vTaskDelay(pdMS_TO_TICKS(5));
  }
}

// ==========================================
// 7. LVGL 交互回调函数
// ==========================================
void reset_system_state() {
  Serial.println("🔄 系统状态已重置 (返回主界面)");

  mission1_state = 0;
  mission2_state = 0;
  mission3_state = 0;
  mission4_state = 0;

  is_motor_on = false;
  SetPWM(1, 0);
  SetPWM(2, 0);
  if (motor_switch != NULL) {
    lv_obj_clear_state(motor_switch, LV_STATE_CHECKED);
  }

  is_spk_on = false;
  pending_audio = nullptr;
  audio.stopSong();
  trigger_pink_flash = false;

  current_mode = 1;
  send_to_openmv(1);

  current_target_angle = 90;
  final_steer_angle = 90;

  // 硬重置云台位置
  current_servo_mode = SERVO_MODE_TRACK;
  servo_angles[0] = 90;
  setServoAngle(0, 90);
  servo_angles[1] = 90;
  setServoAngle(1, 90);
  servo_angles[2] = 25;
  setServoAngle(2, 25);
}

static void motor_switch_event_cb(lv_event_t *e) {
  lv_obj_t *sw = lv_event_get_target(e);
  is_motor_on = lv_obj_has_state(sw, LV_STATE_CHECKED);

  if (!is_motor_on) {
    SetPWM(1, 0);
    SetPWM(2, 0);
    final_steer_angle = 90;  // 回正
    Serial.println("🛑 电机停止，方向盘回正！");
  } else {
    Serial.println("🚗 电机启动！");
    if (current_mode == 1) {
      SetPWM(1, 80);
      SetPWM(2, 80);
    }
  }
}

static void motor_back_btn_event_cb(lv_event_t *e) {
  reset_system_state();
  lv_scr_load_anim(main_scr, LV_SCR_LOAD_ANIM_MOVE_RIGHT, 300, 0, false);
}

static void enter_motor_scr_event_cb(lv_event_t *e) {
  if (is_motor_on) lv_obj_add_state(motor_switch, LV_STATE_CHECKED);
  else lv_obj_clear_state(motor_switch, LV_STATE_CHECKED);
  lv_scr_load_anim(motor_scr, LV_SCR_LOAD_ANIM_MOVE_LEFT, 300, 0, false);
}

void motor_ui_timer_cb(lv_timer_t *timer) {
  if (lv_scr_act() == motor_scr) {
    lv_label_set_text_fmt(openmv_data_label, "Error (PID): %d", current_error);
    lv_label_set_text_fmt(steer_angle_label, "Steer Angle: %d°", current_target_angle);
  }
}

static void btn_click_event_cb(lv_event_t *e) {
  const char *btn_name = (const char *)lv_event_get_user_data(e);
  if (strcmp(btn_name, "SPK") == 0) {
    is_spk_on = !is_spk_on;
    if (is_spk_on) audio.connecttoFS(SD_MMC, "/song.mp3");
    else audio.stopSong();
  }
}

static void enter_servo_scr_event_cb(lv_event_t *e) {
  int servo_id = (int)(uintptr_t)lv_event_get_user_data(e);
  current_control_servo = servo_id;
  current_servo_mode = SERVO_MODE_MANUAL;  // UI接管硬件

  lv_slider_set_value(angle_slider, servo_angles[servo_id], LV_ANIM_OFF);
  lv_label_set_text_fmt(angle_label, "Servo %d Angle: %d", servo_id + 1, servo_angles[servo_id]);
  lv_scr_load_anim(servo_scr, LV_SCR_LOAD_ANIM_MOVE_LEFT, 300, 0, false);
}

static void mode_btn_event_cb(lv_event_t *e) {
  const char *btn_name = (const char *)lv_event_get_user_data(e);
  if (strcmp(btn_name, "Mode 1") == 0) {
    current_mode = 1;
    send_to_openmv(1);
    current_servo_mode = SERVO_MODE_TRACK;  // 让它自己平滑回去
  } else if (strcmp(btn_name, "Mode 2") == 0) {
    current_mode = 2;
    send_to_openmv(2);
    if (is_motor_on) {
      SetPWM(1, 0);
      SetPWM(2, 0);
      final_steer_angle = 90;
    }

    current_target = 0;
    is_sweep_done = false;
    current_servo_mode = SERVO_MODE_SWEEP;  // 触发扫图
  }
}

static void slider_event_cb(lv_event_t *e) {
  lv_obj_t *slider = lv_event_get_target(e);
  int current_angle = lv_slider_get_value(slider);
  servo_angles[current_control_servo] = current_angle;
  lv_label_set_text_fmt(angle_label, "Servo %d Angle: %d", current_control_servo + 1, current_angle);
  setServoAngle(current_control_servo, current_angle);
}

static void back_btn_event_cb(lv_event_t *e) {
  reset_system_state();
  lv_scr_load_anim(main_scr, LV_SCR_LOAD_ANIM_MOVE_RIGHT, 300, 0, false);
}

static void mission1_btn_event_cb(lv_event_t *e) {
  current_servo_mode = SERVO_MODE_TRACK;
  lv_scr_load_anim(mission1_scr, LV_SCR_LOAD_ANIM_MOVE_LEFT, 300, 0, false);
}

static void mission2_btn_event_cb(lv_event_t *e) {
  // 利用 CUSTOM 模式设定初始发车云台不看黑线
  current_servo_mode = SERVO_MODE_CUSTOM;
  custom_pan_angle = 65;
  custom_tilt_angle = 25;
  lv_scr_load_anim(mission2_scr, LV_SCR_LOAD_ANIM_MOVE_LEFT, 300, 0, false);
}

static void mission3_btn_event_cb(lv_event_t *e) {
  current_servo_mode = SERVO_MODE_TRACK;
  lv_scr_load_anim(mission3_scr, LV_SCR_LOAD_ANIM_MOVE_LEFT, 300, 0, false);
}

static void mission4_btn_event_cb(lv_event_t *e) {
  current_servo_mode = SERVO_MODE_TRACK;  // 根据需要可以改成 SERVO_MODE_CUSTOM
  lv_scr_load_anim(mission4_scr, LV_SCR_LOAD_ANIM_MOVE_LEFT, 300, 0, false);
}

static void m1_start_btn_event_cb(lv_event_t *e) {
  Serial.println("🚀 启动 Mission 1");
  mission1_state = 1;
  mission2_state = 0;
  mission3_state = 0;
  mission4_state = 0;
  send_to_openmv(1);
  pending_audio = "/A.mp3";
  trigger_pink_flash = true;
  current_mode = 1;
  is_motor_on = true;
  SetPWM(1, 80);
  SetPWM(2, 80);
}

static void m2_start_btn_event_cb(lv_event_t *e) {
  Serial.println("🚀 启动 Mission 2");
  mission1_state = 0;
  mission2_state = 1;
  mission3_state = 0;
  mission4_state = 0;
  send_to_openmv(1);
  pending_audio = "/A.mp3";
  trigger_pink_flash = true;
  current_mode = 1;
  is_motor_on = true;
  SetPWM(1, 80);
  SetPWM(2, 80);
  m2_timer = millis();
}

static void m3_start_btn_event_cb(lv_event_t *e) {
  Serial.println("🚀 启动 Mission 3");
  mission1_state = 0;
  mission2_state = 0;
  mission3_state = 1;
  mission4_state = 0;
  send_to_openmv(2);
  m2_timer = millis();
  is_motor_on = false;
  SetPWM(1, 0);
  SetPWM(2, 0);

  current_target = 0;
  is_sweep_done = false;
  is_back_done = false;
}

static void m4_start_btn_event_cb(lv_event_t *e) {
  Serial.println("🚀 启动 Mission 4");
  mission1_state = 0;
  mission2_state = 0;
  mission3_state = 0;
  mission4_state = 1;  // 启动 M4 状态机
  send_to_openmv(2);
  m2_timer = millis();
  is_motor_on = false;
  SetPWM(1, 0);
  SetPWM(2, 0);

  current_target = 0;
  is_sweep_done = false;
  is_back_done = false;
}
// ==========================================
// 8. 界面构建
// ==========================================
void build_motor_screen() {
  motor_scr = lv_obj_create(NULL);

  lv_obj_t *back_btn = lv_btn_create(motor_scr);
  lv_obj_set_size(back_btn, 100, 50);
  lv_obj_align(back_btn, LV_ALIGN_TOP_LEFT, 10, 10);
  lv_obj_t *back_label = lv_label_create(back_btn);
  lv_label_set_text(back_label, "Back");
  lv_obj_center(back_label);
  lv_obj_add_event_cb(back_btn, motor_back_btn_event_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_t *title = lv_label_create(motor_scr);
  lv_label_set_text(title, "Motor & Vision Monitor");
  lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
  lv_obj_align(title, LV_ALIGN_TOP_MID, 0, 20);

  openmv_data_label = lv_label_create(motor_scr);
  lv_label_set_text(openmv_data_label, "Error (PID): 0");
  lv_obj_set_style_text_font(openmv_data_label, &lv_font_montserrat_20, 0);
  lv_obj_align(openmv_data_label, LV_ALIGN_CENTER, 0, -20);

  steer_angle_label = lv_label_create(motor_scr);
  lv_label_set_text(steer_angle_label, "Steer Angle: 90°");
  lv_obj_set_style_text_font(steer_angle_label, &lv_font_montserrat_20, 0);
  lv_obj_align(steer_angle_label, LV_ALIGN_CENTER, 0, 20);

  motor_switch = lv_switch_create(motor_scr);
  lv_obj_set_size(motor_switch, 80, 40);
  lv_obj_align(motor_switch, LV_ALIGN_TOP_RIGHT, -15, 15);
  lv_obj_add_event_cb(motor_switch, motor_switch_event_cb, LV_EVENT_VALUE_CHANGED, NULL);
}

void build_servo_screen() {
  servo_scr = lv_obj_create(NULL);
  angle_label = lv_label_create(servo_scr);
  lv_obj_set_style_text_font(angle_label, &lv_font_montserrat_20, 0);
  lv_obj_align(angle_label, LV_ALIGN_TOP_MID, 0, 40);

  angle_slider = lv_slider_create(servo_scr);
  lv_slider_set_range(angle_slider, 0, 180);
  lv_obj_set_size(angle_slider, 250, 30);
  lv_obj_center(angle_slider);
  lv_obj_add_event_cb(angle_slider, slider_event_cb, LV_EVENT_VALUE_CHANGED, NULL);

  lv_obj_t *back_btn = lv_btn_create(servo_scr);
  lv_obj_set_size(back_btn, 100, 50);
  lv_obj_align(back_btn, LV_ALIGN_TOP_LEFT, 10, 10);
  lv_obj_t *back_label = lv_label_create(back_btn);
  lv_label_set_text(back_label, "Back");
  lv_obj_center(back_label);
  lv_obj_add_event_cb(back_btn, back_btn_event_cb, LV_EVENT_CLICKED, NULL);
}

void build_mission1_screen() {
  mission1_scr = lv_obj_create(NULL);

  lv_obj_t *back_btn = lv_btn_create(mission1_scr);
  lv_obj_set_size(back_btn, 100, 50);
  lv_obj_align(back_btn, LV_ALIGN_TOP_LEFT, 10, 10);
  lv_obj_t *back_label = lv_label_create(back_btn);
  lv_label_set_text(back_label, "Back");
  lv_obj_center(back_label);
  lv_obj_add_event_cb(back_btn, back_btn_event_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_t *start_btn = lv_btn_create(mission1_scr);
  lv_obj_set_size(start_btn, 140, 50);
  lv_obj_align(start_btn, LV_ALIGN_TOP_RIGHT, -10, 10);
  lv_obj_t *start_label = lv_label_create(start_btn);
  lv_label_set_text(start_label, "Start Motor");
  lv_obj_center(start_label);
  lv_obj_add_event_cb(start_btn, m1_start_btn_event_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_t *title = lv_label_create(mission1_scr);
  lv_label_set_text(title, "Mission 1\nReady to Start");
  lv_obj_set_style_text_align(title, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
  lv_obj_center(title);
}

void build_mission2_screen() {
  mission2_scr = lv_obj_create(NULL);

  lv_obj_t *back_btn = lv_btn_create(mission2_scr);
  lv_obj_set_size(back_btn, 100, 50);
  lv_obj_align(back_btn, LV_ALIGN_TOP_LEFT, 10, 10);
  lv_obj_t *back_label = lv_label_create(back_btn);
  lv_label_set_text(back_label, "Back");
  lv_obj_center(back_label);
  lv_obj_add_event_cb(back_btn, back_btn_event_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_t *start_btn = lv_btn_create(mission2_scr);
  lv_obj_set_size(start_btn, 140, 50);
  lv_obj_align(start_btn, LV_ALIGN_TOP_RIGHT, -10, 10);
  lv_obj_t *start_label = lv_label_create(start_btn);
  lv_label_set_text(start_label, "Start Motor");
  lv_obj_center(start_label);
  lv_obj_add_event_cb(start_btn, m2_start_btn_event_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_t *title = lv_label_create(mission2_scr);
  lv_label_set_text(title, "Mission 2\nReady to Start");
  lv_obj_set_style_text_align(title, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
  lv_obj_center(title);
}

void build_mission3_screen() {
  mission3_scr = lv_obj_create(NULL);

  lv_obj_t *back_btn = lv_btn_create(mission3_scr);
  lv_obj_set_size(back_btn, 100, 50);
  lv_obj_align(back_btn, LV_ALIGN_TOP_LEFT, 10, 10);
  lv_obj_t *back_label = lv_label_create(back_btn);
  lv_label_set_text(back_label, "Back");
  lv_obj_center(back_label);
  lv_obj_add_event_cb(back_btn, back_btn_event_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_t *start_btn = lv_btn_create(mission3_scr);
  lv_obj_set_size(start_btn, 140, 50);
  lv_obj_align(start_btn, LV_ALIGN_TOP_RIGHT, -10, 10);
  lv_obj_t *start_label = lv_label_create(start_btn);
  lv_label_set_text(start_label, "Start Motor");
  lv_obj_center(start_label);
  lv_obj_add_event_cb(start_btn, m3_start_btn_event_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_t *title = lv_label_create(mission3_scr);
  lv_label_set_text(title, "Mission 3\nReady to Start");
  lv_obj_set_style_text_align(title, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
  lv_obj_center(title);
}

void build_mission4_screen() {
  mission4_scr = lv_obj_create(NULL);

  lv_obj_t *back_btn = lv_btn_create(mission4_scr);
  lv_obj_set_size(back_btn, 100, 50);
  lv_obj_align(back_btn, LV_ALIGN_TOP_LEFT, 10, 10);
  lv_obj_t *back_label = lv_label_create(back_btn);
  lv_label_set_text(back_label, "Back");
  lv_obj_center(back_label);
  lv_obj_add_event_cb(back_btn, back_btn_event_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_t *start_btn = lv_btn_create(mission4_scr);
  lv_obj_set_size(start_btn, 140, 50);
  lv_obj_align(start_btn, LV_ALIGN_TOP_RIGHT, -10, 10);
  lv_obj_t *start_label = lv_label_create(start_btn);
  lv_label_set_text(start_label, "Start Motor");
  lv_obj_center(start_label);
  lv_obj_add_event_cb(start_btn, m4_start_btn_event_cb, LV_EVENT_CLICKED, NULL);

  lv_obj_t *title = lv_label_create(mission4_scr);
  lv_label_set_text(title, "Mission 4\nReady to Start");
  lv_obj_set_style_text_align(title, LV_TEXT_ALIGN_CENTER, 0);
  lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
  lv_obj_center(title);
}

void build_main_screen() {
  main_scr = lv_obj_create(NULL);
  lv_obj_t *cont = lv_obj_create(main_scr);
  lv_obj_set_size(cont, LV_PCT(100), LV_PCT(100));
  lv_obj_set_flex_flow(cont, LV_FLEX_FLOW_ROW_WRAP);
  lv_obj_set_flex_align(cont, LV_FLEX_ALIGN_SPACE_EVENLY, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_SPACE_EVENLY);

  const char *btn_names[9] = { "Motor", "SPK", "Servo 1", "Mode 1", "Mode 2", "Mission 1", "Mission 2", "Mission 3", "Mission 4" };

  for (int i = 0; i < 9; i++) {
    lv_obj_t *btn = lv_btn_create(cont);
    lv_obj_set_size(btn, 110, 60);

    lv_obj_t *label = lv_label_create(btn);
    lv_label_set_text(label, btn_names[i]);
    lv_obj_set_style_text_font(label, &lv_font_montserrat_20, 0);
    lv_obj_center(label);

    if (strcmp(btn_names[i], "Motor") == 0) {
      lv_obj_add_event_cb(btn, enter_motor_scr_event_cb, LV_EVENT_CLICKED, NULL);
    } else if (strcmp(btn_names[i], "SPK") == 0) {
      lv_obj_add_event_cb(btn, btn_click_event_cb, LV_EVENT_CLICKED, (void *)btn_names[i]);
    } else if (strcmp(btn_names[i], "Servo 1") == 0) {
      lv_obj_add_event_cb(btn, enter_servo_scr_event_cb, LV_EVENT_CLICKED, (void *)(uintptr_t)0);
    } else if (strcmp(btn_names[i], "Mission 1") == 0) {
      lv_obj_add_event_cb(btn, mission1_btn_event_cb, LV_EVENT_CLICKED, NULL);
    } else if (strcmp(btn_names[i], "Mission 2") == 0) {
      lv_obj_add_event_cb(btn, mission2_btn_event_cb, LV_EVENT_CLICKED, NULL);
    } else if (strcmp(btn_names[i], "Mission 3") == 0) {
      lv_obj_add_event_cb(btn, mission3_btn_event_cb, LV_EVENT_CLICKED, NULL);
    } else if (strcmp(btn_names[i], "Mission 4") == 0) {
      lv_obj_add_event_cb(btn, mission4_btn_event_cb, LV_EVENT_CLICKED, NULL);
    } else {
      lv_obj_add_event_cb(btn, mode_btn_event_cb, LV_EVENT_CLICKED, (void *)btn_names[i]);
    }
  }
}

static void anim_update_cb(void *var, int32_t v) {
  lv_bar_set_value((lv_obj_t *)var, v, LV_ANIM_ON);
}
static void anim_ready_cb(lv_anim_t *a) {
  lv_scr_load_anim(main_scr, LV_SCR_LOAD_ANIM_FADE_ON, 800, 0, true);

  send_to_openmv(1);
}

void build_boot_screen() {
  boot_scr = lv_obj_create(NULL);
  lv_scr_load(boot_scr);

  lv_obj_t *title = lv_label_create(boot_scr);
  lv_label_set_text(title, "ESP32-P4 Smart System");
  lv_obj_set_style_text_font(title, &lv_font_montserrat_20, 0);
  lv_obj_align(title, LV_ALIGN_CENTER, 0, -40);

  loading_bar = lv_bar_create(boot_scr);
  lv_obj_set_size(loading_bar, 300, 20);
  lv_obj_align(loading_bar, LV_ALIGN_CENTER, 0, 30);
  lv_bar_set_range(loading_bar, 0, 100);

  lv_anim_t a;
  lv_anim_init(&a);
  lv_anim_set_var(&a, loading_bar);
  lv_anim_set_values(&a, 0, 100);
  lv_anim_set_time(&a, 2000);
  lv_anim_set_exec_cb(&a, anim_update_cb);
  lv_anim_set_ready_cb(&a, anim_ready_cb);
  lv_anim_start(&a);
}

// ==========================================
// 10. Setup & Loop
// ==========================================
void setup() {
  Serial.begin(115200);
  delay(500);

  pinMode(PA_ENABLE, OUTPUT);
  digitalWrite(PA_ENABLE, HIGH);

  Wire.begin(I2C_SDA, I2C_SCL, 400000);
  MySerial.begin(115200, SERIAL_8N1, OPENMV_RX, OPENMV_TX);

  motor_init();
  ledcAttachChannel(SERVO1_PIN, 50, 12, 5);
  ledcAttachChannel(SERVO2_PIN, 50, 12, 6);
  ledcAttachChannel(SERVO3_PIN, 50, 12, 7);

  current_mode = 1;
  setServoAngle(0, 90);
  setServoAngle(1, 90);
  setServoAngle(2, 25);

  board = new esp_panel::board::Board();
  board->init();
  board->begin();
  if (board->getBacklight()) board->getBacklight()->setBrightness(100);

  es.begin(I2C_SDA, I2C_SCL, 400000);
  es.setVolume(90);

  SD_MMC.setPins(SDMMC_CLK, SDMMC_CMD, SDMMC_D0, SDMMC_D1, SDMMC_D2, SDMMC_D3);
  SD_MMC.begin("/sdcard", false);
  audio.setPinout(I2S_BCLK, I2S_LRC, I2S_DOUT, I2S_MCLK);
  audio.setVolume(21);

  lvgl_port_init(board->getLCD(), board->getTouch());

  // 顺序加载各个 UI 屏幕
  build_main_screen();
  build_servo_screen();
  build_motor_screen();
  build_mission1_screen();
  build_mission2_screen();
  build_mission3_screen();
  build_mission4_screen();
  build_boot_screen();

  motor_ui_timer = lv_timer_create(motor_ui_timer_cb, 50, NULL);
  lv_timer_create(global_ui_timer_cb, 50, NULL);

  // 初始化 OpenMV 发送队列
  openmv_tx_queue = xQueueCreate(10, sizeof(uint8_t));

  // 挂载 5 个独立的系统核心任务 (已删除散列任务并替换为 task_ServoControl)
  xTaskCreatePinnedToCore(lvgl_port_task, "LVGL", 8192, NULL, 5, NULL, 1);
  xTaskCreatePinnedToCore(task_OpenMV_Receive, "OpenMV_Rx", 4096, NULL, 4, NULL, 0);
  xTaskCreatePinnedToCore(task_OpenMV_Transmit, "OpenMV_Tx", 2048, NULL, 4, NULL, 0);
  xTaskCreatePinnedToCore(task_StateMachine, "State_Machine", 4096, NULL, 4, NULL, 0);
  xTaskCreatePinnedToCore(task_Audio, "Audio_Task", 4096, NULL, 5, NULL, 0);
  xTaskCreatePinnedToCore(task_ServoControl, "Servo_Task", 4096, NULL, 4, NULL, 0);
}

void loop() {
  vTaskDelete(NULL);
}