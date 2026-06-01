#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <micro_ros_platformio.h>

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <sensor_msgs/msg/imu.h>

/* ===================== CONFIG ===================== */
char ssid[] = "PRABHU";
char password[] = "kee129..";

// Raspberry Pi IP
IPAddress agent_ip(10,52,106,239);
uint16_t agent_port = 8888;

MPU6050 mpu(Wire);

/* ===================== ROS OBJECTS ===================== */
rcl_publisher_t publisher;
sensor_msgs__msg__Imu imu_msg;
rcl_timer_t timer;
rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

#define RCCHECK(fn) { rcl_ret_t rc = fn; if (rc != RCL_RET_OK) error_loop(); }
#define RCSOFTCHECK(fn) { rcl_ret_t rc = fn; (void) rc; }

void error_loop() {
  while (1) {
    digitalWrite(2, !digitalRead(2)); 
    delay(100);
  }
}

/* ===================== TIMER CALLBACK (20 Hz) ===================== */
void timer_callback(rcl_timer_t *timer, int64_t last_call_time) {
  (void) last_call_time;
  if (timer != NULL) {
    mpu.update();

    // Accelerometer Data (Converted to m/s^2)
    // 1g = 9.80665 m/s^2
    imu_msg.linear_acceleration.x = mpu.getAccX() * 9.80665;
    imu_msg.linear_acceleration.y = mpu.getAccY() * 9.80665;
    imu_msg.linear_acceleration.z = mpu.getAccZ() * 9.80665;

    // Gyroscope Data (Converted to rad/s)
    // 1 deg/s = 0.0174533 rad/s
    imu_msg.angular_velocity.x = mpu.getGyroX() * 0.0174533;
    imu_msg.angular_velocity.y = mpu.getGyroY() * 0.0174533;
    imu_msg.angular_velocity.z = mpu.getGyroZ() * 0.0174533;

    RCSOFTCHECK(rcl_publish(&publisher, &imu_msg, NULL));
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(2, OUTPUT);

  // 1. Initialize I2C and MPU6050
  Wire.begin(21, 22);
  byte status = mpu.begin();
  Serial.print(F("MPU6050 status: "));
  Serial.println(status);
  
  if(status != 0) { 
    Serial.println("MPU6050 still not found!");
    error_loop(); 
  }

  Serial.println(F("Calculating offsets, keep sensor steady..."));
  delay(1000);
  mpu.calcOffsets(true, true); // Calibrate Gyro and Accel
  Serial.println(F("Calibration Done!\n"));

  // 2. WiFi & micro-ROS Setup
  set_microros_wifi_transports(ssid, password, agent_ip, agent_port);
  delay(2000);

  allocator = rcl_get_default_allocator();
  RCCHECK(rclc_support_init(&support, 0, NULL, &allocator));
  RCCHECK(rclc_node_init_default(&node, "mpu6050_node", "", &support));

  RCCHECK(
    rclc_publisher_init_default(
      &publisher,
      &node,
      ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
      "imu/data_raw"
    )
  );

  const unsigned int timer_timeout = 1000; 
  RCCHECK(rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(timer_timeout), timer_callback));
  RCCHECK(rclc_executor_init(&executor, &support.context, 1, &allocator));
  RCCHECK(rclc_executor_add_timer(&executor, &timer));
  
  Serial.println("Ready to Publish!");
}

void loop() {
  RCSOFTCHECK(rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)));
  delay(10);
}