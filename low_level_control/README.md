# Low-level control

Owner: Basyouni.

Store embedded firmware, motor speed control, encoder acquisition, actuator interfaces, and communication code here. Document controller rates, saturation, feedback units, command protocol, and emergency-stop behavior in docs before hardware testing.

## Code

ESP32 firmware: [amr_esp_driver.ino](../integrated_system/esp32/amr_esp_driver.ino): wheel PID (Kp 0.15, Ki 1.0, Kd 0), encoders, MPU6050, ultrasonic, 200 ms watchdog.
Pi side of the serial link: [driver.py](../integrated_system/ros2_ws/src/amr_system/amr_system/driver.py), protocol in [ESP_PROTOCOL.md](../integrated_system/docs/ESP_PROTOCOL.md).
