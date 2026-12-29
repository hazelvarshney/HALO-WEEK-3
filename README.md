WEEK 3

# MAVLink Communication

MAVLink is used for communication between an autopilot software and the ground control station.

<img width="1920" height="1080" alt="Screenshot (433)" src="https://github.com/user-attachments/assets/1443312f-276b-47af-8720-a4eac55e1ae3" />

# Telemetry logging: 
<img width="1920" height="1080" alt="Screenshot (442)" src="https://github.com/user-attachments/assets/caea9752-9b26-4191-8a3a-bf04766721fd" />

## Parameters:
1. lan - Represents the geographical latitude of our drone.
2. lon - Represents the geographical longitude of out drone.
3. roll_deg - Represents the rotation of the UAV around its longitudinal axis.
4. pitch_deg - Represents the rotation around the lateral axis.
5. yaw_deg - Indicates the direction the UAV is facing.
6. armed - check whether our drone is armed or not.
7. rel_alt_m - Represents UAV's altitude relative to its home position.

# Autonomous Mission Scripting

https://github.com/user-attachments/assets/e623d2f5-e876-4559-8189-c383fe76c7da

# IMU Fundamentals:
An IMU stands for Inertial Measurement Unit. It measures the movement and orientation of our drone.

It contains an: 
1. Accelerometer - Measures the acceleration along the three axes.
2. Gyroscope - Measures the angular velocity along the three axes.

# I2C Communication and Sampling:
Protocol used for communication between a microcontroller (ESP32) with an IMU sensor, such as MP6050,
in order to retrieve accelerometer and gyroscope readings.

# Sampling: 
It is the process of reading measurements received from sensors at regular time intervals.
The sampling rate is the number of readings taken per second. For example sampling rate of 100 means 
100 readings taken per second.

## Calibration : 
Calibration is performed to correct errors in sensor measurements.

## Sensor Noise:
Unwanted variations that may be introduced in the sensors is known as sensor noise. We can use filtering 
techniques to get rid of this unwanted noise.

## Raw sensor estimates vs Autopilot estimates

Raw sensor estimates refer to the direct measurements received from the sensors.
Autopilot on the other hand combines measurements from multiple sensors using estimation techniques such
as sensor fusion and Kalman filtering.

# Stimulating sensor readings
<img width="1920" height="1080" alt="Screenshot (452)" src="https://github.com/user-attachments/assets/67ffdad4-15e7-43fa-8d4e-aa92d2b5ce2e" />

## Sensor Readings: 
<img width="1920" height="1080" alt="Screenshot (453)" src="https://github.com/user-attachments/assets/efedf604-b239-4eac-9694-2dcbcd5b619e" />

# Filtering: 
Filtering is used to reduce any unwanted fluctuations in the sensor measurements.

Here, I have used Moving Average Filter, which calculates the average of a particular number of sensor readings.
Let's say the window size is 10, that means the average of latest 10 readings is calculated, which gives us
smoother data.

<img width="1920" height="1080" alt="Screenshot (454)" src="https://github.com/user-attachments/assets/d801c6b2-aa3f-46bc-a026-5fddc9e142fe" />

