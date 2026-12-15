#include <math.h>
#include <webots/distance_sensor.h>
#include <webots/light_sensor.h>
#include <webots/motor.h>
#include <webots/robot.h>

#define TIME_STEP 64
#define SENSOR_COUNT 8

static const double cruise_speed = 2.0;
static const double max_speed = 6.28;
static const double open_space_reading = 66.0;
static const double dark_reading = 4095.0;
// Half the prototype gain because we now apply the correction to both wheels.
static const double light_steering_gain = 0.75;

// Right-wheel weights from Question 2. The left wheel uses the opposite sign.
static const double wall_weights[SENSOR_COUNT] = {
  0.017, 0.025, -0.0037, -0.025, 0.0, 0.0, -0.008, 0.017
};

// A light on the left increases the right wheel speed and decreases the left.
static const double light_weights[SENSOR_COUNT] = {
  -0.25, -0.75, -1.0, -0.5, 0.5, 1.0, 0.75, 0.25
};

static const char *const proximity_names[SENSOR_COUNT] = {
  "ps0", "ps1", "ps2", "ps3", "ps4", "ps5", "ps6", "ps7"
};

static const char *const light_names[SENSOR_COUNT] = {
  "ls0", "ls1", "ls2", "ls3", "ls4", "ls5", "ls6", "ls7"
};

static double clamp(double value, double lower, double upper) {
  return fmax(lower, fmin(upper, value));
}

static WbDeviceTag velocity_motor(const char *name) {
  const WbDeviceTag motor = wb_robot_get_device(name);
  // An infinite position target puts the wheel in velocity mode.
  wb_motor_set_position(motor, INFINITY);
  wb_motor_set_velocity(motor, 0.0);
  return motor;
}

int main(void) {
  wb_robot_init();

  WbDeviceTag proximity[SENSOR_COUNT], light[SENSOR_COUNT];
  for (int i = 0; i < SENSOR_COUNT; ++i) {
    proximity[i] = wb_robot_get_device(proximity_names[i]);
    wb_distance_sensor_enable(proximity[i], TIME_STEP);
    light[i] = wb_robot_get_device(light_names[i]);
    wb_light_sensor_enable(light[i], TIME_STEP);
  }
  const WbDeviceTag left_motor = velocity_motor("left wheel motor");
  const WbDeviceTag right_motor = velocity_motor("right wheel motor");

  while (wb_robot_step(TIME_STEP) != -1) {
    double wall_turn = 0.0;
    double light_turn = 0.0;
    for (int i = 0; i < SENSOR_COUNT; ++i) {
      const double proximity_signal = wb_distance_sensor_get_value(proximity[i]) - open_space_reading;
      // Raw light readings fall as the light gets brighter.
      const double brightness = clamp(1.0 - wb_light_sensor_get_value(light[i]) / dark_reading, 0.0, 1.0);
      wall_turn += wall_weights[i] * proximity_signal;
      light_turn += light_weights[i] * brightness;
    }

    // Add the two steering terms. Opposite wheel corrections keep the mean at cruise speed before clipping.
    const double turn = wall_turn + light_steering_gain * light_turn;
    wb_motor_set_velocity(left_motor, clamp(cruise_speed - turn, -max_speed, max_speed));
    wb_motor_set_velocity(right_motor, clamp(cruise_speed + turn, -max_speed, max_speed));
  }

  wb_robot_cleanup();
  return 0;
}
