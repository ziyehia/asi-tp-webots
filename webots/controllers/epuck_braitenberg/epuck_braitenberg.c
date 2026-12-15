
// This controller is based on the Webots Braitenberg example for the e-puck.

#include <math.h>
#include <webots/distance_sensor.h>
#include <webots/motor.h>
#include <webots/robot.h>
#include <webots/light_sensor.h>

#define TIME_STEP 64
#define NUM_SENSORS 8
#define NUM_WHEELS 2
#define BOUND(value, lower, upper) (((value) < (lower)) ? (lower) : ((value) > (upper)) ? (upper) : (value))

static const double range = 512.0;
static const double max_speed = 6.28;
static const double speed_unit = 0.00628;

static const char *const sensor_names[NUM_SENSORS] = {
  "ps0", "ps1", "ps2", "ps3", "ps4", "ps5", "ps6", "ps7"
};



// Rows correspond to sensor indices. Columns are the left and right motors.
// Weights from the Webots Braitenberg example.
static const double e_puck_matrix[NUM_SENSORS][NUM_WHEELS] = {
  {150, -35},
  {100, -15},
  {80, -10},
  {-10, -10},
  {-10, -10},
  {-10, 80},
  {-30, 100},
  {-20, 150}
};

static WbDeviceTag sensors[NUM_SENSORS];
static WbDeviceTag left_motor;
static WbDeviceTag right_motor;

static void initialize(void) {
  wb_robot_init();

  for (int i = 0; i < NUM_SENSORS; ++i) {
    sensors[i] = wb_robot_get_device(sensor_names[i]);
    wb_distance_sensor_enable(sensors[i], TIME_STEP);
  }

  left_motor = wb_robot_get_device("left wheel motor");
  right_motor = wb_robot_get_device("right wheel motor");
  // An infinite position target puts the wheels in velocity mode.
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);
}

int main(void) {
  initialize();

  while (wb_robot_step(TIME_STEP) != -1) {
    double sensors_value[NUM_SENSORS];
    double speed[NUM_WHEELS];

    for (int i = 0; i < NUM_SENSORS; ++i)
      sensors_value[i] = wb_distance_sensor_get_value(sensors[i]);

    for (int i = 0; i < NUM_WHEELS; ++i) {
      speed[i] = 0.0;
      for (int j = 0; j < NUM_SENSORS; ++j)
        // At 512 the proximity term is zero. Above it the weight acts with the opposite sign.
        speed[i] += speed_unit * e_puck_matrix[j][i] * (1.0 - (sensors_value[j] / range));

      speed[i] = BOUND(speed[i], -max_speed, max_speed);
    }

    wb_motor_set_velocity(left_motor, speed[0]);
    wb_motor_set_velocity(right_motor, speed[1]);
  }

  wb_robot_cleanup();
  return 0;
}
