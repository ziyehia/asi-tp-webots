// This controller is based on the Webots Braitenberg example for the e-puck.

#include "support/wall_follow_trial.h"

#include <math.h>
#include <webots/distance_sensor.h>
#include <webots/motor.h>
#include <webots/robot.h>

static const double max_speed = 6.28;
static const double cruise_speed = 2.0;
// Convert the example weight to rad/s per raw sensor unit for the straight-wall trials.
static const double distance_gain = 0.00628 * 320.0 / 512.0;
// With no wall nearby, the proximity readings hover around this value.
static const double open_space_reading = 66.0;

// Rows are ps0 to ps7. Columns are left and right, in rad/s per raw unit.
static const double wall_weights[NUM_SENSORS][NUM_WHEELS] = {
  {-0.017,  0.017},   // Front-right obstacle: steer left.
  {-0.025,  0.025},   // More wall ahead than behind: steer away.
  { 0.0037, -0.0037}, // Right-side wall: draw the robot toward it.
  { 0.025, -0.025},   // Wall still behind on the right: turn back toward it.
  { 0.0,    0.0},
  { 0.0,    0.0},
  { 0.008, -0.008},   // Left-front obstacle: steer right.
  {-0.017,  0.017}    // Front-left obstacle: steer left.
};

static const char *const sensor_names[NUM_SENSORS] = {
  "ps0", "ps1", "ps2", "ps3", "ps4", "ps5", "ps6", "ps7"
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
  // An infinite position target puts the wheels in velocity mode in Webots.
  wb_motor_set_position(left_motor, INFINITY);
  wb_motor_set_position(right_motor, INFINITY);
  wb_motor_set_velocity(left_motor, 0.0);
  wb_motor_set_velocity(right_motor, 0.0);
}

int main(int argc, char **argv) {
  Trial trial = {0};
  if (parse_trial_options(argc, argv, &trial) == -1)
    return 1;

  initialize();
  const TrialSetup setup = prepare_trial(&trial, sensors);
  if (setup != TRIAL_READY) {
    wb_robot_cleanup();
    return setup == TRIAL_FAILED ? 1 : 0;
  }

  // The earlier straight-wall trials used a distance setpoint and an optional heading term.
  const double straight_weights[NUM_SENSORS][NUM_WHEELS] = {
    [FRONT_RIGHT_SENSOR] = {-trial.heading_gain, trial.heading_gain},
    [RIGHT_SIDE_SENSOR] = {-distance_gain, distance_gain},
    [REAR_RIGHT_SENSOR] = {trial.heading_gain, -trial.heading_gain}
  };
  const bool straight_trial = trial.distance_only || trial.heading_trial;
  const double (*weights)[NUM_WHEELS] = straight_trial ? straight_weights : wall_weights;
  const double background = straight_trial ? 0.0 : open_space_reading;
  // Fold the reference distance and parallel heading into the two wheel biases.
  const double offset = straight_trial ? distance_gain * trial.wall_target_reading +
                                        trial.heading_gain * trial.heading_reference : 0.0;

  int status = 0;
  while (wb_robot_step(TIME_STEP) != -1) {
    double sensors_value[NUM_SENSORS];
    double speed[NUM_WHEELS] = {cruise_speed + offset, cruise_speed - offset};

    for (int i = 0; i < NUM_SENSORS; ++i)
      sensors_value[i] = wb_distance_sensor_get_value(sensors[i]);

    for (int sensor = 0; sensor < NUM_SENSORS; ++sensor)
      for (int wheel = 0; wheel < NUM_WHEELS; ++wheel)
        speed[wheel] += weights[sensor][wheel] * (sensors_value[sensor] - background);

    // Save the requested speeds before clipping so the CSV shows when the matrix asks for too much.
    if (log_sample(&trial, sensors_value, speed) == -1) {
      status = 1;
      break;
    }

    // Bound the command at the motor interface.
    wb_motor_set_velocity(left_motor, fmax(-max_speed, fmin(max_speed, speed[0])));
    wb_motor_set_velocity(right_motor, fmax(-max_speed, fmin(max_speed, speed[1])));
  }

  close_trial_log(&trial);
  wb_robot_cleanup();
  return status;
}
