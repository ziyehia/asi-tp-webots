#include "wall_follow_trial.h"

#include <math.h>
#include <webots/distance_sensor.h>

#define CALIBRATION_SAMPLES 16

int calibrate_distance(const WbDeviceTag sensors[NUM_SENSORS], double *setpoint) {
  // Take the reference with the robot stationary at the starting pose.
  double reading_sum = 0.0;
  for (int i = 0; i < CALIBRATION_SAMPLES; ++i) {
    if (wb_robot_step(TIME_STEP) == -1)
      return -1;
    reading_sum += wb_distance_sensor_get_value(sensors[RIGHT_SIDE_SENSOR]);
  }
  *setpoint = reading_sum / CALIBRATION_SAMPLES;
  printf("Calibrated ps2 setpoint: %.2f\n", *setpoint);
  fflush(stdout);
  return 0;
}

int prepare_heading_trial(const WbDeviceTag sensors[NUM_SENSORS], double offset, double *reference, double *gain) {
  const WbNodeRef robot = wb_supervisor_node_get_self();
  if (!robot) {
    fprintf(stderr, "Heading trials require supervisor access.\n");
    return -1;
  }
  const WbFieldRef rotation = wb_supervisor_node_get_field(robot, "rotation");
  const WbFieldRef translation = wb_supervisor_node_get_field(robot, "translation");
  if (!rotation || !translation)
    return -1;

  // Turn in place at 0 and +/-5 degrees so the distance stays fixed during calibration.
  const char *const poses[] = {"Parallel", "Toward wall", "Away from wall"};
  const double angles[] = {0.0, -0.0872664626, 0.0872664626};
  double differences[3];
  for (int pose = 0; pose < 3; ++pose) {
    const double orientation[] = {0.0, 0.0, 1.0, angles[pose]};
    wb_supervisor_field_set_sf_rotation(rotation, orientation);
    wb_supervisor_node_reset_physics(robot);
    if (wb_robot_step(TIME_STEP) == -1)
      return -1;

    double front = 0.0;
    double rear = 0.0;
    for (int sample = 0; sample < CALIBRATION_SAMPLES; ++sample) {
      if (wb_robot_step(TIME_STEP) == -1)
        return -1;
      front += wb_distance_sensor_get_value(sensors[FRONT_RIGHT_SENSOR]);
      rear += wb_distance_sensor_get_value(sensors[REAR_RIGHT_SENSOR]);
    }
    front /= CALIBRATION_SAMPLES;
    rear /= CALIBRATION_SAMPLES;
    differences[pose] = front - rear;
    printf("%s: ps1=%.2f, ps3=%.2f, difference=%.2f\n", poses[pose], front, rear, differences[pose]);
  }

  // Even when parallel, ps1 and ps3 give different readings at the same wall.
  *reference = differences[0];
  const double heading_span = differences[1] - differences[2];
  if (fabs(heading_span) < 12.0) {
    fprintf(stderr, "The two tilted poses gave too little contrast for heading calibration.\n");
    return -1;
  }
  // Aim for a 0.70 rad/s change per wheel between the two tilted poses.
  *gain = 0.70 / heading_span;

  // Set up the actual run parallel to the wall, with the requested offset along Y.
  const double *position = wb_supervisor_field_get_sf_vec3f(translation);
  const double start_position[] = {position[0], position[1] + offset, position[2]};
  const double parallel[] = {0.0, 0.0, 1.0, 0.0};
  wb_supervisor_field_set_sf_rotation(rotation, parallel);
  wb_supervisor_field_set_sf_vec3f(translation, start_position);
  wb_supervisor_node_reset_physics(robot);
  printf("Heading correction gain: %.6f\n", *gain);
  fflush(stdout);
  return wb_robot_step(TIME_STEP);
}
