#include <math.h>
#include <stdio.h>
#include <string.h>
#include <webots/compass.h>
#include <webots/distance_sensor.h>
#include <webots/emitter.h>
#include <webots/light_sensor.h>
#include <webots/motor.h>
#include <webots/receiver.h>
#include <webots/robot.h>

#define TIME_STEP 64
#define SENSOR_COUNT 8

// Approximate sensor bearings in the robot frame, starting at ls0.
static const double bearing[SENSOR_COUNT] = {-0.30, -0.85, -1.57, -2.72, 2.72, 1.57, 0.85, 0.30};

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

typedef struct {
  double turn_to_heading;
  double agreement;
  double lateral_spacing;
  double longitudinal_spacing;
  int count;
} Neighbors;

static Neighbors read_neighbors(WbDeviceTag receiver, double heading) {
  Neighbors neighbors = {0};
  // Use the packets available this step. Each one carries only the sender's heading.
  while (wb_receiver_get_queue_length(receiver) > 0) {
    if (wb_receiver_get_data_size(receiver) == sizeof(double)) {
      double other_heading;
      memcpy(&other_heading, wb_receiver_get_data(receiver), sizeof(other_heading));
      const double difference = other_heading - heading;
      neighbors.turn_to_heading += sin(difference);
      neighbors.agreement += cos(difference);
      // The receiver gives the sender direction along our forward X and left Y axes.
      const double *direction = wb_receiver_get_emitter_direction(receiver);
      // Webots models received signal strength as inverse distance squared.
      const double distance = 1.0 / sqrt(wb_receiver_get_signal_strength(receiver));
      // Increase repulsion below 12 cm while keeping a 16 cm spacing reference.
      const double spacing_error = distance - 0.16 - 4.0 * fmax(0.0, 0.12 - distance);
      neighbors.lateral_spacing += spacing_error * direction[1];
      neighbors.longitudinal_spacing += spacing_error * direction[0];
      ++neighbors.count;
    }
    wb_receiver_next_packet(receiver);
  }
  if (neighbors.count) {
    neighbors.turn_to_heading /= neighbors.count;
    neighbors.agreement /= neighbors.count;
    neighbors.lateral_spacing /= neighbors.count;
    neighbors.longitudinal_spacing /= neighbors.count;
  }
  return neighbors;
}

int main(void) {
  wb_robot_init();
  const WbDeviceTag left_motor = velocity_motor("left wheel motor");
  const WbDeviceTag right_motor = velocity_motor("right wheel motor");
  WbDeviceTag light[SENSOR_COUNT], proximity[SENSOR_COUNT];
  for (int i = 0; i < SENSOR_COUNT; ++i) {
    char name[16];
    snprintf(name, sizeof(name), "ls%d", i);
    light[i] = wb_robot_get_device(name);
    wb_light_sensor_enable(light[i], TIME_STEP);
    snprintf(name, sizeof(name), "ps%d", i);
    proximity[i] = wb_robot_get_device(name);
    wb_distance_sensor_enable(proximity[i], TIME_STEP);
  }
  const WbDeviceTag range_sensor = wb_robot_get_device("tof");
  wb_distance_sensor_enable(range_sensor, TIME_STEP);

  const WbDeviceTag compass = wb_robot_get_device("local compass");
  const WbDeviceTag emitter = wb_robot_get_device("emitter");
  const WbDeviceTag receiver = wb_robot_get_device("receiver");
  wb_compass_enable(compass, TIME_STEP);
  wb_receiver_enable(receiver, TIME_STEP);
  wb_emitter_set_range(emitter, 0.32);

  int passing_steps = 0;
  while (wb_robot_step(TIME_STEP) != -1) {
    const double *north = wb_compass_get_values(compass);
    // The compass gives north in the robot frame. Convert it to our heading in the shared frame.
    const double heading = atan2(-north[1], north[0]);
    wb_emitter_send(emitter, &heading, sizeof(heading));
    const Neighbors neighbors = read_neighbors(receiver, heading);

    // Use the strongest light ahead and behind for speed, and the left-right balance for turning.
    double front = 0.0, rear = 0.0, lateral = 0.0;
    for (int i = 0; i < SENSOR_COUNT; ++i) {
      const double brightness = clamp((3950.0 - wb_light_sensor_get_value(light[i])) / 3950.0, 0.0, 1.0);
      front = fmax(front, brightness * cos(bearing[i]));
      rear = fmax(rear, -brightness * cos(bearing[i]));
      lateral += brightness * sin(bearing[i]);
    }

    const double gap = wb_distance_sensor_get_value(range_sensor);
    const double front_right = wb_distance_sensor_get_value(proximity[0]);
    const double front_left = wb_distance_sensor_get_value(proximity[7]);
    // Pass to the right if the path ahead closes before a following gap forms.
    if (passing_steps == 0 && (gap < 45.0 || fmin(front_left, front_right) > 400.0))
      passing_steps = 48;

    // Start with light tracking and limit the speed using the front range reading.
    double speed = fmin(1.0 + 1.65 * front + 0.40 * rear, clamp(0.040 * (gap - 24.0), 0.0, 2.7));
    double turn = 0.9 * lateral;
    if (neighbors.count) {
      // Slow down while nearby headings disagree so robots have time to align.
      const double agreement = clamp((1.0 + neighbors.agreement) / 2.0, 0.0, 1.0);
      speed = fmin(speed, 0.35 + 2.2 * agreement);
      // Let spacing slow us to a stop, but only allow it to add 0.3 rad/s.
      speed = clamp(speed + 5.0 * neighbors.longitudinal_spacing, 0.0, speed + 0.3);
      speed = fmin(speed, clamp(0.040 * (gap - 24.0), 0.0, 2.7));
      turn = 0.25 * lateral + 3.8 * neighbors.turn_to_heading + 7.0 * neighbors.lateral_spacing;
    }
    turn = clamp(turn + 0.003 * (front_right - front_left), -2.0, 2.0);
    // Turn right for 19 steps, then move forward under range control for 29 steps.
    if (passing_steps > 0) {
      if (passing_steps > 29) {
        speed = 0.10;
        turn = -1.85;
      } else {
        speed = fmin(1.35, clamp(0.040 * (gap - 24.0), 0.0, 2.7));
        turn = clamp(0.003 * (front_right - front_left), -1.6, 1.6);
      }
      --passing_steps;
    }

    // Positive turn speeds up the right wheel, so the robot turns left.
    wb_motor_set_velocity(left_motor, speed - turn);
    wb_motor_set_velocity(right_motor, speed + turn);
  }

  wb_robot_cleanup();
  return 0;
}
