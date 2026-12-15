#ifndef WALL_FOLLOW_TRIAL_H
#define WALL_FOLLOW_TRIAL_H

#include <stdio.h>
#include <webots/robot.h>
#include <webots/supervisor.h>

#define TIME_STEP 64
#define NUM_SENSORS 8
#define NUM_WHEELS 2
#define RIGHT_SIDE_SENSOR 2
#define FRONT_RIGHT_SENSOR 1
#define REAR_RIGHT_SENSOR 3

typedef struct {
  int calibrate;
  int distance_only;
  int heading_trial;
  // Lateral offset in metres for the heading trials, along the world Y axis.
  double start_offset;
  const char *log_path;
  double wall_target_reading;
  double heading_reference;
  double heading_gain;
  FILE *log;
  // Only set when Supervisor access is available for recording the pose.
  WbNodeRef tracked_robot;
  double start_time;
} Trial;

typedef enum { TRIAL_READY, TRIAL_STOPPED, TRIAL_FAILED } TrialSetup;

int parse_trial_options(int argc, char **argv, Trial *trial);
TrialSetup prepare_trial(Trial *trial, const WbDeviceTag sensors[NUM_SENSORS]);

int calibrate_distance(const WbDeviceTag sensors[NUM_SENSORS], double *setpoint);
int prepare_heading_trial(const WbDeviceTag sensors[NUM_SENSORS], double offset, double *reference, double *gain);

int start_trial_log(Trial *trial);
int log_sample(const Trial *trial, const double readings[NUM_SENSORS], const double speed[NUM_WHEELS]);
void close_trial_log(Trial *trial);

#endif
