#include "wall_follow_trial.h"

#include <errno.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

static FILE *open_trial_log(const char *path) {
  const size_t length = strlen(path);
  const size_t stem_length = length >= 4 && strcmp(path + length - 4, ".csv") == 0 ? length - 4 : length;
  const size_t capacity = length + 32;
  char *candidate = malloc(capacity);
  if (!candidate)
    return NULL;

  memcpy(candidate, path, length + 1);
  // Keep the original CSV and give repeat runs a numbered suffix.
  FILE *log = fopen(candidate, "wx");
  for (unsigned int run = 2; !log && errno == EEXIST && run <= 10000; ++run) {
    snprintf(candidate + stem_length, capacity - stem_length, "-%u.csv", run);
    log = fopen(candidate, "wx");
  }
  const int open_error = errno;
  if (log) {
    printf("Recording trial to %s\n", candidate);
    fflush(stdout);
  }
  free(candidate);
  errno = open_error;
  return log;
}

int start_trial_log(Trial *trial) {
  if (trial->log_path) {
    trial->log = open_trial_log(trial->log_path);
    if (!trial->log) {
      perror(trial->log_path);
      return -1;
    }
    fprintf(trial->log, "time_s,ps2,target,ps1,ps3,x_m,y_m,ps0,ps7,yaw_rad,left_rad_s,right_rad_s\n");
    if (wb_robot_get_supervisor())
      trial->tracked_robot = wb_supervisor_node_get_self();
  }
  // Start the elapsed time after any calibration steps.
  trial->start_time = wb_robot_get_time();
  return 0;
}

int log_sample(const Trial *trial, const double readings[NUM_SENSORS], const double speed[NUM_WHEELS]) {
  if (!trial->log)
    return 0;

  // Without Supervisor access the pose columns read nan. The sensor and motor data still get logged.
  const double *position = trial->tracked_robot ? wb_supervisor_node_get_position(trial->tracked_robot) : NULL;
  const double *orientation = trial->tracked_robot ? wb_supervisor_node_get_orientation(trial->tracked_robot) : NULL;
  const double yaw = orientation ? atan2(orientation[3], orientation[0]) : NAN;
  if (fprintf(trial->log, "%.3f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n",
              wb_robot_get_time() - trial->start_time,
              readings[RIGHT_SIDE_SENSOR], trial->wall_target_reading, readings[FRONT_RIGHT_SENSOR],
              readings[REAR_RIGHT_SENSOR], position ? position[0] : NAN, position ? position[1] : NAN,
              readings[0], readings[7], yaw, speed[0], speed[1]) < 0 ||
      fflush(trial->log) == EOF) {
    perror(trial->log_path);
    return -1;
  }
  return 0;
}

void close_trial_log(Trial *trial) {
  if (trial->log)
    fclose(trial->log);
}
