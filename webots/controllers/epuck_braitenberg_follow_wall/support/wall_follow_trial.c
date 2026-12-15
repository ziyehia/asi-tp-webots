#include "wall_follow_trial.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>

static const double default_wall_target_reading = 159.72;

int parse_trial_options(int argc, char **argv, Trial *trial) {
  // Argument order follows the scene files. With no trial options we use the final matrix.
  int arg = 1;
  trial->calibrate = argc > arg && strcmp(argv[arg], "--calibrate") == 0;
  arg += trial->calibrate;
  trial->distance_only = trial->calibrate;
  trial->wall_target_reading = default_wall_target_reading;
  if (!trial->calibrate && argc - arg >= 2 && strcmp(argv[arg], "--target") == 0) {
    // Keep the original distance and heading experiments reproducible.
    trial->distance_only = 1;
    char *end;
    trial->wall_target_reading = strtod(argv[arg + 1], &end);
    if (end == argv[arg + 1] || *end != '\0' || !isfinite(trial->wall_target_reading) ||
        trial->wall_target_reading < 0.0) {
      fprintf(stderr, "Invalid ps2 setpoint: %s\n", argv[arg + 1]);
      return -1;
    }
    arg += 2;
  }
  trial->heading_trial = argc > arg && strcmp(argv[arg], "--heading-trial") == 0;
  if (trial->heading_trial) {
    if (argc - arg < 2) {
      fprintf(stderr, "Missing offset after --heading-trial.\n");
      return -1;
    }
    char *end;
    trial->start_offset = strtod(argv[arg + 1], &end);
    if (end == argv[arg + 1] || *end != '\0' || !isfinite(trial->start_offset)) {
      fprintf(stderr, "Invalid lateral offset: %s\n", argv[arg + 1]);
      return -1;
    }
    arg += 2;
  }
  if (argc - arg == 2 && strcmp(argv[arg], "--log") == 0) {
    trial->log_path = argv[arg + 1];
    arg += 2;
  }
  if (arg != argc) {
    fprintf(stderr, "Usage: %s [--calibrate | --target VALUE] [--heading-trial OFFSET_M] [--log FILE.csv]\n",
            argv[0]);
    return -1;
  }

  return 0;
}

TrialSetup prepare_trial(Trial *trial, const WbDeviceTag sensors[NUM_SENSORS]) {
  // Finish any calibration or placement before opening the log.
  if (trial->calibrate && calibrate_distance(sensors, &trial->wall_target_reading) == -1)
    return TRIAL_STOPPED;
  if (trial->heading_trial &&
      prepare_heading_trial(sensors, trial->start_offset, &trial->heading_reference, &trial->heading_gain) == -1)
    return TRIAL_FAILED;

  return start_trial_log(trial) == -1 ? TRIAL_FAILED : TRIAL_READY;
}
