#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

if [ -z "$AGNOS_VERSION" ]; then
  export AGNOS_VERSION="20.6"
fi

export STAGING_ROOT="/data/safe_staging"

# Ioniq 6: drive on Cheddar (commaai PR 39255, compiled on the device on Nov 9). Crumbly Cheddar (model manager
# bundle 79) drove noticeably worse on Dec 1. The bundle stays selected: it makes manager run modeld_v2
# (modeld_tinygrad), and this pkl replaces its model. The Nov 9 pkl loads and runs with the Nov 30 tinygrad.
# modeld_v2 ignores it when the file is missing (falls back to the bundle) and on the chestnut path.
export COMBINED_MODEL_PKL="/data/media/0/models/cheddar_build/driving_cheddar_pr39255_tinygrad.pkl"
export COMBINED_MODEL_GENERATION=12
