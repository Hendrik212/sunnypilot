#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

if [ -z "$AGNOS_VERSION" ]; then
  export AGNOS_VERSION="20.8-sunnypilot.1"
fi

export STAGING_ROOT="/data/safe_staging"

# Ioniq 6: the driving model comes from the model manager (Cheddar, bundle 77, since Dec 1; Crumbly 79 drove worse).
# To run a pkl outside the registry, export COMBINED_MODEL_PKL (+ COMBINED_MODEL_GENERATION) here;
# modeld_v2 ignores it when the file is missing and on the chestnut path.
