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

# Ioniq 6: the driving model comes from the model manager (Crumbly Cheddar, bundle 79, since Nov 30).
# To run a pkl outside the registry, export COMBINED_MODEL_PKL (+ COMBINED_MODEL_GENERATION) here;
# modeld_v2 ignores it when the file is missing and on the chestnut path.
