#!/bin/bash
# Runs a command in the OpenGigaFlow image (scripts/apptainer/opengigaflow_cuda12.8.def), after job_env.sh:
#   bash "$PD/scripts/slurm/container_exec.sh" python -m opengigaflow.rl train ...
# The checkout and OGF_CONTAINER_BINDS (comma-separated host paths) are bound at their own paths; the job's environment
# passes in. srun/sbatch/scontrol stay outside: the image has no SLURM, so wrap the command an srun step runs, not srun.
[ -n "${PD:-}" ] || { echo "container_exec.sh: PD is unset; source scripts/slurm/job_env.sh first" >&2; exit 1; }
[ -e "$OGF_CONTAINER" ] || { echo "container_exec.sh: no container image at OGF_CONTAINER=$OGF_CONTAINER" >&2; exit 1; }
CONTAINER_RUNTIME=$(command -v apptainer || command -v singularity) || {
    echo "container_exec.sh: neither apptainer nor singularity is on PATH" >&2
    exit 1
}
exec "$CONTAINER_RUNTIME" exec --nv --bind "$PD${OGF_CONTAINER_BINDS:+,$OGF_CONTAINER_BINDS}" --pwd "$PWD" "$OGF_CONTAINER" "$@"
