#!/usr/bin/env bash
# SPEC 3.1: TiltCore (PX4 module source) against the pack reference CSVs.
#  1. replay: every row of the reference through the core (same measurements and law states) -> algorithm check
#  2. closed loop: host plant + core -> reference trajectories and SPEC 9 metrics
# Output: results/host/verify.txt
set -e
source "$(dirname "${BASH_SOURCE[0]}")/../scripts/paths.sh"
"$ROOT/sim_host/build.sh" > /dev/null
O=$ROOT/sim_host/out
S=$ROOT/spec/tiltrotor_pack/sim_python
mkdir -p "$O" "$ROOT/results/host"
for f in reference reference_measured reference_measured_nominal; do
	[ -f "$O/$f.csv" ] || gunzip -c "$S/$f.csv.gz" > "$O/$f.csv"
done
cd "$ROOT"
{
	echo "# TiltCore vs pack v19 references ($(date +%F), PX4 $(git -C "$PX4" rev-parse --short HEAD))"
	echo; echo "## replay (algorithm, step by step)"
	"$ROOT/sim_host/replay_ref" mode=continuous in="$O/reference.csv" out="$O/replay_continuous.csv" 2>&1
	python3 scripts/compare_ref.py "$O/replay_continuous.csv" "$O/reference.csv" --top 5 || true
	for n in "" _nominal; do
		nf=$([ -n "$n" ] && echo 1 || echo 0)
		"$ROOT/sim_host/replay_ref" mode=measured v18=1 nominal=$nf in="$O/reference_measured$n.csv" out="$O/replay_measured$n.csv" 2>&1
		python3 scripts/compare_ref.py "$O/replay_measured$n.csv" "$O/reference_measured$n.csv" --top 5 || true
	done
	echo; echo "## closed loop"
	"$ROOT/sim_host/tilt_sim" mode=continuous csv="$O/host_continuous.csv" 2>&1
	python3 scripts/compare_ref.py "$O/host_continuous.csv" "$O/reference.csv" --top 5 || true
	for n in "" _nominal; do
		nf=$([ -n "$n" ] && echo 1 || echo 0)
		"$ROOT/sim_host/tilt_sim" mode=measured v18=1 nominal=$nf csv="$O/host_measured$n.csv" 2>&1
		python3 scripts/compare_ref.py "$O/host_measured$n.csv" "$O/reference_measured$n.csv" --top 5 || true
	done
	echo; echo "## SPEC 9 metrics"
	python3 scripts/ref_metrics.py "$O/host_continuous.csv" "$O/reference.csv" "$O/host_measured.csv" \
		"$O/reference_measured.csv" "$O/host_measured_nominal.csv" "$O/reference_measured_nominal.csv"
} | tee "$ROOT/results/host/verify.txt"
