#!/bin/bash
# Headless demo of the Fisher Information Field (act_map), no Unreal needed:
#  1. act_map gtests
#  2. exp_complexity with the ICRA19 Table I setting (5000 landmarks, 75k voxels, 500k queries,
#     0.5% visible): build/query time and memory of info / trace kernels vs. point cloud
#  3. exp_optim_orient on the bundled two_walls / four_walls maps (ICRA19 Fig. 3) + angular
#     error of the field's optimal views w.r.t. the exact point-cloud ones
#  4. exp_compare_diff_maps (random 1000 landmarks; quadratic and GP fields vs point cloud:
#     memory, query time, FIM error, optimal orientations) + the upstream analysis script
# Results are copied to /out if it is mounted.
source /ws/devel/setup.bash
export OMP_NUM_THREADS=${OMP_NUM_THREADS:-3}
AM=/ws/src/rpg_information_field/act_map
OUT=/out; mkdir -p $OUT 2>/dev/null || OUT=/tmp/out; mkdir -p $OUT
ok=1
echo "[demo] host load: $(cat /proc/loadavg)"

if [ "${SKIP_TESTS:-0}" != 1 ]; then
  echo "===== [demo] 1. unit tests"
  /docker/run_tests.sh || ok=0
fi

echo "===== [demo] 2. exp_complexity (ICRA19 Table I setting)"
/ws/devel/lib/act_map/exp_complexity --n_voxels=75000 --n_points=5000 --n_queries=500000 \
    --n_viz_ratio=0.005 --alsologtostderr 2>&1 | tee $OUT/exp_complexity.log
grep -q "Query using trace kernels took" $OUT/exp_complexity.log || ok=0

echo "===== [demo] 3. exp_optim_orient (ICRA19 Fig. 3)"
for m in two_walls four_walls; do
  python /docker/nolatex.py $AM/scripts/exp_optim_orient.py $m 2>&1 | tail -n 20
  d=$(ls -td $AM/trace/exp_optim_orient/${m}_* | head -1)
  echo "[optim_orient] map $m -> $d"
  python /docker/optim_orient_errors.py "$d" || ok=0
done

echo "===== [demo] 4. exp_compare_diff_maps (${GP_LIST:-sim_gp_list.txt})"
/ws/devel/lib/act_map/exp_compare_diff_maps -v=0 -gp_list ${GP_LIST:-sim_gp_list.txt} \
    -n_query ${N_QUERY:-200} -n_optim_orient ${N_OPTIM_ORIENT:-200} 2>&1 | tail -n 40
cd $AM/trace/exp_compare_diff_maps && \
  python /docker/nolatex.py $AM/scripts/exp_compare_diff_maps.py --res_dir ./ \
    --analyze_config ../../params/analyze_sim_maps_config.yaml 2>&1 | tail -n 80
for f in complexity_table.txt fim_fro_diff_table.txt; do
  f=$AM/trace/exp_compare_diff_maps/analysis_results/$f
  if [ -f "$f" ]; then echo "--- $(basename $f)"; cat "$f"; echo; else echo "[demo] missing $f"; ok=0; fi
done

cp -r $AM/trace $OUT/ 2>/dev/null
echo "[demo] host load: $(cat /proc/loadavg)"
if [ $ok = 1 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; exit 1; fi
