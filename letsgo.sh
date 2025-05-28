for i in {20..100..20}; do
  for j in eecbs; do
    nohup bash test_planners/runpl.sh -l 5 -p "$j" -n "$i" -f example_problems/random.domain/random_32_32_20_100.json &
  done
done
