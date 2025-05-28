for i in {20..100..20}; do
  for j in eecbs; do
    nohup bash test_planners/runpl.sh -l 10 -p "$j" -n "$i" -f example_problems/warehouse.domain/sortation_large_2000.json &
  done
done
