for i in {20..100..20}; do
  for j in lacam3; do
    nohup bash test_planners/runpl.sh -p "$j" -n "$i" -f example_problems/city.domain/paris_1_256_250.json &
  done
done
