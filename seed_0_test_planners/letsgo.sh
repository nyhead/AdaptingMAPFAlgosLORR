for i in {20..100..20}; do
  for j in lns2; do
    nohup bash test_planners/runpl.sh -l 3 -p "$j" -n "$i" -f example_problems/game.domain/brc202d_500.json &
  done
done

