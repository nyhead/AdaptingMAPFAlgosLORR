for i in {80}; do
  for j in lacam3; do
    nohup bash test_planners/runpl.sh -l 3 -p "$j" -n "$i" -f example_problems/game.domain/brc202d_500.json &
  done
done
