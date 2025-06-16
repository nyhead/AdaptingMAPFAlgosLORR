#!/usr/bin/bash



DEFAULT_PLANNER='eecbs'
DEFAULT_NUM_AGENTS=30
DEFAULT_PROBLEM='example_problems/random.domain/random_32_32_20_100.json'
PARAMETERS_FILE='parameters.txt' 
DEFAULT_LOOKAHEAD=3


usage() {
  echo "Usage: $0 [-p <planner_name>] [-n <num_agents>] [-f <problem_file>] [-h]"
  echo "  -p : Planner name (default: $DEFAULT_PLANNER)"
  echo "  -n : Number of agents (default: $DEFAULT_NUM_AGENTS)"
  echo "  -f : Problem JSON file path (default: $DEFAULT_PROBLEM)"
  echo "  -h : Display this help message"
  echo "  -l : Lookahead (default: $DEFAULT_LOOKAHEAD)"
  exit 1
}



planner="$DEFAULT_PLANNER"
num_agents="$DEFAULT_NUM_AGENTS"
problem="$DEFAULT_PROBLEM"
lookahead = "$DEFAULT_LOOKAHEAD"

while getopts ":p:n:f:l:h" opt; do
  case ${opt} in
    p )
      planner=$OPTARG
      ;;
    n )
      
      if ! [[ "$OPTARG" =~ ^[0-9]+$ ]]; then
        echo "Error: Number of agents (-n) must be an integer." >&2
        usage
      fi
      num_agents=$OPTARG
      ;;
    f )
      problem=$OPTARG
      
      if [ ! -f "$problem" ]; then
          echo "Error: Problem file '$problem' not found." >&2
          exit 1
      fi
      ;;
    l )
      lookahead=$OPTARG
      ;;
    h )
      usage
      ;;
    \? )
      echo "Invalid option: -$OPTARG" 1>&2
      usage
      ;;
    : )
      echo "Invalid option: -$OPTARG requires an argument" 1>&2
      usage
      ;;
  esac
done
shift $((OPTIND -1)) 




problem_basename=$(basename "$problem")

problem_basename_noext="${problem_basename%.json}"
out="test_planners/${planner}/${planner}_${num_agents}_${problem_basename_noext}_lookahead_${lookahead}.json" 



echo "--- Configuration ---"
echo "Planner: $planner"
echo "Number of Agents: $num_agents"
echo "Problem File: $problem"
echo "Parameters File: $PARAMETERS_FILE"
echo "Output File: $out"
echo "---------------------"




echo "Updating planner in $PARAMETERS_FILE to: $planner"
PARAMETERS_FILE="${PARAMETERS_FILE%.*}"

if [ -f "$PARAMETERS_FILE.txt" ]; then
    PARAMETERS_FILE_N="$(basename $PARAMETERS_FILE)_$planner_$num_agents.txt"
    sed "s/\(^Planner: \).*/\1$planner/" "$PARAMETERS_FILE.txt" > "$PARAMETERS_FILE_N"
    PARAMETERS_FILE="$PARAMETERS_FILE_N"
    
    
else
    echo "Warning: Parameters file '$PARAMETERS_FILE' not found. Skipping update."
fi





echo "Updating teamSize in $problem to: $num_agents"

filename=$(basename "$problem")
name_no_ext="${filename%.*}"
mkdir -p "temp/"
temp_json="temp/${name_no_ext}_${planner}_${num_agents}.json"
touch "$temp_json"


if sed -E "s/^(\s*\"teamSize\":\s*)[0-9]+(,)?\s*$/\\1$num_agents\\2/" "$problem" > "$temp_json"; then
    
    if ! cmp -s "$problem" "$temp_json"; then
        mv "$temp_json" "$(dirname $problem)"
        echo "Successfully updated teamSize in $problem."
    else
        echo "teamSize in $problem is already $num_agents. No changes made."
        rm "$temp_json" 
    fi
else
    echo "Error updating teamSize in $problem." >&2
    rm "$temp_json" 
    exit 1 
fi
temp_json="$(dirname $problem)/$(basename $temp_json)"


echo "Running planner with problem: $temp_json"
echo "Outputting results to file: $out"


if [ ! -x "./build/lifelong" ]; then
    echo "Error: Planner executable './build/lifelong' not found or not executable." >&2
    exit 1
fi
./build/lifelong --parametersFile "$PARAMETERS_FILE" --lookahead "$lookahead" --inputFile "$temp_json" --output "$out" 

echo "Script finished successfully."
