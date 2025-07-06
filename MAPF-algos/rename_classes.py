#!/usr/bin/env python3
import os
import re

# Define the directory path and prefix
project_dir = "./"  # Root directory of your project
prefix = 'LNS2_PREFIX_'  # Replace with your desired prefix

# List of symbols you want to prefix
conflicting_symbols = [
    # 'Time',
    'node_selection'
    # 'ConstraintsHasher',
    # 'conflict_selection'
    # 'conflict_type',
    # 'conflict_priority',
    # 'constraint_type',
    # 'RANDOM_WALK_STEPS',
    # 'HLNode',
    # 'IPMutexPropagation',
    # 'SpaceTimeAStar',
    # 'MDDTable',
    # 'SyncMDD'
    # 'SIPP'
    # 'Nodes',
    # 'Paths',
    # 'Agent',
    # 'MDDNode',
    # 'heuristics_type',
    # 'Constraint',
    # 'CBS',
    # 'CBSHeuristic',
    # 'CBSNode',
    # 'Conflict',
    # 'ConstraintPropagation',
    # 'CorridorReasoning',
    # 'ECBS',
    # 'ECBSNode',
    # 'GCBS',
    # 'GCBSNode',
    # 'IncrementalPairwiseMutexPropagation',
    # 'MDD',
    # 'MutexReasoning',
    # 'PBS',
    # 'RectangleReasoning',
    # 'winPIBT',
    # 'Vec2f',
    # 'Task',
    # 'Solver',
    # 'Problem',
    # 'Grid',
    # 'SimpleGrid',
    # 'PIBT',
    # 'PPS',
    # 'PIBT_Agent',
    # 'Node',
    # 'MAPF',
    # 'Graph',
    # 'LLNode',
    # 'AStarNode',
    # 'SIPPNode',
    # 'SingleAgentSolver',
    # 'ReservationTable',
    # 'ConstraintTable',
    # 'PathTable',
    # 'BasicLNS',
    # 'LNS',
    # 'Instance',
    # 'InitLNS',
    # 'PathEntry',
    # 'Path',
    # 'AnytimeEECBS',
    # 'AnytimeBCBS',
    # 'IterationStats'
    # Add all the symbols you need to prefix
]

def prefix_symbols_in_files():
    # Collect all .cpp and .h files in the project directory
    source_files = []
    for root, _, files in os.walk(project_dir):
        for file_name in files:
            if file_name.endswith(('.cpp', '.h', '.hpp')):
                file_path = os.path.join(root, file_name)
                source_files.append(file_path)
    
    # For each symbol, replace it with the prefixed version in all files
    for symbol in conflicting_symbols:
        prefixed_symbol = f"{prefix}{symbol}"
        # Use negative lookbehind and negative lookahead to ensure that the symbol
        # is not immediately preceded or followed by alphanumeric or underscore characters.
        word_pattern = rf'(?<![A-Za-z0-9_]){re.escape(symbol)}(?![A-Za-z0-9_])'
        
        for file_path in source_files:
            with open(file_path, 'r') as file:
                lines = file.readlines()
            
            new_lines = []
            modified = False
            for line in lines:
                # Skip lines that are #include directives
                if re.match(r'^\s*#\s*include', line):
                    new_lines.append(line)
                    continue

                # Replace symbol occurrences in other lines
                new_line = re.sub(word_pattern, prefixed_symbol, line)
                if new_line != line:
                    modified = True
                new_lines.append(new_line)
            
            if modified:
                with open(file_path, 'w') as file:
                    file.writelines(new_lines)
                print(f"Prefixed '{symbol}' to '{prefixed_symbol}' in {file_path}")

# Run the function
if __name__ == "__main__":
    prefix_symbols_in_files()
