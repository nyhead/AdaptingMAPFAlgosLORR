
seeds      = [3704,106,1259,2082,2795]
agents     = [250,500,750,1000]                    # 20 40 60 80 100
planners   = ['lns2','eecbs']
problems   = [
'example_problems/warehouse.domain/sortation_large_2000.json',
'example_problems/warehouse.domain/warehouse_large_5000.json'
]
lookaheads = [10]                                # <── new dimension

for seed in seeds:
    for look in lookaheads:
        for problem in problems:
            for n in agents:
                for planner in planners:
                    print(f"{problem}\t{n}\t{planner}\t{seed}\t{look}")
