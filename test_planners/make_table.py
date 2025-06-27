
seeds      = [3704,106,1259,2082,2795]
agents     = range(20, 101, 20)                     # 20 40 60 80 100
planners   = ['eecbs']
problems   = [
    'example_problems/city.domain/paris_1_256_250.json',
    'example_problems/game.domain/brc202d_500.json',
    'example_problems/random.domain/random_32_32_20_100.json'
]
lookaheads = [3, 10]                                # <── new dimension

for seed in seeds:
    for look in lookaheads:
        for problem in problems:
            for n in agents:
                for planner in planners:
                    print(f"{problem}\t{n}\t{planner}\t{seed}\t{look}")
