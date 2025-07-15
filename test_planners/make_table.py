#!/usr/bin/env python3

from itertools import product
seeds = [0,106,1197,1259,1431,3704,2082,2795,2263,2915]

lookaheads = [3,6,10,12,24]
planners = ["lacam3", "eecbs", "lns2"]
agents = [20,40,60, 80, 100]
sortation = {
    "seeds"      : [3704, 106, 1259, 2082, 2795],
    "agents"     : [20, 40, 60, 80, 100],
    "planners"   : ["lacam3", "lns2", "eecbs"],
    "problems"   : [
        "example_problems/warehouse.domain/sortation_large_2000.json",
        "example_problems/warehouse.domain/warehouse_large_5000.json",
    ],
    "lookaheads" : [3,10],
}

game = {
    "seeds"      : [3704, 106, 1259, 2082, 2795],
    "agents"     : [20, 40, 60, 80, 100],
    "planners"   : ["lacam3", "lns2", "eecbs"],
    "problems"   : ["example_problems/game.domain/brc202d_500.json"],
    "lookaheads" : [3,10],
}

paris = {
    "seeds"      : [3704, 106, 1259, 2082, 2795],
    "agents"     : [20, 40, 60, 80, 100],
    "planners"   : ["lacam3", "lns2", "eecbs"],
    "problems"   : ["example_problems/city.domain/paris_1_256_250.json"],
    "lookaheads" : [3,10],
}

random_inst = {
    "seeds"      : [3704, 106, 1259, 2082, 2795],
    "agents"     : [20, 40, 60, 80, 100],
    "planners"   : ["lacam3", "lns2", "eecbs"],
    "problems"   : ["example_problems/random.domain/random_32_32_20_100.json"],
    "lookaheads" : [3,10],
}
sortation_scale = {
    "seeds"      : [3704, 106, 1259, 2082, 2795],
    "agents"     : [50, 100, 250, 500, 750, 1000],
    "planners"   : ["lacam3", "lns2", "eecbs"],
    "problems"   : [
        "example_problems/warehouse.domain/sortation_large_2000.json",
        "example_problems/warehouse.domain/warehouse_large_5000.json",
    ],
    "lookaheads" : [10],
}

game_scale = {
    "seeds"      : [3704, 106, 1259, 2082, 2795],
    "agents"     : [50,100,200,300, 400],
    "planners"   : ["lacam3",  "lns2", "eecbs"],
    "problems"   : ["example_problems/game.domain/brc202d_500.json"],
    "lookaheads" : [10],
}

paris_scale = {
    "seeds"      : [3704, 106, 1259, 2082, 2795],
    "agents"     : [50,100,150,200,250],
    "planners"   : ["lacam3", "lns2", "eecbs"],
    "problems"   : ["example_problems/city.domain/paris_1_256_250.json"],
    "lookaheads" : [10],
}


instances = [sortation_scale, game_scale, paris_scale]

for i in instances:
    for seed in seeds:
        for look in i['lookaheads']:
            for problem in i['problems']:
                for n in i['agents']:
                    for planner in ["lacam3"]:
                        print(f"{problem}\t{n}\t{planner}\t{seed}\t{look}")
