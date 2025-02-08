#pragma once
#include "lns2_ReservationTable.h"
#include "lns2_Instance.h"
#include "lns2_SingleAgentSolver.h"

// enum corridor_strategy { NC, C, DISJOINTC };

class LNS2_PREFIX_CorridorReasoning
{
public:
	// corridor_strategy strategy;
	double accumulated_runtime = 0;

	LNS2_PREFIX_CorridorReasoning(const vector<LNS2_PREFIX_SingleAgentSolver*>& search_engines,
		const vector<LNS2_PREFIX_ConstraintTable>& initial_constraints):
		search_engines(search_engines), initial_constraints(initial_constraints) {}
	
	shared_ptr<LNS2_PREFIX_Conflict> run(const shared_ptr<LNS2_PREFIX_Conflict>& conflict,
		const vector<LNS2_PREFIX_Path*>& paths, const LNS2_PREFIX_HLNode& node);

private:
	const vector<LNS2_PREFIX_SingleAgentSolver*>& search_engines;
	const vector<LNS2_PREFIX_ConstraintTable>& initial_constraints;

	shared_ptr<LNS2_PREFIX_Conflict> findCorridorConflict(const shared_ptr<LNS2_PREFIX_Conflict>& conflict,
		const vector<LNS2_PREFIX_Path*>& paths, const LNS2_PREFIX_HLNode& node);
	int findCorridor(const shared_ptr<LNS2_PREFIX_Conflict>& conflict,
		const vector<LNS2_PREFIX_Path*>& paths, int endpoints[], int endpoints_time[]); // return the length of the corridor 
	int getEnteringTime(const std::vector<LNS2_PREFIX_PathEntry>& path, const std::vector<LNS2_PREFIX_PathEntry>& path2, int t);
	int getExitingTime(const std::vector<LNS2_PREFIX_PathEntry>& path, int t);
	int getCorridorLength(const std::vector<LNS2_PREFIX_PathEntry>& path, int t_start, int loc_end, std::pair<int, int>& edge);


	// int getBypassLength(int start, int end, std::pair<int, int> blocked, const bool* my_map, int num_col, int map_size);
	// int getBypassLengthByAStar(int start, int end, std::pair<int, int> blocked,
	//	const LNS2_PREFIX_ConstraintTable& constraint_table, int upper_bound);
	// int getBypassLengthBySIPP(int start, int end, std::pair<int, int> blocked,
	//	 LNS2_PREFIX_ReservationTable& reservation_table, int upper_bound);

	bool blocked(const LNS2_PREFIX_Path& path, const LNS2_PREFIX_Constraint& constraint);

};


