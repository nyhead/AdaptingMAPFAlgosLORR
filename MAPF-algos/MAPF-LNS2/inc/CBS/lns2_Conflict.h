#pragma once
#include "lns2_common.h"


enum class LNS2_PREFIX_conflict_type { MUTEX, TARGET, CORRIDOR, RECTANGLE, STANDARD, TYPE_COUNT };

enum class LNS2_PREFIX_conflict_priority { CARDINAL, PSEUDO_CARDINAL, SEMI, NON, UNKNOWN, PRIORITY_COUNT };
// Pseudo-cardinal conflicts are semi-/non-caridnal conflicts between dependent agents. 
// We prioritize them over normal semi-/non-caridnal conflicts 

enum class LNS2_PREFIX_constraint_type { LEQLENGTH, GLENGTH, RANGE, BARRIER, VERTEX, EDGE, 
											POSITIVE_VERTEX, POSITIVE_EDGE, CONSTRAINT_COUNT};

enum class LNS2_PREFIX_conflict_selection {RANDOM, EARLIEST, CONFLICTS, MCONSTRAINTS, FCONSTRAINTS, WIDTH, SINGLETONS};

typedef std::tuple<int, int, int, int, LNS2_PREFIX_constraint_type> LNS2_PREFIX_Constraint;
// <agent, loc, -1, t, VERTEX>
// <agent, loc, -1, t, POSITIVE_VERTEX>
// <agent, from, to, t, EDGE> 
// <agent, B1, B2, t, BARRIER>
// <agent, loc, t1, t2, CORRIDOR> 
// <agent, loc, -1, t, LEQLENGTH>: path of agent_id should be of length at most t, and any other agent cannot be at loc at or after timestep t
// <agent, loc, -1, t, GLENGTH>: path of agent_id should be of length at least t + 1

std::ostream& operator<<(std::ostream& os, const LNS2_PREFIX_Constraint& constraint);


class LNS2_PREFIX_Conflict
{
public:
	int a1;
	int a2;
	list<LNS2_PREFIX_Constraint> constraint1;
	list<LNS2_PREFIX_Constraint> constraint2;
	LNS2_PREFIX_conflict_type type;
	LNS2_PREFIX_conflict_priority priority = LNS2_PREFIX_conflict_priority::UNKNOWN;
	double secondary_priority = 0; // used as the tie-breaking creteria for conflict selection
    int getConflictId() const { return int(type); }  // int(PRIORITY_COUNT) * int(type) + int(priority); }

	void vertexConflict(int a1, int a2, int v, int t)
	{
        constraint1.clear();
        constraint2.clear();
		this->a1 = a1;
		this->a2 = a2;
		this->constraint1.emplace_back(a1, v, -1, t, LNS2_PREFIX_constraint_type::VERTEX);
		this->constraint2.emplace_back(a2, v, -1, t, LNS2_PREFIX_constraint_type::VERTEX);
		type = LNS2_PREFIX_conflict_type::STANDARD;
	}
		
	void edgeConflict(int a1, int a2, int v1, int v2, int t)
	{
        constraint1.clear();
        constraint2.clear();
		this->a1 = a1;
		this->a2 = a2;
		this->constraint1.emplace_back(a1, v1, v2, t, LNS2_PREFIX_constraint_type::EDGE);
		this->constraint2.emplace_back(a2, v2, v1, t, LNS2_PREFIX_constraint_type::EDGE);
		type = LNS2_PREFIX_conflict_type::STANDARD;
	}

	void corridorConflict(int a1, int a2, int v1, int v2, int t1, int t2)
	{
        constraint1.clear();
        constraint2.clear();
		this->a1 = a1;
		this->a2 = a2;
		this->constraint1.emplace_back(a1, v1, 0, t1, LNS2_PREFIX_constraint_type::RANGE);
		this->constraint2.emplace_back(a2, v2, 0, t2, LNS2_PREFIX_constraint_type::RANGE);
		type = LNS2_PREFIX_conflict_type::CORRIDOR;
	}

	bool rectangleConflict(int a1, int a2, const std::pair<int, int>& Rs, const std::pair<int, int>& Rg,
	                         int Rg_t, const list<LNS2_PREFIX_Constraint>& constraint1, const list<LNS2_PREFIX_Constraint>& constraint2) // For RM
	{
		this->a1 = a1;
		this->a2 = a2;
		this->constraint1 = constraint1;
		this->constraint2 = constraint2;
		type = LNS2_PREFIX_conflict_type::RECTANGLE;
		return true;
	}


	void targetConflict(int a1, int a2, int v, int t)
	{
        constraint1.clear();
        constraint2.clear();
		this->a1 = a1;
		this->a2 = a2;
		this->constraint1.emplace_back(a1, v, -1, t, LNS2_PREFIX_constraint_type::LEQLENGTH);
		this->constraint2.emplace_back(a1, v, -1, t, LNS2_PREFIX_constraint_type::GLENGTH);
		type = LNS2_PREFIX_conflict_type::TARGET;
	}


	void mutexConflict(int a1, int a2)
	{
		constraint1.clear();
		constraint2.clear();
		this->a1 = a1;
		this->a2 = a2;
		type = LNS2_PREFIX_conflict_type::MUTEX;
		priority = LNS2_PREFIX_conflict_priority::CARDINAL;
		// TODO add constraints from mutex reasoning
	}


};

std::ostream& operator<<(std::ostream& os, const LNS2_PREFIX_Conflict& conflict);

bool operator < (const LNS2_PREFIX_Conflict& conflict1, const LNS2_PREFIX_Conflict& conflict2);
