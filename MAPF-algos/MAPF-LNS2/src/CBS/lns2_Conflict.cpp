#include "lns2_Conflict.h"
#include "lns2_RectangleReasoning.h"
#include "lns2_MDD.h"


std::ostream& operator<<(std::ostream& os, const LNS2_PREFIX_Constraint& constraint)
{
	os << "<" << std::get<0>(constraint) << "," << std::get<1>(constraint) << "," <<
		std::get<2>(constraint) << "," << std::get<3>(constraint) << ",";
	switch (get<4>(constraint))
	{
		case LNS2_PREFIX_constraint_type::VERTEX:
			os << "V";
			break;
		case LNS2_PREFIX_constraint_type::POSITIVE_VERTEX:
			os << "V+";
			break;
		case LNS2_PREFIX_constraint_type::EDGE:
			os << "E";
			break;
		case LNS2_PREFIX_constraint_type::POSITIVE_EDGE:
			os <<"E+";
			break;
		case LNS2_PREFIX_constraint_type::BARRIER:
			os << "B";
			break;
		case LNS2_PREFIX_constraint_type::RANGE:
			os << "R";
			break;
		case LNS2_PREFIX_constraint_type::GLENGTH:
			os << "G";
			break;
		case LNS2_PREFIX_constraint_type::LEQLENGTH:
			os << "L";
			break;
	}
	os << ">";
	return os;
}


std::ostream& operator<<(std::ostream& os, const LNS2_PREFIX_Conflict& conflict)
{
	switch (conflict.priority)
	{
		case LNS2_PREFIX_conflict_priority::CARDINAL:
			os << "cardinal ";
			break;
		case LNS2_PREFIX_conflict_priority::PSEUDO_CARDINAL:
			os << "pseudo-cardinal ";
			break;
		case LNS2_PREFIX_conflict_priority::SEMI:
			os << "semi-cardinal ";
			break;
		case LNS2_PREFIX_conflict_priority::NON:
			os << "non-cardinal ";
			break;
        case LNS2_PREFIX_conflict_priority::PRIORITY_COUNT:
            break;
    }
	switch (conflict.type)
	{
		case LNS2_PREFIX_conflict_type::STANDARD:
			os << "standard";
			break;
		case LNS2_PREFIX_conflict_type::RECTANGLE:
			os << "rectangle";
			break;
		case LNS2_PREFIX_conflict_type::CORRIDOR:
			os << "corrdior";
			break;
		case LNS2_PREFIX_conflict_type::TARGET:
			os << "target";
			break;
		case LNS2_PREFIX_conflict_type::MUTEX:
			os << "mutex";
			break;
	    case LNS2_PREFIX_conflict_type::TYPE_COUNT:
            break;
    }
	os << " conflict:  " << conflict.a1 << " with ";
	for (auto con : conflict.constraint1)
		os << con << ",";		
	os << " and " << conflict.a2 << " with ";
	for (auto con : conflict.constraint2)
		os << con << ",";		
	return os;
}

bool operator < (const LNS2_PREFIX_Conflict& conflict1, const LNS2_PREFIX_Conflict& conflict2) // return true if conflict2 has higher priority
{
	if (conflict1.priority == conflict2.priority)
	{
		if (conflict1.type == conflict2.type)
		{
			if (conflict1.secondary_priority == conflict2.secondary_priority)
			{
				return rand() % 2;
			}
			return conflict1.secondary_priority > conflict2.secondary_priority;
		}
		return conflict1.type > conflict2.type;
	}
	return conflict1.priority > conflict2.priority;
}

