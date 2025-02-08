#include "lns2_common.h"

std::ostream& operator<<(std::ostream& os, const LNS2_PREFIX_Path& path)
{
	for (const auto& state : path)
	{
		os << state.location << "\t"; // << "(" << state.is_single() << "),";
	}
	return os;
}


bool isSamePath(const LNS2_PREFIX_Path& p1, const LNS2_PREFIX_Path& p2)
{
	if (p1.size() != p2.size())
		return false;
	for (unsigned i = 0; i < p1.size(); i++)
	{
		if (p1[i].location != p2[i].location)
			return false;
	}
	return true;
}