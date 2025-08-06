#pragma once
#include "common.h"



std::ostream& operator<<(std::ostream& os, const Path& path)
{
	for (const auto& state : path)
	{
		os << state.location << "\t"; // << "(" << state.is_single() << "),";
	}
	return os;
}


bool isSamePath(const Path& p1, const Path& p2)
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


int findLastIndex(const vector<std::tuple<pair<int,int>, int, int, int>> &vec)
{
    for (int i = vec.size() - 1; i >= 0; --i)
    {
        if (std::get<1>(vec[i]) >= 0)
        {
            return i;
        }
    }
    return -1; // Return -1 if no such index is found
}