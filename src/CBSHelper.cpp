#include "CBSHelper.h"
bool operator<(const AInfo& l, const AInfo& r) {
	if (l.tp < r.tp) {
		return true;
	}else if (l.tp == r.tp) {
		if (l.g + l.h > r.g + r.h) {
			return true;
		}else if (l.g + l.h == r.g + r.h) {
			if (l.g < r.g) { // prefer larger time 
				return true;
			}
			else if(l.g==r.g){
				if (l.h > r.h){ // prefer smaller h
					return true;
				}else{
					return rand() % 2 == 0; // Randomly choose between the two
				}
			}
		}
	}
	return false;
}
int calH(const pair<int,int>& l, const pair<int,int>& r) {
	return abs(l.first - r.first) + abs(l.second - r.second);
}