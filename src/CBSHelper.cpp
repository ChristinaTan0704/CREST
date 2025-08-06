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
//	return l.tp < r.tp || (l.tp == r.tp && l.g + l.h > r.g + r.h) || (l.tp == r.tp && l.g + l.h == r.g + r.h && l.g < r.g);
}
//bool operator<(const AInfo& l, const AInfo& r) {
//	return l.g + l.h > r.g + r.h || (l.g + l.h == r.g + r.h && l.tp < r.tp) || (l.g + l.h == r.g + r.h && l.tp == r.tp && l.g < r.g);
//}
int calH(const pair<int,int>& l, const pair<int,int>& r) {
	return abs(l.first - r.first) + abs(l.second - r.second);
}