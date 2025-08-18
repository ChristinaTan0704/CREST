#pragma once

#include<string>
#include<vector>
#include<cstdio>
#include<queue>
#include<iostream>
#include<set>
#include<stack>
#include<chrono>

#include <vector>
#include <unordered_map>
#include <algorithm>


class Matcher {
public:
    Matcher(const vector<vector<int>>& dis) {
		nx = dis.size(); // number of agents
		ny = dis[0].size(); // number of tasks
		w = vector<vector<int>>(nx, vector<int>(ny));
		for (int i = 0; i < nx; ++i) {
			//reverse to count minimum dis match(-inf for no link) with best match
			for (int j = 0; j < ny; ++j) {
				w[i][j] = (dis[i][j] == -1) ? -inf : -dis[i][j];
			}
		}
	}
    void BestMatch(vector<int>& result) {
			KMBestMatch(result);
		}
    void KMBestMatch(vector<int>& result);
private:
    bool KMDFS(int x);
    

    vector<vector<int>> w;
    vector<int> link, lx, ly, slack;
    vector<bool> vitx, vity;
    int nx, ny;
    const int nolink = 1;
    const int inf = 1e9;
};




bool Matcher::KMDFS(int x)
{
    vitx[x] = true;
    for (int y = 0; y < ny; y++)
    {
        if (vity[y])
            continue;
        int t = lx[x] + ly[y] - w[x][y];
        if (t == 0)
        {
            vity[y] = true;
            if (link[y] == -1 || KMDFS(link[y]))
            {
                link[y] = x;
                return true;
            }
        }
        else if (slack[y] > t)
            slack[y] = t;
    }
    return false;
}
// match with largest match point, using KM algorithm
void Matcher::KMBestMatch(vector<int> &result)
{
    // cout << "start match"<<endl;
    int i, j;
    link = vector<int>(ny, -1);
    lx = vector<int>(nx, 0);
    ly = vector<int>(ny, 0);
    for (i = 0; i < nx; i++) // get the best match task for each agent
        for (j = 0, lx[i] = -inf; j < ny; j++)
            if (w[i][j] > lx[i])
                lx[i] = w[i][j];

    for (int x = 0; x < nx; x++)
    {
        slack = vector<int>(ny, inf);
        while (1)
        {
            vitx = vector<bool>(nx, false);
            vity = vector<bool>(ny, false);
            if (KMDFS(x))
                break;
            int d = inf;
            for (i = 0; i < ny; i++)
                if (!vity[i] && d > slack[i])
                    d = slack[i];
            for (i = 0; i < nx; i++)
                if (vitx[i])
                    lx[i] -= d;
            for (i = 0; i < ny; i++)
                if (vity[i])
                    ly[i] += d;
                else
                    slack[i] -= d;
        }
    }
    result = vector<int>(nx, -1); // result for each agent
    for (i = 0; i < ny; i++)
        if (link[i] >= 0 && w[link[i]][i] > -inf)
            result[link[i]] = i;
    return;
}


