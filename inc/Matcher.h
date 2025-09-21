#pragma once

#include <string>
#include <vector>
#include <iostream>
#include <algorithm>
#include <limits>

using namespace std;

class Matcher {
public:
    // dis[i][j] = cost, or -1 if no edge
    Matcher(const vector<vector<int>>& dis) {
        nx = dis.size();              // number of agents
        ny = dis[0].size();           // number of tasks
        cost.assign(nx, vector<int>(ny, BIG));

        for (int i = 0; i < nx; ++i) {
            for (int j = 0; j < ny; ++j) {
                if (dis[i][j] != -1) {
                    // we want to minimize dis[i][j]
                    cost[i][j] = dis[i][j];
                }
            }
        }
    }

    // result[i] = matched task index or -1
    void BestMatch(vector<int>& result) {
        Hungarian(result);
    }
    void Hungarian(vector<int>& result);

private:

    vector<vector<int>> cost; // rectangular cost matrix
    int nx, ny;
    const int BIG = 1000000000; // large penalty for forbidden edges
};

// Hungarian algorithm (rectangular, min-cost assignment)
// Complexity: O(n*m + min(n,m)^2 * max(n,m))
void Matcher::Hungarian(vector<int>& result)
{
    int n = nx;
    int m = ny;

    // Hungarian requires n <= m, if not swap roles
    bool transposed = false;
    if (n > m) {
        transposed = true;
        vector<vector<int>> costT(m, vector<int>(n, BIG));
        for (int i = 0; i < n; i++)
            for (int j = 0; j < m; j++)
                costT[j][i] = cost[i][j];
        swap(n, m);
        cost.swap(costT);
    }

    vector<int> u(n+1), v(m+1), p(m+1), way(m+1);
    for (int i = 1; i <= n; i++) {
        p[0] = i;
        int j0 = 0;
        vector<int> minv(m+1, BIG);
        vector<char> used(m+1, false);
        do {
            used[j0] = true;
            int i0 = p[j0], j1 = 0;
            int delta = BIG;
            for (int j = 1; j <= m; j++) if (!used[j]) {
                int cur = cost[i0-1][j-1] - u[i0] - v[j];
                if (cur < minv[j]) {
                    minv[j] = cur;
                    way[j] = j0;
                }
                if (minv[j] < delta) {
                    delta = minv[j];
                    j1 = j;
                }
            }
            for (int j = 0; j <= m; j++) {
                if (used[j]) {
                    u[p[j]] += delta;
                    v[j] -= delta;
                } else {
                    minv[j] -= delta;
                }
            }
            j0 = j1;
        } while (p[j0] != 0);
        do {
            int j1 = way[j0];
            p[j0] = p[j1];
            j0 = j1;
        } while (j0);
    }

    vector<int> assign(n, -1);
    for (int j = 1; j <= m; j++) {
        if (p[j] > 0 && p[j] <= n) {
            assign[p[j]-1] = j-1;
        }
    }

    // Convert assignment back to original orientation
    result.assign(nx, -1);
    if (!transposed) {
        for (int i = 0; i < n; i++) {
            if (assign[i] >= 0 && assign[i] < ny && cost[i][assign[i]] < BIG/2) {
                result[i] = assign[i];
            }
        }
    } else {
        for (int j = 0; j < n; j++) {
            int i = assign[j];
            if (i >= 0 && i < nx && cost[j][i] < BIG/2) {
                result[i] = j;
            }
        }
    }
}
