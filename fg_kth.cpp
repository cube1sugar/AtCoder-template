// Functional Graph（各頂点の出次数が1の有向グラフ）において、
// 全頂点 i (0 <= i < n) からちょうど K ステップ移動した先の頂点配列を O(N) で返す
vector<long> fg_kth(const vector<long>& to, long K) {
    long n = to.size();
    vector<vector<long>> rev(n);
    for (long i = 0; i < n; i++) {
        rev[to[i]].push_back(i);
    }

    vector<long> goal(n, -1);
    vector<int> state(n, 0); // 0:未訪問, 1:閉路探索で通過中, 2:計算完了

    for (long i = 0; i < n; i++) {
        if (state[i] != 0) continue;

        // 1. 閉路にぶつかるまで進む
        long cur = i;
        while (state[cur] == 0) {
            state[cur] = 1;
            cur = to[cur];
        }

        // 2. 閉路を1周して配列 cyc に切り出す
        vector<long> cyc;
        long v = cur;
        do {
            cyc.push_back(v);
            v = to[v];
        } while (v != cur);
        long L = cyc.size();

        // 3. 閉路上の各頂点を根として、非再帰 DFS で木の部分を一括計算
        for (long u : cyc) state[u] = 2;

        vector<long> stk;
        vector<pair<long, long>> dfs_stk; // {現在の頂点 u, 次に調べる rev[u] の添字}

        for (long p = 0; p < L; p++) {
            long root = cyc[p];
            stk.push_back(root);
            dfs_stk.push_back({root, 0});

            while (!dfs_stk.empty()) {
                auto& [u, idx] = dfs_stk.back();
                if (idx == 0) {
                    long d = (long)stk.size() - 1;
                    if (K <= d) {
                        goal[u] = stk[d - K];
                    } else {
                        goal[u] = cyc[(p + (K - d) % L) % L];
                    }
                }

                if (idx < (long)rev[u].size()) {
                    long nxt = rev[u][idx++];
                    if (state[nxt] != 2) {
                        state[nxt] = 2;
                        stk.push_back(nxt);
                        dfs_stk.push_back({nxt, 0});
                    }
                } else {
                    dfs_stk.pop_back();
                    stk.pop_back();
                }
            }
        }
    }

    return goal;
}
