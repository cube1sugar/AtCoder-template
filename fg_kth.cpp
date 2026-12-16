// Functional Graph（写像 f: {0..n-1} -> {0..n-1}）において、
// 全頂点 i からちょうど K ステップ移動した先の頂点配列 f^K を O(N) で返す
vector<long> fg_kth(const vector<long>& to, long K) {
    long n = to.size();
    vector<vector<long>> rev(n);
    for (long i = 0; i < n; i++) {
        rev[to[i]].push_back(i);
    }

    vector<long> goal(n, -1);
    vector<int> state(n, 0); // 0:未訪問, 1:閉路探索で通過中, 2:計算完了
    vector<long> pos(n, -1);  // path 上の出現位置

    for (long i = 0; i < n; i++) {
        if (state[i] != 0) continue;

        // 1 & 2. 閉路にぶつかるまで進み、初めて2回踏んだ位置から末尾までを閉路として切り出す
        vector<long> path;
        long cur = i;
        while (state[cur] == 0) {
            state[cur] = 1;
            pos[cur] = path.size();
            path.push_back(cur);
            cur = to[cur];
        }

        vector<long> cyc(path.begin() + pos[cur], path.end());
        for (long u : path) pos[u] = -1;
        long L = cyc.size();

        // 3. 閉路上の各頂点を根として、非再帰 DFS で木の部分を一括計算
        for (long u : cyc) state[u] = 2;

        vector<long> stk;
        vector<pair<long, long>> dfs_stk;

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
