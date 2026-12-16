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

        // 3. 閉路上の各頂点を根として、逆辺 DFS で木の部分を一括計算
        for (long u : cyc) state[u] = 2;

        vector<long> stk;
        auto dfs = [&](auto& self, long u, long p) -> void {
            state[u] = 2;
            stk.push_back(u);
            long d = (long)stk.size() - 1; // 閉路の入り口までの距離

            if (K <= d) {
                goal[u] = stk[d - K];
            } else {
                // (p + (K - d)) のオーバーフローを防ぐため先に % L を取る
                goal[u] = cyc[(p + (K - d) % L) % L];
            }

            for (long nxt : rev[u]) {
                if (state[nxt] != 2) self(self, nxt, p);
            }
            stk.pop_back();
        };

        for (long p = 0; p < L; p++) {
            dfs(dfs, cyc[p], p);
        }
    }

    return goal;
}
