// Two-layer maze router with rip-up (negotiated congestion) for boards with through-hole pads.
// Tracks run on horizontal and vertical lines, which pass through all pad centres, so every track
// leaves a pad through the middle of a side.
// Input (stdin):  W C VR            track width, clearance, via radius
//                 X0 Y0 X1 Y1 STEP  area for track centres, grid step
//                 K  then K circles without copper: x y r (for track centres)
//                 N  then N pads: net x y half square(0/1)      net -1: pad without net
// Output: "S net layer x0 y0 x1 y1", "V net x y", last line "OK" or "FAIL n"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <array>
#include <functional>
#include <map>
#include <queue>
#include <set>
#include <vector>
using namespace std;

struct Pad { int net; double x, y, h; int sq; };
double W, C, VR, X0, Y0, X1, Y1, STEP;
vector<double> xs, ys;
int nx, ny, N;
vector<Pad> pads;
inline int id(int l, int j, int i) { return (l * ny + j) * nx + i; }

double padDist(const Pad &p, double x, double y) {
    double dx = fabs(x - p.x), dy = fabs(y - p.y);
    if (p.sq) { dx = max(0.0, dx - p.h); dy = max(0.0, dy - p.h); return hypot(dx, dy); }
    return max(0.0, hypot(dx, dy) - p.h);
}

vector<double> lines(double a, double b, vector<double> must) {
    sort(must.begin(), must.end());
    vector<double> out;
    for (double v : must) if (out.empty() || v - out.back() > 1e-4) out.push_back(v);
    vector<double> all = out;
    for (double v = a; v <= b + 1e-9; v += STEP) {
        bool near = false;
        for (double m : out) if (fabs(m - v) < 0.06) near = true;
        if (!near) all.push_back(v);
    }
    sort(all.begin(), all.end());
    return all;
}

int main(int argc, char **argv) {
    double grow = argc > 1 ? atof(argv[1]) : 1.3, viaCost = argc > 2 ? atof(argv[2]) : 6, side = argc > 3 ? atof(argv[3]) : 1.6;
    int rounds = argc > 4 ? atoi(argv[4]) : 150;
    if (scanf("%lf%lf%lf%lf%lf%lf%lf%lf", &W, &C, &VR, &X0, &Y0, &X1, &Y1, &STEP) != 8) return 1;
    int k; scanf("%d", &k);
    vector<array<double, 3>> holes(k);
    for (auto &h : holes) scanf("%lf%lf%lf", &h[0], &h[1], &h[2]);
    scanf("%d", &k);
    pads.resize(k);
    int nets = 0;
    vector<double> mx, my;
    for (auto &p : pads) {
        scanf("%d%lf%lf%lf%d", &p.net, &p.x, &p.y, &p.h, &p.sq);
        nets = max(nets, p.net + 1);
        mx.push_back(p.x); my.push_back(p.y);
    }
    for (auto &p : pads) for (auto &q : pads) {        // a line in the middle between neighbouring pads
        if (fabs(p.y - q.y) < 1e-3 && q.x > p.x + 0.1 && q.x - p.x < 3) mx.push_back((p.x + q.x) / 2);
        if (fabs(p.x - q.x) < 1e-3 && q.y > p.y + 0.1 && q.y - p.y < 3) my.push_back((p.y + q.y) / 2);
    }
    xs = lines(X0, X1, mx); ys = lines(Y0, Y1, my);
    nx = xs.size(); ny = ys.size(); N = 2 * nx * ny;

    // fixed obstacles: owner[n] = -1 free, -2 blocked for all, otherwise only that net
    vector<int> trackOwner(nx * ny, -1), viaOwner(nx * ny, -1);
    vector<int> padAt(nx * ny, -1);
    auto claim = [](int &o, int net) { if (o == -1) o = net >= 0 ? net : -2; else if (o != net) o = -2; };
    for (int j = 0; j < ny; j++) for (int i = 0; i < nx; i++) {
        int n = j * nx + i;
        for (auto &h : holes) {
            double d = hypot(xs[i] - h[0], ys[j] - h[1]);
            if (d < h[2]) trackOwner[n] = -2;
            if (d < h[2] + VR) viaOwner[n] = -2;
        }
        for (int q = 0; q < (int)pads.size(); q++) {
            const Pad &p = pads[q];
            if (fabs(p.x - xs[i]) > 4 || fabs(p.y - ys[j]) > 4) continue;
            double d = padDist(p, xs[i], ys[j]);
            if (d < W / 2 + C) claim(trackOwner[n], p.net);
            if (d < VR + C) viaOwner[n] = -2;                     // never a via in or at a pad
            bool cx = fabs(p.x - xs[i]) < 1e-4, cy = fabs(p.y - ys[j]) < 1e-4;
            if (cx && cy) padAt[n] = q;
            else if (d < W / 2 && !cx && !cy) trackOwner[n] = -2;  // inside a pad only along its middle
        }
    }

    vector<float> hist(N, 0);
    vector<short> occT(N, 0), occV(N, 0);
    vector<vector<int>> paths(nets);          // node lists, separated by -1
    auto mark = [&](int net, int sign) {
        // each net counts once per node
        set<int> tn; vector<pair<int, bool>> nodes;
        auto &p = paths[net];
        for (size_t a = 0; a < p.size(); a++) {
            if (p[a] < 0) continue;
            bool via = (a + 1 < p.size() && p[a + 1] >= 0 && p[a] / (nx * ny) != p[a + 1] / (nx * ny));
            nodes.push_back({p[a], via && padAt[p[a] % (nx * ny)] < 0});
        }
        static vector<int> stT, stV; static int stamp = 0;
        if (stT.empty()) { stT.assign(N, 0); stV.assign(N, 0); }
        stamp++;
        auto disc = [&](int l, int j, int i, double r, vector<int> &st, vector<short> &occ) {
            for (int jj = j; jj >= 0 && ys[j] - ys[jj] < r; jj--)
                for (int s = -1; s <= 1; s += 2)
                    for (int ii = i; ii >= 0 && ii < nx && fabs(xs[ii] - xs[i]) < r; ii += s)
                        if (hypot(xs[ii] - xs[i], ys[jj] - ys[j]) < r) { int n = id(l, jj, ii); if (st[n] != stamp) { st[n] = stamp; occ[n] += sign; } }
            for (int jj = j; jj < ny && ys[jj] - ys[j] < r; jj++)
                for (int s = -1; s <= 1; s += 2)
                    for (int ii = i; ii >= 0 && ii < nx && fabs(xs[ii] - xs[i]) < r; ii += s)
                        if (hypot(xs[ii] - xs[i], ys[jj] - ys[j]) < r) { int n = id(l, jj, ii); if (st[n] != stamp) { st[n] = stamp; occ[n] += sign; } }
        };
        for (auto &q : nodes) {
            int n = q.first, l = n / (nx * ny), j = n / nx % ny, i = n % nx;
            disc(l, j, i, W + C, stT, occT);
            disc(l, j, i, W / 2 + C + VR, stV, occV);
            if (q.second) for (int m = 0; m < 2; m++) {
                disc(m, j, i, VR + C + W / 2, stT, occT);
                disc(m, j, i, 2 * VR + C, stV, occV);
            }
        }
    };

    vector<vector<int>> netPads(nets);
    for (int q = 0; q < (int)pads.size(); q++) if (pads[q].net >= 0) netPads[pads[q].net].push_back(q);
    auto nodeOf = [&](const Pad &p) {
        int i = lower_bound(xs.begin(), xs.end(), p.x - 1e-4) - xs.begin();
        int j = lower_bound(ys.begin(), ys.end(), p.y - 1e-4) - ys.begin();
        return j * nx + i;
    };

    vector<double> dist(N); vector<int> prev(N);
    double pres = 0.5;
    int bad = 1;
    for (int round = 0; round < rounds && bad; round++) {
        bad = 0;
        for (int net = 0; net < nets; net++) {
            if (netPads[net].size() < 2) continue;
            mark(net, -1);
            paths[net].clear();
            set<int> tree;
            set<int> todo;
            int first = nodeOf(pads[netPads[net][0]]);
            tree.insert(first); tree.insert(first + nx * ny);
            for (size_t a = 1; a < netPads[net].size(); a++) todo.insert(nodeOf(pads[netPads[net][a]]));
            while (!todo.empty()) {
                fill(dist.begin(), dist.end(), 1e18);
                priority_queue<pair<double, int>, vector<pair<double, int>>, greater<pair<double, int>>> pq;
                for (int n : tree) { dist[n] = 0; prev[n] = -1; pq.push({0, n}); }
                int goal = -1;
                while (!pq.empty()) {
                    auto [d, n] = pq.top(); pq.pop();
                    if (d > dist[n]) continue;
                    int c = n % (nx * ny), l = n / (nx * ny), j = c / nx, i = c % nx;
                    if (todo.count(c)) { goal = n; break; }
                    auto step = [&](int m, double len, bool via) {
                        int mc = m % (nx * ny);
                        int o = trackOwner[mc];
                        if (o != -1 && o != net) return;
                        double cost = len * (1 + hist[m]) * (1 + pres * occT[m]);
                        if (via) {
                            if (padAt[mc] < 0) {
                                if (viaOwner[mc] != -1) return;
                                int b = occV[mc] + occV[mc + nx * ny];
                                cost = viaCost * (1 + hist[m]) * (1 + pres * b);
                            } else cost = 0.01;
                        }
                        if (d + cost < dist[m]) { dist[m] = d + cost; prev[m] = n; pq.push({d + cost, m}); }
                    };
                    double hx = l == 0 ? 1.0 : side, vy = l == 0 ? side : 1.0;    // F.Cu across, B.Cu up and down
                    // a small price for every bend keeps the tracks straight
                    int pr = prev[n]; int dir = pr < 0 || pr / (nx * ny) != l ? 0 : (pr / nx == n / nx ? 1 : 2);
                    double bh = dir == 2 ? 0.3 : 0, bv = dir == 1 ? 0.3 : 0;
                    if (i > 0) step(n - 1, (xs[i] - xs[i - 1]) * hx + bh, false);
                    if (i + 1 < nx) step(n + 1, (xs[i + 1] - xs[i]) * hx + bh, false);
                    if (j > 0) step(n - nx, (ys[j] - ys[j - 1]) * vy + bv, false);
                    if (j + 1 < ny) step(n + nx, (ys[j + 1] - ys[j]) * vy + bv, false);
                    step(l ? n - nx * ny : n + nx * ny, 0, true);
                }
                if (goal < 0) { printf("FAIL no way for net %d\n", net); return 2; }
                todo.erase(goal % (nx * ny));
                int g = goal % (nx * ny);
                for (int n = goal; n >= 0; n = prev[n]) { paths[net].push_back(n); tree.insert(n); }
                paths[net].push_back(-1);
                tree.insert(g); tree.insert(g + nx * ny);
            }
            mark(net, +1);
        }
        // conflicts: a node of a net that lies in the clearance area of another one
        for (int net = 0; net < nets; net++) {
            auto &p = paths[net];
            for (size_t a = 0; a < p.size(); a++) {
                if (p[a] < 0) continue;
                bool hit = occT[p[a]] > 1;
                if (a + 1 < p.size() && p[a + 1] >= 0 && p[a] / (nx * ny) != p[a + 1] / (nx * ny) && padAt[p[a] % (nx * ny)] < 0)
                    hit = hit || occV[p[a]] > 1 || occV[p[a + 1]] > 1;
                if (hit && round % 20 == 19) fprintf(stderr, "  net %d layer %d at %.2f %.2f\n", net, p[a] / (nx * ny), xs[p[a] % nx], ys[p[a] / nx % ny]);
                if (hit) { bad++; hist[p[a]] += 0.4f; }
            }
        }
        fprintf(stderr, "round %d conflicts %d\n", round, bad);
        pres = min(pres * grow, 200.0);
    }

    for (int net = 0; net < nets; net++) {
        auto &p = paths[net];
        size_t a = 0;
        while (a + 1 < p.size()) {
            if (p[a] < 0 || p[a + 1] < 0) { a++; continue; }
            int n = p[a], m = p[a + 1], P = nx * ny;
            if (n / P != m / P) {
                if (padAt[n % P] < 0) printf("V %d %.5f %.5f\n", net, xs[n % nx], ys[n / nx % ny]);
                a++; continue;
            }
            size_t b = a + 1; int d = m - n; bool hor = abs(d) == 1;
            while (b + 1 < p.size() && p[b + 1] >= 0 && p[b + 1] / P == n / P && padAt[p[b] % P] < 0 &&
                   (hor ? abs(p[b + 1] - p[b]) == 1 : abs(p[b + 1] - p[b]) == nx)) b++;
            int e = p[b];
            printf("S %d %d %.5f %.5f %.5f %.5f\n", net, n / P, xs[n % nx], ys[n / nx % ny], xs[e % nx], ys[e / nx % ny]);
            a = b;
        }
    }
    printf(bad ? "FAIL %d\n" : "OK\n", bad);
    return bad ? 3 : 0;
}
