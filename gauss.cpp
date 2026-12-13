#include "gauss.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>
using namespace std;

vector<double> gauss(vector<vector<double>> a, vector<double> b) {
    int n = static_cast<int>(b.size());
    if (a.size() != b.size()) throw runtime_error("Invalid matrix size");
    // Scale each equation before partial pivoting: MNA mixes different units.
    for (int i = 0; i < n; ++i) {
        if (a[i].size() != b.size()) throw runtime_error("Invalid matrix row");
        double scale = 0;
        for (double v : a[i]) {
            if (!isfinite(v)) throw runtime_error("Non-finite matrix");
            scale = max(scale, abs(v));
        }
        if (scale == 0 || !isfinite(b[i])) throw runtime_error("Singular or invalid matrix");
        for (double& v : a[i]) v /= scale;
        b[i] /= scale;
    }
    for (int i = 0; i < n; ++i) {
        int p = i;
        for (int j = i + 1; j < n; ++j)
            if (abs(a[j][i]) > abs(a[p][i])) p = j;
        if (abs(a[p][i]) < 1e-14) throw runtime_error("Singular or ill-conditioned matrix");
        swap(a[i], a[p]);
        swap(b[i], b[p]);
        for (int j = i + 1; j < n; ++j) {
            double k = a[j][i] / a[i][i];
            a[j][i] = 0;
            for (int m = i + 1; m < n; ++m) a[j][m] -= k * a[i][m];
            b[j] -= k * b[i];
        }
    }
    vector<double> x(n, 0);
    for (int i = n - 1; i >= 0; --i) {
        double s = b[i];
        for (int j = i + 1; j < n; ++j) s -= a[i][j] * x[j];
        x[i] = s / a[i][i];
        if (!isfinite(x[i])) throw runtime_error("Non-finite solution");
    }
    return x;
}
