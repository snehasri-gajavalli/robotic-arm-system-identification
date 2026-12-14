/* Fast closed-loop simulator of a planar 3R arm in a vertical plane.
 * theta = [I1 I2 I3 D1 D2 D3 Fc1 Fc2 Fc3]
 * Dynamics: M(q) qdd + h(q,qd) + G(q) + D qd + Fc (1 + sf exp(-(qd/vs)^2)) tanh(qd/eps) = tau
 * (sf = 0 gives the identified model; sf > 0 is the unmodelled Stribeck effect of the hidden true arm)
 * Torque law: tau = G(q) + Kp(0-q) + Kd(0-qd) + u(t)   (gravity comp + weak stabilising PD
 * + excitation torque u), zero-order hold at the step rate.
 * Integration: RK4 with constant torque over each step.
 */
#include <math.h>

typedef struct {
    double m[3], l[3], lc[3], I[3], D[3], Fc[3], eps, g, sf, vs;
} Par;

static void model(const Par *p, const double *q, const double *qd,
                  double M[3][3], double h[3], double G[3]) {
    double phi[3], om[3], c[3], s[3];
    phi[0] = q[0];  phi[1] = phi[0] + q[1];  phi[2] = phi[1] + q[2];
    om[0] = qd[0];  om[1] = om[0] + qd[1];   om[2] = om[1] + qd[2];
    for (int i = 0; i < 3; i++) { c[i] = cos(phi[i]); s[i] = sin(phi[i]); }
    for (int a = 0; a < 3; a++) { h[a] = 0; G[a] = 0; for (int b = 0; b < 3; b++) M[a][b] = 0; }
    for (int i = 0; i < 3; i++) {
        double J[2][3] = {{0, 0, 0}, {0, 0, 0}};
        for (int k = 0; k <= i; k++) {
            double jx = -p->lc[i] * s[i], jy = p->lc[i] * c[i];
            for (int j = k; j < i; j++) { jx -= p->l[j] * s[j]; jy += p->l[j] * c[j]; }
            J[0][k] = jx; J[1][k] = jy;
        }
        double ax = -p->lc[i] * c[i] * om[i] * om[i];
        double ay = -p->lc[i] * s[i] * om[i] * om[i];
        for (int j = 0; j < i; j++) {
            ax -= p->l[j] * c[j] * om[j] * om[j];
            ay -= p->l[j] * s[j] * om[j] * om[j];
        }
        for (int a = 0; a <= i; a++) {
            for (int b = 0; b <= i; b++)
                M[a][b] += p->m[i] * (J[0][a] * J[0][b] + J[1][a] * J[1][b]) + p->I[i];
            h[a] += p->m[i] * (J[0][a] * ax + J[1][a] * ay);
            G[a] += p->m[i] * p->g * J[1][a];
        }
    }
}

static void accel(const Par *p, const double *q, const double *qd,
                  const double *tau, double *qdd) {
    double M[3][3], h[3], G[3], r[3];
    model(p, q, qd, M, h, G);
    for (int a = 0; a < 3; a++)
        r[a] = tau[a] - h[a] - G[a] - p->D[a] * qd[a] - p->Fc[a] * (1.0 + p->sf * exp(-(qd[a] / p->vs) * (qd[a] / p->vs))) * tanh(qd[a] / p->eps);
    /* solve M x = r (3x3, Gaussian elimination, M is SPD) */
    double A[3][4];
    for (int a = 0; a < 3; a++) { for (int b = 0; b < 3; b++) A[a][b] = M[a][b]; A[a][3] = r[a]; }
    for (int k = 0; k < 3; k++) {
        for (int i = k + 1; i < 3; i++) {
            double f = A[i][k] / A[k][k];
            for (int j = k; j < 4; j++) A[i][j] -= f * A[k][j];
        }
    }
    for (int i = 2; i >= 0; i--) {
        double sum = A[i][3];
        for (int j = i + 1; j < 3; j++) sum -= A[i][j] * qdd[j];
        qdd[i] = sum / A[i][i];
    }
}

/* theta[9], geom[9]=(m[3],l[3],lc[3]), kp[3], kd[3], u[n*3] excitation torque,
 * out_q/out_qd/out_tau/out_qdd [n*3]: state, applied torque and acceleration at each step start. */
void simulate(const double *theta, const double *geom, const double *kp, const double *kd,
              double tau_max, double eps, double g, double dt, int n, double sf, double vs,
              const double *u,
              double *out_q, double *out_qd, double *out_tau, double *out_qdd) {
    Par p;
    for (int i = 0; i < 3; i++) {
        p.m[i] = geom[i]; p.l[i] = geom[3 + i]; p.lc[i] = geom[6 + i];
        p.I[i] = theta[i]; p.D[i] = theta[3 + i]; p.Fc[i] = theta[6 + i];
    }
    p.eps = eps; p.g = g; p.sf = sf; p.vs = vs;
    double q[3], qd[3];
    for (int i = 0; i < 3; i++) { q[i] = 0; qd[i] = 0; }
    for (int k = 0; k < n; k++) {
        double M[3][3], h[3], G[3], tau[3], qdd[3];
        model(&p, q, qd, M, h, G);
        for (int i = 0; i < 3; i++) {
            double v = -kp[i] * q[i] - kd[i] * qd[i] + G[i] + u[3 * k + i];
            if (v > tau_max) v = tau_max;
            if (v < -tau_max) v = -tau_max;
            tau[i] = v;
        }
        accel(&p, q, qd, tau, qdd);
        for (int i = 0; i < 3; i++) {
            out_q[3 * k + i] = q[i]; out_qd[3 * k + i] = qd[i];
            out_tau[3 * k + i] = tau[i]; out_qdd[3 * k + i] = qdd[i];
        }
        /* RK4 over one step with constant torque */
        double k1q[3], k1v[3], k2q[3], k2v[3], k3q[3], k3v[3], k4q[3], k4v[3];
        double qt[3], vt[3];
        for (int i = 0; i < 3; i++) { k1q[i] = qd[i]; k1v[i] = qdd[i]; }
        for (int i = 0; i < 3; i++) { qt[i] = q[i] + 0.5 * dt * k1q[i]; vt[i] = qd[i] + 0.5 * dt * k1v[i]; }
        accel(&p, qt, vt, tau, k2v);
        for (int i = 0; i < 3; i++) k2q[i] = vt[i];
        for (int i = 0; i < 3; i++) { qt[i] = q[i] + 0.5 * dt * k2q[i]; vt[i] = qd[i] + 0.5 * dt * k2v[i]; }
        accel(&p, qt, vt, tau, k3v);
        for (int i = 0; i < 3; i++) k3q[i] = vt[i];
        for (int i = 0; i < 3; i++) { qt[i] = q[i] + dt * k3q[i]; vt[i] = qd[i] + dt * k3v[i]; }
        accel(&p, qt, vt, tau, k4v);
        for (int i = 0; i < 3; i++) k4q[i] = vt[i];
        for (int i = 0; i < 3; i++) {
            q[i]  += dt / 6.0 * (k1q[i] + 2 * k2q[i] + 2 * k3q[i] + k4q[i]);
            qd[i] += dt / 6.0 * (k1v[i] + 2 * k2v[i] + 2 * k3v[i] + k4v[i]);
        }
    }
}
