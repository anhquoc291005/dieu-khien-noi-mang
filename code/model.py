"""
Mo hinh dieu khien doi hinh (formation control) cua bai bao:
  Y. Xiao, L. Zhou, "Dynamic modelling and numerical simulation of formation
  control for intelligent multi-agent system with target geometric
  configuration", Applied Mathematics and Computation 444 (2023) 127826.

He tich phan kep (double-integrator), phuong trinh (3.4):
    dr_i/dt = v_i
    dv_i/dt = u_i = -grad_{r_i} P_i                                   (lực thế)
                    - sum_j a_ij (theta_i - theta_j) |v_i| / |r_i - r_j| * n_i   (đồng thuận hướng)
                    - k * sum_j a_ij (v_i - v_j)                        (đồng thuận vận tốc)

Ham the (muc 3):  P(d) = 1/(d/d*)^2 + log((d/d*)^2),  cuc tieu tai d = d*.
"""
import numpy as np
from scipy.integrate import solve_ivp


# ---------------------------------------------------------------- ham the
def potential(d, dstar):
    """P(d) = (d*/d)^2 + 2 ln(d/d*).  P(d*) = 1 la gia tri nho nhat."""
    s = d / dstar
    return 1.0 / s**2 + np.log(s**2)


def dpotential(d, dstar):
    """dP/dd = 2/d - 2 d*^2 / d^3  (am khi d<d*: day; duong khi d>d*: hut)."""
    return 2.0 / d - 2.0 * dstar**2 / d**3


def wrap(a):
    """Dua goc ve (-pi, pi] de hieu theta_i - theta_j khong nhay 2*pi."""
    return (a + np.pi) % (2 * np.pi) - np.pi


# ------------------------------------------------------------- he dong luc
class FormationSystem:
    def __init__(self, A, D, k=1.0, use_direction=True, eps=1e-9):
        """
        A : ma tran ke N x N (0/1, doi xung)          -- A_G trong bai bao
        D : ma tran khoang cach mong muon N x N        -- B_G trong bai bao
        k : he so dieu chinh cua ham dong thuan van toc
        """
        self.A = np.asarray(A, float)
        self.D = np.asarray(D, float)
        self.N = self.A.shape[0]
        self.k = k
        self.use_direction = use_direction
        self.eps = eps
        self.L = np.diag(self.A.sum(1)) - self.A    # ma tran Laplace (4.2)

    def split(self, X):
        N = self.N
        return X[:2 * N].reshape(N, 2), X[2 * N:].reshape(N, 2)

    def control(self, r, v):
        """Tra ve gia toc u_i (3.2) va tung thanh phan de phan tich."""
        with np.errstate(divide="ignore", invalid="ignore"):
            return self._control(r, v)

    def _control(self, r, v):
        A, D = self.A, self.D
        diff = r[:, None, :] - r[None, :, :]               # r_i - r_j
        dist = np.linalg.norm(diff, axis=2)
        np.fill_diagonal(dist, 1.0)
        Dsafe = np.where(A > 0, D, 1.0)

        # (1) gradient cua the nang:  sum_j a_ij P'(d_ij) (r_i - r_j)/d_ij
        coef = np.where(A > 0, dpotential(dist, Dsafe) / dist, 0.0)
        grad = (coef[:, :, None] * diff).sum(1)

        # (2) dong thuan huong: vector phap tuyen n_i vuong goc v_i
        speed = np.linalg.norm(v, axis=1)
        theta = np.arctan2(v[:, 1], v[:, 0])
        n = np.stack([-np.sin(theta), np.cos(theta)], 1)
        if self.use_direction:
            dth = wrap(theta[:, None] - theta[None, :])
            mag = np.where(A > 0, dth / dist, 0.0).sum(1) * speed
            mag = np.where(speed > self.eps, mag, 0.0)
            dir_term = mag[:, None] * n
        else:
            dir_term = np.zeros_like(v)

        # (3) dong thuan van toc: k * L v
        vel_term = self.k * (self.L @ v)

        u = -grad - dir_term - vel_term
        return u, grad, dir_term, vel_term

    def rhs(self, t, X):
        r, v = self.split(X)
        u, *_ = self.control(r, v)
        return np.concatenate([v.ravel(), u.ravel()])

    def simulate(self, r0, v0, T, n_out=2000, rtol=1e-8, atol=1e-10,
                 method="DOP853"):
        X0 = np.concatenate([np.ravel(r0), np.ravel(v0)]).astype(float)
        t_eval = np.linspace(0, T, n_out)
        sol = solve_ivp(self.rhs, (0, T), X0, t_eval=t_eval, method=method,
                        rtol=rtol, atol=atol)
        if not sol.success:
            raise RuntimeError(sol.message)
        N = self.N
        R = sol.y[:2 * N].T.reshape(-1, N, 2)
        V = sol.y[2 * N:].T.reshape(-1, N, 2)
        return sol.t, R, V

    # ------------------------------------------------------- dai luong do
    def edge_distances(self, R):
        """Khoang cach |r_i - r_j|(t) tren cac canh (i<j)."""
        I, J = np.nonzero(np.triu(self.A))
        d = np.linalg.norm(R[:, I, :] - R[:, J, :], axis=2)
        return list(zip(I, J)), d

    def energy(self, R, V):
        """Nang luong co hoc E = 1/2 sum_i sum_j a_ij P_ij + 1/2 sum_i |v_i|^2.
        Doc theo nghiem: dE/dt = -k v^T (L (x) I) v <= 0 (thanh phan huong vuong
        goc v nen khong sinh cong). Day la ham Lyapunov 'chuan' cua he."""
        I, J = np.nonzero(np.triu(self.A))
        d = np.linalg.norm(R[:, I, :] - R[:, J, :], axis=2)
        Ep = potential(d, self.D[I, J]).sum(1)
        Ek = 0.5 * (V**2).sum((1, 2))
        return Ep, Ek


# ---------------------------------------------------------- so sanh hinh
def shape_error(P, Q):
    """Sai so hinh dang sau khi bo tinh tien + quay (KHONG cho phep phan xa).
    = sqrt(mean |P_i - (R Q_i + t)|^2). Bang 0  <=>  dung doi hinh muc tieu
    (sai khac mot phep doi hinh 'thuc' - tinh tien va quay)."""
    P = P - P.mean(0)
    Q = Q - Q.mean(0)
    U, _, Vt = np.linalg.svd(Q.T @ P)
    S = np.eye(2)
    if np.linalg.det(U @ Vt) < 0:
        S[1, 1] = -1
    Rm = U @ S @ Vt
    return np.sqrt(((Q @ Rm - P) ** 2).sum(1).mean())


def shape_error_any(P, Q):
    """Nhu tren nhung CHO PHEP phan xa (lat guong) - dung de nhan biet
    truong hop 'lat cuc bo' cua do thi cung nhung khong cung toan cuc."""
    return min(shape_error(P, Q), shape_error(P, Q * np.array([1, -1])))
