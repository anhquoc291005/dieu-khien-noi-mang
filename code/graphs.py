"""
Do thi ke (adjacency graph) cho cac thi nghiem trong muc 5 va cac cong cu
kiem tra tinh cung (rigidity) o muc 2: Laman, 3-lien thong, cung du thua,
cung toan cuc.
"""
import itertools
import numpy as np
import networkx as nx


# ------------------------------------------------------ doi hinh muc tieu
def regular_polygon(N, R, first_angle=np.pi / 2, clockwise=False):
    """Dinh cua da giac deu; dinh 1 o tren cung."""
    s = -1 if clockwise else 1
    ang = first_angle + s * 2 * np.pi * np.arange(N) / N
    return np.stack([R * np.cos(ang), R * np.sin(ang)], 1)


# Ngu giac deu canh 5 (Fig. 5.1a). Thu tu dinh nguoc chieu kim dong ho:
# 1 (tren) - 2 (trai tren) - 3 (trai duoi) - 4 (phai duoi) - 5 (phai tren)
PENTA_SIDE = 5.0
PENTA_R = PENTA_SIDE / (2 * np.sin(np.pi / 5))          # ban kinh ngoai tiep
PENTAGON = regular_polygon(5, PENTA_R)
# duong cheo = 10 sin(0.3 pi) = 8.09 (dung nhu Bang 5.1)

# Bang 5.1 -- cac canh (danh so tu 1 nhu bai bao)
PENTA_GRAPHS = {
    "b_nonrigid": [(1, 2), (1, 5), (2, 3), (3, 4), (4, 5)],
    "c_rigid": [(1, 2), (1, 3), (1, 4), (1, 5), (2, 3), (3, 4), (4, 5)],
    "d_global": [(1, 2), (1, 3), (1, 4), (1, 5), (2, 3), (2, 5), (3, 4), (4, 5)],
    "e_global": [(1, 2), (1, 4), (1, 5), (2, 3), (2, 5), (3, 4), (3, 5), (4, 5)],
}

# Thap giac (Fig. 5.8a): vong 10 canh + 8 day cung.
# Ban kinh R = 1 -> canh = 0.618, day cung bac 3 = 1.618, duong kinh = 2
# (khop voi 3 muc khoang cach on dinh trong Fig. 5.10b / 5.11b).
DECA_R = 1.0
DECAGON = regular_polygon(10, DECA_R)
DECA_EDGES = [(i, i % 10 + 1) for i in range(1, 11)] + [
    (1, 4), (1, 8), (2, 5), (2, 7), (10, 5), (10, 7), (3, 6), (9, 6)]


def build(target, edges):
    """Tu vi tri muc tieu + danh sach canh -> (A_G, B_G) cua bai bao."""
    N = len(target)
    A = np.zeros((N, N))
    D = np.zeros((N, N))
    for i, j in edges:
        i, j = i - 1, j - 1
        A[i, j] = A[j, i] = 1
        D[i, j] = D[j, i] = np.linalg.norm(target[i] - target[j])
    return A, D


# --------------------------------------------------- kiem tra tinh cung
def rigidity_matrix(pos, edges):
    """Ma tran cung R (|E| x 2N). Do thi cung (vo cung be) <=> rank = 2N-3."""
    N = len(pos)
    Rm = np.zeros((len(edges), 2 * N))
    for e, (i, j) in enumerate(edges):
        i, j = i - 1, j - 1
        dij = pos[i] - pos[j]
        Rm[e, 2 * i:2 * i + 2] = dij
        Rm[e, 2 * j:2 * j + 2] = -dij
    return Rm


def is_rigid(N, edges, trials=3, seed=0):
    """Tinh cung tong quat (generic) - kiem tra bang vi tri ngau nhien."""
    rng = np.random.default_rng(seed)
    return any(np.linalg.matrix_rank(rigidity_matrix(rng.normal(size=(N, 2)), edges))
               == 2 * N - 3 for _ in range(trials))


def laman_check(N, edges):
    """Dinh ly Laman (Lemma 2.1): |E| = 2N-3 va moi do thi con k dinh
    co <= 2k-3 canh. (Duyet het tap con - chi dung cho N nho.)"""
    edges = [tuple(sorted(e)) for e in edges]
    report = {"|E|": len(edges), "2N-3": 2 * N - 3, "violations": []}
    for kk in range(2, N + 1):
        for S in itertools.combinations(range(1, N + 1), kk):
            m = sum(1 for i, j in edges if i in S and j in S)
            if m > 2 * kk - 3:
                report["violations"].append((S, m))
    # co mot do thi con Laman bao trum <=> rank cua ma tran cung = 2N-3
    return report


def vertex_connectivity(N, edges):
    G = nx.Graph()
    G.add_nodes_from(range(1, N + 1))
    G.add_edges_from(edges)
    return nx.node_connectivity(G)


def is_redundantly_rigid(N, edges):
    return all(is_rigid(N, [e for e in edges if e != f]) for f in edges)


def is_globally_rigid(N, edges):
    """Lemma 2.2 (Jackson-Jordan): N>=4, trong R^2:
    cung toan cuc <=> 3-lien thong VA cung du thua."""
    return vertex_connectivity(N, edges) >= 3 and is_redundantly_rigid(N, edges)


def describe(N, edges):
    r = is_rigid(N, edges)
    k = vertex_connectivity(N, edges)
    rr = is_redundantly_rigid(N, edges) if r else False
    return dict(edges=len(edges), need=2 * N - 3, rigid=r, connectivity=k,
                redundantly_rigid=rr, globally_rigid=(k >= 3 and rr))
