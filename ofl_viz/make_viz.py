"""Minh hoa oriented field. Mo phong lai beamNormals / scanNormals / mapNormals / numeratorAt."""
import os, numpy as np, cv2, matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from PIL import Image
OUT = os.path.dirname(os.path.abspath(__file__))
RES = 0.1

def save_gif(fig, draw, frames, name, ms):
    ims = []
    for f in frames:
        draw(f); fig.canvas.draw()
        ims.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()))
    d = [ms] * len(ims); d[-1] = 3000
    ims[0].save(os.path.join(OUT, name), save_all=True, append_images=ims[1:], duration=d, loop=0)
    plt.close(fig)

def raycast(occ, sx, sy, n=180):
    """occ[row,col], toa do met, y huong len. Tra ve (bearing, range)."""
    H, W = occ.shape; out = []
    for br in np.linspace(-np.pi, np.pi, n, endpoint=False):
        for r in np.arange(0.05, 10, 0.01):
            c = int((sx + r*np.cos(br))/RES); row = H-1-int((sy + r*np.sin(br))/RES)
            if not (0 <= c < W and 0 <= row < H): break
            if occ[row, c]: out.append((br, r)); break
    return out

def beam_normals(beams):
    P = np.array([(r*np.cos(b), r*np.sin(b)) for b, r in beams])
    res = []
    for k, p in enumerate(P):
        A = B = p
        if k >= 1 and np.linalg.norm(P[k-1]-p) < 0.6: A = P[k-1]
        if k+1 < len(P) and np.linalg.norm(P[k+1]-p) < 0.6: B = P[k+1]
        t = B-A; L = np.linalg.norm(t)
        n = np.array([-t[1], t[0]])/L if L > 1e-6 else np.zeros(2)
        raw = n.copy()
        if n @ p > 0: n = -n
        res.append((p, A, B, raw, n))
    return res

# ------------------------------------------------------------------ GIF 1: phap tuyen
def gif_normals():
    H, W = 60, 80
    occ = np.zeros((H, W), np.uint8)
    poly = np.array([[8, 8], [70, 8], [70, 35], [52, 52], [8, 52]])
    cv2.polylines(occ, [poly], True, 1, 1); cv2.circle(occ, (50, 25), 6, 1, -1)
    S = (2.6, 2.8)
    data = beam_normals(raycast(occ, *S, n=120))
    P = np.array([d[0] for d in data]) + S
    fig, (a, z) = plt.subplots(1, 2, figsize=(11, 5), dpi=85)
    def draw(f):
        k, stage = f
        a.clear(); z.clear()
        a.plot(*P.T, '.', color='0.65', ms=5); a.plot(*S, 'bo', ms=9); a.text(S[0]+.1, S[1]+.1, 'robot')
        for j in range(k if stage < 3 else k+1):
            p, n = data[j][0]+S, data[j][4]
            a.annotate('', p+0.28*n, p, arrowprops=dict(arrowstyle='->', color='green'))
        p, A, B, raw, n = data[k]; p, A, B = p+S, A+S, B+S
        a.plot(*p, 'ro'); a.plot([S[0], p[0]], [S[1], p[1]], 'b:', lw=1)
        a.set_title('Toàn bộ scan: chỉ là CÁC ĐIỂM (không có đường nào)')
        z.plot(*P.T, '.', color='0.65', ms=9)
        z.plot(*p, 'ro', ms=11, label='điểm P đang xét')
        z.plot(*np.array([A, B]).T, 's', color='orange', ms=8, label='hàng xóm A (k-1), B (k+1)')
        titles = ['Bước 1: lấy 2 điểm hàng xóm', 'Bước 2: nối A→B = tiếp tuyến cục bộ',
                  'Bước 3: xoay 90° (chưa biết đúng phía chưa)', 'Bước 4: nếu quay lưng với robot thì lật lại']
        if stage >= 1: z.plot(*np.array([A, B]).T, '-', color='orange', lw=3)
        if stage in (2, 3):
            v = raw if stage == 2 else n
            z.annotate('', p+0.3*v, p, arrowprops=dict(arrowstyle='-|>', color='magenta' if stage == 2 else 'green', lw=3))
        u = (np.array(S)-p); u /= np.linalg.norm(u)
        z.annotate('', p+0.3*u, p, arrowprops=dict(arrowstyle='->', color='blue', ls=':'))
        z.text(*(p+0.34*u), 'về robot', color='blue', ha='center', clip_on=True)
        z.set_xlim(p[0]-.55, p[0]+.55); z.set_ylim(p[1]-.55, p[1]+.55)
        z.set_title(titles[stage]); z.legend(loc='upper left', fontsize=8)
        for ax in (a, z): ax.set_aspect('equal')
        a.set_xlim(0.4, 7.6); a.set_ylim(0.4, 5.6); fig.tight_layout()
    slow = [10, 48]
    frames = [(k, s) for k in slow for s in range(4)] + [(k, 3) for k in range(0, len(data), 3)] + [(len(data)-1, 3)]
    ims_ms = 550
    save_gif(fig, draw, frames, '1_phap_tuyen.gif', ims_ms)

# ------------------------------------------------------------------ map phong vs khoi dac
H, W = 70, 140
def world_rect(img, x0, y0, x1, y1, val, th):
    cv2.rectangle(img, (int(x0*10), H-1-int(y1*10)), (int(x1*10), H-1-int(y0*10)), val, th)
img = np.full((H, W), 205, np.uint8)
world_rect(img, 1.5, 2.0, 5.5, 5.0, 254, -1); world_rect(img, 1.5, 2.0, 5.5, 5.0, 0, 1)      # PHONG
world_rect(img, 7.0, 0.5, 13.9, 6.5, 254, -1)
world_rect(img, 8.5, 2.0, 12.5, 5.0, 205, -1); world_rect(img, 8.5, 2.0, 12.5, 5.0, 0, 1)    # KHOI DAC
CROSS = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (3, 3))
wall = cv2.dilate((img < 89).astype(np.uint8), CROSS)
fr = cv2.GaussianBlur((img > 205).astype(np.float32), (0, 0), 3.0)
gx, gy = cv2.Sobel(fr, cv2.CV_32F, 1, 0, ksize=3), cv2.Sobel(fr, cv2.CV_32F, 0, 1, ksize=3)
g = np.hypot(gx, gy); ok = (wall > 0) & (g >= 1e-3)
M = wall.astype(np.float32)
X = np.where(ok, gx/np.maximum(g, 1e-9), 0); Y = np.where(ok, gy/np.maximum(g, 1e-9), 0)

# template tu scan (toa do anh, y huong xuong)
SENSOR = (3.5, 3.5)
data = beam_normals(raycast((img < 89).astype(np.uint8), *SENSOR, n=360))
G = 121; c = G//2
grid = np.zeros((G, G), np.uint8); acc = np.zeros((G, G, 2)); cnt = np.zeros((G, G))
for p, A, B, raw, n in data:
    u, v = c+int(p[0]/RES), c-int(p[1]/RES); grid[v, u] = 1
    acc[v-1:v+2, u-1:u+2] += (n[0], -n[1]); cnt[v-1:v+2, u-1:u+2] += 1
grid = cv2.dilate(grid, CROSS)
T = []
for v, u in zip(*np.nonzero(grid)):
    a = acc[v, u]/max(cnt[v, u], 1); L = np.linalg.norm(a); a = a/L if L > 1e-3 else a*0
    T.append((u-c, v-c, a[0], a[1]))
T = np.array(T); tu = T[:, 0].astype(int); tv = T[:, 1].astype(int); tn = T[:, 2:]
Eb_o = np.sum(1 + np.sum(tn**2, axis=1)); Eb_m = len(T)

def contrib(u, v):
    U, V = tu+u, tv+v
    inside = (U >= 0) & (U < W) & (V >= 0) & (V < H)
    m = np.zeros(len(T)); d = np.zeros(len(T))
    m[inside] = M[V[inside], U[inside]]
    d[inside] = X[V[inside], U[inside]]*tn[inside, 0] + Y[V[inside], U[inside]]*tn[inside, 1]
    return m, m+d
def scores(u, v):
    m, o = contrib(u, v)
    return m.sum()/np.sqrt(Eb_m), o.sum()/np.sqrt(Eb_o)

S_m = np.zeros((H, W)); S_o = np.zeros((H, W))
for v in range(H):
    for u in range(W): S_m[v, u], S_o[v, u] = scores(u, v)
EXT = [0, W*RES, 0, H*RES]
ROW = H-1-int(SENSOR[1]/RES)
U_ROOM = int(SENSOR[0]/RES); U_BLOCK = U_ROOM + 70

def draw_map(ax, arrows=True):
    ax.imshow(img, cmap='gray', vmin=0, vmax=255, extent=EXT)
    if arrows:
        vs, us = np.nonzero((img < 89) & ok)
        s = slice(None, None, 3)
        ax.quiver((us[s]+.5)*RES, (H-vs[s]-.5)*RES, X[vs[s], us[s]], -Y[vs[s], us[s]], color='deepskyblue', scale=38, width=.003)
    ax.text(3.5, 5.5, 'PHÒNG (đúng)\nmặt nhìn thấy quay VÀO TRONG', ha='center', fontsize=8, color='k', bbox=dict(fc='w', alpha=.85))
    ax.text(10.5, 5.5, 'KHỐI ĐẶC (bẫy), cùng kích thước\nmặt nhìn thấy quay RA NGOÀI', ha='center', fontsize=8, bbox=dict(fc='w', alpha=.85))

# ------------------------------------------------------------------ GIF 2: truot ung vien
def gif_matching():
    fig = plt.figure(figsize=(11, 8.6), dpi=80)
    gs = fig.add_gridspec(3, 1, height_ratios=[2.6, 1, 1])
    a, b, d = [fig.add_subplot(gs[i]) for i in range(3)]
    us = list(range(12, 129, 2)); us = sorted(set(us + [U_ROOM, U_BLOCK]))
    def draw(i):
        u = us[i]; a.clear(); b.clear(); d.clear(); draw_map(a)
        m, o = contrib(u, ROW)
        x = (u+tu+.5)*RES; y = (H-(ROW+tv)-.5)*RES
        hit = m > 0
        a.scatter(x[~hit], y[~hit], s=9, c='0.45', marker='x')
        a.scatter(x[hit], y[hit], s=16, c=o[hit], cmap='RdYlGn', vmin=0, vmax=2, edgecolors='k', linewidths=.2)
        idx = np.arange(0, len(T), 9)
        a.quiver(x[idx], y[idx], tn[idx, 0], -tn[idx, 1], color='magenta', scale=38, width=.0025)
        a.plot((u+.5)*RES, SENSOR[1], 'b*', ms=15)
        sm, so = scores(u, ROW)
        a.set_title('Ứng viên x = %.2f m  |  chỉ mass = %.2f   |   có hướng = %.2f\n'
                    'màu từng ô: xanh=2 (cùng mặt), vàng=1 (vuông góc), đỏ=0 (ngược mặt), x xám=trượt tường' % ((u+.5)*RES, sm, so), fontsize=10)
        a.set_xlim(0, W*RES); a.set_ylim(0, H*RES)
        for ax, S, name, col in ((b, S_m, 'Điểm CHỈ MASS', 'darkorange'), (d, S_o, 'Điểm CÓ HƯỚNG', 'green')):
            xs = (np.arange(W)+.5)*RES
            ax.plot(xs[12:u+1], S[ROW, 12:u+1], color=col, lw=2); ax.plot(xs[u], S[ROW, u], 'o', color=col)
            ax.set_xlim(0, W*RES); ax.set_ylim(0, S_o[ROW].max()*1.15); ax.set_ylabel(name, fontsize=9); ax.grid(alpha=.3)
            for q in (U_ROOM, U_BLOCK): ax.axvline((q+.5)*RES, ls=':', color='gray')
        fig.tight_layout()
    frames = []
    for i, u in enumerate(us):
        frames += [i]*(8 if u in (U_ROOM, U_BLOCK) else 1)
    save_gif(fig, draw, frames, '2_truot_ung_vien.gif', 170)
    for name, u in (('3a_ung_vien_phong.png', U_ROOM), ('3b_ung_vien_khoi_dac.png', U_BLOCK)):
        fig = plt.figure(figsize=(11, 8.6), dpi=80); gs = fig.add_gridspec(3, 1, height_ratios=[2.6, 1, 1])
        a, b, d = [fig.add_subplot(gs[i]) for i in range(3)]
        draw(us.index(u)); fig.savefig(os.path.join(OUT, name)); plt.close(fig)

# ------------------------------------------------------------------ heatmap moi vi tri
def heatmap():
    fig, ax = plt.subplots(3, 1, figsize=(10, 13), dpi=85)
    draw_map(ax[0]); ax[0].set_title('Bản đồ + pháp tuyến (mũi tên xanh)')
    for a, S, t in ((ax[1], S_m, 'Trường điểm CHỈ MASS (mọi vị trí, góc 0°)'), (ax[2], S_o, 'Trường điểm CÓ HƯỚNG (mọi vị trí, góc 0°)')):
        im = a.imshow(S, extent=EXT, cmap='inferno', vmin=0); a.set_title(t); fig.colorbar(im, ax=a, shrink=.8)
        for q, lab in ((U_ROOM, 'phòng'), (U_BLOCK, 'khối')):
            a.text((q+.5)*RES, SENSOR[1]+.5, '%s: %.2f' % (lab, S[ROW, q]), color='cyan', ha='center')
            a.plot((q+.5)*RES, SENSOR[1], 'c+', ms=12)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, '4_truong_diem.png')); plt.close(fig)

gif_normals(); gif_matching(); heatmap()
for lab, u in (('phong', U_ROOM), ('khoi', U_BLOCK)):
    m, o = contrib(u, ROW)
    print(lab, 'score mass=%.2f oriented=%.2f | cells=%d hit=%d sum_mass=%.0f sum_oriented=%.1f' % (*scores(u, ROW), len(T), (m > 0).sum(), m.sum(), o.sum()))
print('Eb_mass', Eb_m, 'Eb_oriented %.1f' % Eb_o)
