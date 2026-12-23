"""
Kinematik Hesaplamalar - kinematik.py
Baz alınan proje: Servolu ve Arduinolu Robotik Kol
Bu dosya "Kinematik Raporu.docx" belgesindeki düz ve ters kinematik
hesaplarını yapar. Çalıştırma:  python kinematik.py

Açı kuralı:
  θ1: omuz   (yataydan ölçülür, yukarı +)
  θ2: dirsek (alt kola göre ölçülür)
  θ3: bilek  (ön kola göre ölçülür)
  ψ : taban dönüşü (yukarıdan bakınca)
  Tüm açılar 0° iken kol yatay ve dümdüz uzanır.
Birimler: mm ve derece.
"""
import math
import numpy as np

# ---------------- Kol ölçüleri (Robot Kol Kinematik Ölçü Tablosu) ----------------
D_TABAN = 120.0                   # zeminden omuz eksenine yükseklik
A_TABAN = 19.75                   # taban ekseni - omuz ekseni yatay kaçıklık
L1 = 200.0                        # alt kol  (omuz -> dirsek)
L2 = 140.0                        # ön kol   (dirsek -> bilek)
L3 = 27.5 + 44.31 + 58.47         # bilek -> parmak ucu = 130,28


# =============================== DÜZ KİNEMATİK ===============================
def dk_2_bag(t1, t2, l1=L1, l2=L2):
    """İki bağlantılı düzlemsel kol."""
    a, b = math.radians(t1), math.radians(t1 + t2)
    x = l1 * math.cos(a) + l2 * math.cos(b)
    y = l1 * math.sin(a) + l2 * math.sin(b)
    return x, y


def dh(theta, d, a, alpha):
    """DH homojen dönüşüm matrisi (açılar derece)."""
    th, al = math.radians(theta), math.radians(alpha)
    return np.array([
        [math.cos(th), -math.sin(th) * math.cos(al),  math.sin(th) * math.sin(al), a * math.cos(th)],
        [math.sin(th),  math.cos(th) * math.cos(al), -math.cos(th) * math.sin(al), a * math.sin(th)],
        [0.0,           math.sin(al),                 math.cos(al),                d],
        [0.0,           0.0,                          0.0,                         1.0]])


# DH tablosu: (θ, d, a, α)
def dh_tablosu(psi, t1, t2, t3):
    return [(psi, D_TABAN, A_TABAN, 90.0),
            (t1, 0.0, L1, 0.0),
            (t2, 0.0, L2, 0.0),
            (t3, 0.0, L3, 0.0)]


def dk_kol(psi, t1, t2, t3):
    """Seçilen kolun uç noktası (x, y, z) - homojen dönüşüm ile."""
    T = np.eye(4)
    for satir in dh_tablosu(psi, t1, t2, t3):
        T = T @ dh(*satir)
    return T[:3, 3], T


# =============================== TERS KİNEMATİK ===============================
def tk_2_bag(x, y, l1=L1, l2=L2):
    """İki bağlantılı kol, analitik çözüm. İki çözüm (dirsek yukarı / aşağı) döndürür.
    Erişilemeyen noktada None döner."""
    c2 = (x * x + y * y - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if c2 > 1 + 1e-9 or c2 < -1 - 1e-9:
        return None, c2
    c2 = max(-1.0, min(1.0, c2))
    cozumler = {}
    for ad, isaret in (("dirsek yukarı", -1), ("dirsek aşağı", +1)):
        t2 = isaret * math.degrees(math.acos(c2))
        k1 = l1 + l2 * math.cos(math.radians(t2))
        k2 = l2 * math.sin(math.radians(t2))
        t1 = math.degrees(math.atan2(y, x) - math.atan2(k2, k1))
        cozumler[ad] = (t1, t2)
    return cozumler, c2


def tk_kol(x, y, z, phi, dirsek="dirsek yukarı"):
    """Seçilen kol: hedef (x, y, z) ve uç açısı φ -> (ψ, θ1, θ2, θ3)."""
    psi = math.degrees(math.atan2(y, x))
    r = math.hypot(x, y) - A_TABAN          # omuza göre yatay
    h = z - D_TABAN                         # omuza göre dikey
    rb = r - L3 * math.cos(math.radians(phi))   # bilek noktası
    hb = h - L3 * math.sin(math.radians(phi))
    coz, c2 = tk_2_bag(rb, hb)
    if coz is None:
        return None, c2
    t1, t2 = coz[dirsek]
    t3 = phi - t1 - t2
    return (psi, t1, t2, t3), c2


def jacobian_2_bag(t1, t2, l1=L1, l2=L2):
    a, b = math.radians(t1), math.radians(t1 + t2)
    return np.array([[-l1 * math.sin(a) - l2 * math.sin(b), -l2 * math.sin(b)],
                     [ l1 * math.cos(a) + l2 * math.cos(b),  l2 * math.cos(b)]])


def tk_jacobian(x, y, t1=30.0, t2=-30.0, adim=50, tol=0.01, lam=1.0):
    """Sayısal çözüm (Jacobian, sönümlü en küçük kareler). Δθ = Jᵀ(JJᵀ+λ²I)⁻¹·e"""
    gecmis = []
    for i in range(adim):
        px, py = dk_2_bag(t1, t2)
        e = np.array([x - px, y - py])
        hata = float(np.linalg.norm(e))
        gecmis.append((i, t1, t2, hata))
        if hata < tol:
            break
        J = jacobian_2_bag(t1, t2)
        d = J.T @ np.linalg.solve(J @ J.T + lam ** 2 * np.eye(2), e)
        t1 += math.degrees(d[0])
        t2 += math.degrees(d[1])
    return (t1, t2), gecmis


# ================================= ÇIKTILAR =================================
def tr(v, n=2):
    """Sayıyı rapordaki gibi virgüllü yazar."""
    if abs(v) < 0.5 * 10 ** -n:
        v = 0.0
    return ("%.*f" % (n, v)).replace(".", ",")


def nokta(*v, n=2):
    return "(" + " ; ".join(tr(a, n) for a in v) + ")"


if __name__ == "__main__":
    print("=== DÜZ KİNEMATİK ===")
    print("\nÖrnek: l1 = l2 = 0,3 m, θ1 = 90°, θ2 = -90°")
    print("  uç nokta =", nokta(*dk_2_bag(90, -90, 0.3, 0.3), n=3), "m")

    print("\nSeçilen kol için uç nokta (ψ, θ1, θ2, θ3) -> (x ; y ; z) mm")
    for ang in [(0, 0, 0, 0), (0, 45, -45, 0), (30, 60, -90, -30), (0, 90, 0, 0)]:
        p, _ = dk_kol(*ang)
        print("  %-22s -> %s" % (", ".join("%d°" % a for a in ang), nokta(*p)))

    print("\n=== TERS KİNEMATİK ===")
    print("\nTest noktaları - iki bağlantılı kol (l1 = 200, l2 = 140 mm)")
    for (x, y) in [(250, 150), (150, -100), (340, 0), (60, 0), (400, 0), (30, 0)]:
        coz, c2 = tk_2_bag(x, y)
        D = math.hypot(x, y)
        bas = "  %-12s D = %s  cos θ2 = %s" % (nokta(x, y, n=0), tr(D, 1), tr(c2, 4))
        if coz is None:
            print(bas, "-> Erişilemez (%s)" % ("D > 340" if D > L1 + L2 else "D < 60"))
            continue
        print(bas)
        for ad, (t1, t2) in coz.items():
            fx, fy = dk_2_bag(t1, t2)
            print("      %-14s θ1 = %8s°  θ2 = %8s°   kontrol %s" % (ad, tr(t1), tr(t2), nokta(fx, fy)))

    print("\nSeçilen kol (x ; y ; z), φ -> dirsek yukarı (ψ ; θ1 ; θ2 ; θ3)")
    for hedef in [(265.12, 153.07, 110.38, -60), (300, 100, 50, -90), (200, 0, 300, 0), (600, 0, 120, 0)]:
        q, c2 = tk_kol(*hedef)
        bas = "  %-28s φ = %4d°" % (nokta(*hedef[:3]), hedef[3])
        if q is None:
            print(bas, "-> Erişilemez (cos θ2 = %s)" % tr(c2))
            continue
        p, _ = dk_kol(*q)
        print(bas, "->", " ; ".join(tr(a) + "°" for a in q), "  kontrol", nokta(*p))

    print("\nJacobian ile sayısal çözüm: hedef (250 ; 150), başlangıç θ1 = 30°, θ2 = -30°")
    (t1, t2), g = tk_jacobian(250, 150)
    for i, a, b, h in g:
        print("  adım %d   θ1 = %8s°   θ2 = %8s°   hata = %s mm" % (i, tr(a, 3), tr(b, 3), tr(h, 4) if h < 0.01 else tr(h)))
    print("  sonuç: θ1 = %s°, θ2 = %s° (analitik dirsek yukarı çözümüyle aynı)" % (tr(t1), tr(t2)))
