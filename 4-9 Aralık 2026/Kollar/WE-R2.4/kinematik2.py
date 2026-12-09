"""
Kinematik Hesaplamalar - kinematik.py
Baz alınan proje: WE-R2.4 Altı Eksenli Robot Kol (LoboCNC)
Bu dosya "WE-R2.4 Kinematik Raporu.docx" belgesindeki düz ve ters kinematik
hesaplarını yapar. Matris kullanılmaz; sadece sin, cos ve atan2 ile çözülür.
Çalıştırma:  python kinematik.py

Ölçüler: "WE-R2.4 Uzuv Uzunlukları" belgesi (eklem eksenleri arası, mm).

Açı kuralı (eklem numaralarıyla aynı):
  θ1: taban   (J1, yukarıdan bakınca saat yönünün tersi +)
  θ2: omuz    (J2, yataydan ölçülür, yukarı +)
  θ3: dirsek  (J3, üst kola göre ölçülür)
  θ4: bilek-1 (J4, ön kola göre ölçülür, eli yukarı/aşağı eğer)
  θ5: bilek-2 (J5, eli kol düzleminin dışına sağa/sola çevirir)
  θ6: bilek-3 (J6, tutucuyu kendi ekseninde döndürür; ucun yerini değiştirmez)
  φ = θ2 + θ3 + θ4 : bilek-1'den sonraki kısmın yatayla açısı
  θ1 dışındaki açılar 0° iken kol yatay ve dümdüz uzanır.
Koordinatlar: orijin taban konisinin alt yüzünün (zeminin) ortası,
z yukarı, x kol θ1 = 0'dayken uzandığı yön. Birimler: mm ve derece.
"""
import math

# ---------------- Kol ölçüleri (WE-R2.4 Uzuv Uzunlukları) ----------------
H  = 164.11              # zemin (taban konisinin alt yüzü) -> omuz ekseni J2
L1 = 203.20              # üst kol      J2 -> J3
L2 = 177.80              # ön kol       J3 -> J4
L3 = 58.13               # bilek        J4 -> J6 ekseni (J5 ile kesişim)
L4 = 31.46               # bilek ucu    J6 ekseni -> tutucu flanşı
L5 = 102.93              # tutucu       flanş -> parmak ucu
LU = L4 + L5             # J5/J6 kesişiminden parmak ucuna = 134,39
# Yan kaçıklıklar (J2 ekseni yönünde): d1 + d2 + d3 = 21,16 - 79,28 + 58,12 = 0
# Toplam 0 olduğu için bilek-2 (J5) noktası ve parmak ucu taban ekseninden
# geçen düzlemdedir; uç konumu hesabına girmezler.
D1, D2, D3 = 21.16, -79.28, 58.12


def sd(a): return math.sin(math.radians(a))
def cd(a): return math.cos(math.radians(a))


# =============================== DÜZ KİNEMATİK ===============================
def dk_2_bag(t2, t3, l1=L1, l2=L2):
    """İki bağlantılı düzlemsel kol (üst kol + ön kol): (θ2, θ3) -> (r, h)."""
    r = l1 * cd(t2) + l2 * cd(t2 + t3)
    h = l1 * sd(t2) + l2 * sd(t2 + t3)
    return r, h


def dk_kol(t1, t2, t3, t4, t5=0.0):
    """WE-R2.4: (θ1, θ2, θ3, θ4, θ5) -> parmak ucu (x, y, z). Matris yok.
    θ6 ucun yerini değiştirmediği için girmez."""
    phi = t2 + t3 + t4
    # bilek-2 noktası (J5/J6 kesişimi), kol düzleminde
    rb = L1 * cd(t2) + L2 * cd(t2 + t3) + L3 * cd(phi)
    hb = L1 * sd(t2) + L2 * sd(t2 + t3) + L3 * sd(phi)
    # parmak ucu: LU'nun düzlemdeki payı cos θ5, yana payı sin θ5
    r = rb + LU * cd(t5) * cd(phi)
    h = hb + LU * cd(t5) * sd(phi)
    s = LU * sd(t5)
    # taban dönüşü
    x = r * cd(t1) - s * sd(t1)
    y = r * sd(t1) + s * cd(t1)
    z = H + h
    return x, y, z


# =============================== TERS KİNEMATİK ===============================
def tk_2_bag(r, h, l1=L1, l2=L2):
    """İki bağlantılı kol, analitik çözüm. İki çözüm (dirsek yukarı / aşağı).
    Erişilemeyen noktada None döner."""
    c3 = (r * r + h * h - l1 * l1 - l2 * l2) / (2 * l1 * l2)
    if c3 > 1 + 1e-9 or c3 < -1 - 1e-9:
        return None, c3
    c3 = max(-1.0, min(1.0, c3))
    cozumler = {}
    for ad, isaret in (("dirsek yukarı", -1), ("dirsek aşağı", +1)):
        t3 = isaret * math.degrees(math.acos(c3))
        k1 = l1 + l2 * cd(t3)
        k2 = l2 * sd(t3)
        t2 = math.degrees(math.atan2(h, r) - math.atan2(k2, k1))
        cozumler[ad] = (t2, t3)
    return cozumler, c3


def tk_kol(x, y, z, phi, t5=0.0, dirsek="dirsek yukarı"):
    """WE-R2.4: hedef (x, y, z), uç açısı φ ve bilek-2 açısı θ5
    -> (θ1, θ2, θ3, θ4, θ5). θ6 ucun yerini değiştirmediği için serbesttir."""
    s = LU * sd(t5)                      # ucun kol düzleminden yana kayması
    rho = math.hypot(x, y)
    if rho < abs(s):
        return None, None
    r = math.sqrt(rho * rho - s * s)     # kol düzlemindeki yatay uzaklık
    t1 = math.degrees(math.atan2(y, x) - math.atan2(s, r))
    h = z - H                            # omuz eksenine göre yükseklik
    # bilek-1 noktası: uçtan geriye LU·cos θ5 ve L3 kadar φ yönünde gelinir
    geri = L3 + LU * cd(t5)
    rb = r - geri * cd(phi)
    hb = h - geri * sd(phi)
    coz, c3 = tk_2_bag(rb, hb)
    if coz is None:
        return None, c3
    t2, t3 = coz[dirsek]
    t4 = phi - t2 - t3
    return (t1, t2, t3, t4, t5), c3


# ================================= ÇIKTILAR =================================
def tr(v, n=2):
    """Sayıyı rapordaki gibi virgüllü yazar."""
    if abs(v) < 0.5 * 10 ** -n:
        v = 0.0
    return ("%.*f" % (n, v)).replace(".", ",")


def nokta(*v, n=2):
    return "(" + " ; ".join(tr(a, n) for a in v) + ")"


DK_ORNEK = [(0, 0, 0, 0, 0), (0, 45, -45, 0, 0), (30, 60, -90, -30, 0), (0, 90, 0, 0, 0), (0, 30, -60, -60, 30)]
TB_ORNEK = [(250, 150), (150, -100), (381, 0), (25.4, 0), (400, 0), (20, 0)]
TK_ORNEK = [(300, 100, 100, -90, 0), (250, 150, 250, 0, 0), (350, 0, 50, -90, 0), (300, 50, 150, -45, 20), (700, 0, 164, 0, 0)]

if __name__ == "__main__":
    print("=== DÜZ KİNEMATİK ===")
    print("\n(θ1, θ2, θ3, θ4, θ5) -> parmak ucu (x ; y ; z) mm, z zeminden")
    for ang in DK_ORNEK:
        print("  %-26s -> %s" % (", ".join("%d°" % a for a in ang), nokta(*dk_kol(*ang))))

    print("\n=== TERS KİNEMATİK ===")
    print("\nİki bağlantılı kol (L1 = 203,2 ; L2 = 177,8 mm)")
    for (r, h) in TB_ORNEK:
        coz, c3 = tk_2_bag(r, h)
        D = math.hypot(r, h)
        bas = "  %-14s D = %s  cos θ3 = %s" % (nokta(r, h, n=1), tr(D, 1), tr(c3, 4))
        if coz is None:
            print(bas, "-> Erişilemez (%s)" % ("D > 381" if D > L1 + L2 else "D < 25,4"))
            continue
        print(bas)
        for ad, (t2, t3) in coz.items():
            print("      %-14s θ2 = %8s°  θ3 = %8s°   kontrol %s" % (ad, tr(t2), tr(t3), nokta(*dk_2_bag(t2, t3))))

    print("\nHedef (x ; y ; z), φ, θ5 -> dirsek yukarı (θ1 ; θ2 ; θ3 ; θ4 ; θ5)")
    for x, y, z, phi, t5 in TK_ORNEK:
        q, c3 = tk_kol(x, y, z, phi, t5)
        bas = "  %-24s φ = %4d°  θ5 = %3d°" % (nokta(x, y, z, n=0), phi, t5)
        if q is None:
            print(bas, "-> Erişilemez (cos θ3 = %s)" % tr(c3))
            continue
        print(bas, "->", " ; ".join(tr(a) + "°" for a in q), "  kontrol", nokta(*dk_kol(*q)))
