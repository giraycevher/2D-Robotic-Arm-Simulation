# 2 DoF düzlemsel robot kolu, Simulink modeli (`robot_kol_2dof.slx`)

> **CAD parçalı Simscape Multibody sürümü:** `simscape_cad/robot_kol_2dof_cad.slx`. Nasıl açılacağı ve ne değiştiği 9. bölümde.

**Hedef sürüm:** MATLAB R2025a. **Gereken ürün:** yalnızca Simulink (Simscape gerekmez).
**Kullanılan bloklar:** Fcn, Mux, Selector, Sum, Gain, Integrator, Saturation, Multiport Switch, Constant, Clock, Goto/From, Scope, To Workspace, Subsystem.

Dosyayı aç, **Run** tuşuna bas. Ek dosya veya script gerekmez. Bütün parametreler modelin içinde duruyor:
*Modeling > Model Settings > Model Properties > Callbacks > InitFcn*.
Simülasyon (12 s) bitince StopFcn kendiliğinden bir sonuç penceresi açar: eklem açıları, takip hatası, motor torkları, uç noktanın yolu ve kolun pozları. Komut penceresine de "4 s sonrası en büyük uç nokta hatası" yazılır.

> **Doğrulama notu:** .slx dosyaları MATLAB dışında, `dogrulama/` içindeki Python betikleriyle R2025a biçiminde üretildi. Ardından .slx'in içindeki bağlantıları okuyup aynı bloklarla Python'da simüle eden bağımsız bir kontrol (`dogrulama/slx_check.py`) her bloğun her girişinin tek bir yerden beslendiğini, port sayılarını ve XML'in geçerli olduğunu doğruladı. Sayısal sonuçlar, denklemlerin ayrı bir Python çözümüyle (`dogrulama/sim_check.py`) dört durumda da birebir aynı çıktı.

---

## 1. Model ne yapıyor?

Düşey düzlemde iki döner eklemli bir kol var. Yerçekimi −y yönünde. Uç nokta, merkezi (0,45; 0,25) m ve yarıçapı 0,15 m olan bir çemberi 4 saniyede bir tur atarak çizmeye çalışıyor. Kolun ucunda **kontrolcünün bilmediği 0,2 kg bir yük** var. Böylece kontrolcü, gerçekteki gibi, modeli tam bilmeden çalışıyor.

Ana diyagramdaki dört alt sistem:

| Alt sistem | Ne yapar |
|---|---|
| **Referans Yörünge** | Zamandan çember noktasını, hızını, ivmesini üretir; ters kinematikle bunları eklem açısı, hızı ve ivmesine çevirir (q_ref, dq_ref, ddq_ref) |
| **Kontrolcü** | Mod 1: hesaplanmış tork + PID. Mod 2: PD + yerçekimi kompanzasyonu. `kontrol_modu` ile seçilir |
| **Motor tork sınırı** | Saturation bloğu, ±`tau_max` = ±25 N·m |
| **Robot Kolu** | Lagrange'dan gelen hareket denklemi: q̈ = M(q)⁻¹ (τ − C(q,q̇) q̇ − G(q) − B q̇), iki integratörle q̇ ve q |
| **İleri Kinematik** | q'dan uç noktanın (x, y) konumu |

Alttaki sıra görselleştirme içindir: 4 Scope (eklem açıları, takip hatası, torklar, uç nokta) ve `kayit` değişkenine yazan To Workspace bloğu.
`kayit` sütunları: `[t, q_ref1, q_ref2, q1, q2, tau1, tau2, x_ref, y_ref, x, y]`.

Uzun kabloları önlemek için Goto/From kullandım (q_ref, q, tau, xy_ref, xy etiketleri).

---

## 2. Hareket denklemlerinin türetilmesi (Lagrange)

### 2.1 Tanımlar

- q1: 1. bağlantının x eksenine göre açısı, q2: 2. bağlantının 1. bağlantıya göre açısı.
- l1, l2: bağlantı boyları; lc1, lc2: eklemden kütle merkezine uzaklık; m1, m2: kütleler; I1, I2: kütle merkezi etrafındaki ataletler.
- Kısaltmalar: c1 = cos q1, s1 = sin q1, c2 = cos q2, s2 = sin q2, c12 = cos(q1+q2), s12 = sin(q1+q2).

### 2.2 Kütle merkezlerinin konumu ve hızı

1. bağlantı:
x_c1 = lc1 c1,  y_c1 = lc1 s1  →  v_c1² = lc1² q̇1²

2. bağlantı:
x_c2 = l1 c1 + lc2 c12,  y_c2 = l1 s1 + lc2 s12

Türevini alırsak:
ẋ_c2 = −l1 s1 q̇1 − lc2 s12 (q̇1+q̇2)
ẏ_c2 =  l1 c1 q̇1 + lc2 c12 (q̇1+q̇2)

Kareleri toplarken çapraz terimde c1 c12 + s1 s12 = cos(q1+q2−q1) = c2 kimliği çıkar:

v_c2² = l1² q̇1² + lc2² (q̇1+q̇2)² + 2 l1 lc2 c2 q̇1 (q̇1+q̇2)

### 2.3 Kinetik ve potansiyel enerji

T = ½ m1 v_c1² + ½ I1 q̇1² + ½ m2 v_c2² + ½ I2 (q̇1+q̇2)²

Bunu T = ½ q̇ᵀ M(q) q̇ biçimine sokup q̇1², q̇1q̇2 ve q̇2² katsayılarını toplayınca kütle matrisi çıkar:

- M11 = m1 lc1² + I1 + m2 (l1² + lc2² + 2 l1 lc2 c2) + I2
- M12 = M21 = m2 (lc2² + l1 lc2 c2) + I2
- M22 = m2 lc2² + I2

Potansiyel enerji (yükseklik y ile):
V = m1 g lc1 s1 + m2 g (l1 s1 + lc2 s12)

### 2.4 Lagrange denklemi

L = T − V,  d/dt(∂L/∂q̇i) − ∂L/∂qi = τi − bi q̇i

(bi q̇i eklem viskoz sürtünmesidir.) Sonuç her zaman şu yapıya girer:

**M(q) q̈ + C(q,q̇) q̇ + G(q) + B q̇ = τ**

### 2.5 Coriolis/merkezkaç terimi C (Christoffel sembolleri)

c_ijk = ½ (∂M_kj/∂q_i + ∂M_ki/∂q_j − ∂M_ij/∂q_k),  [C q̇]_k = Σ_i Σ_j c_ijk q̇i q̇j

M yalnızca q2'ye bağlı. Türevler: ∂M11/∂q2 = −2 m2 l1 lc2 s2, ∂M12/∂q2 = −m2 l1 lc2 s2, geri kalanı sıfır.
h = m2 l1 lc2 s2 diyelim:

- c111 = 0, c121 = c211 = ½ ∂M11/∂q2 = −h, c221 = ∂M12/∂q2 − ½ ∂M22/∂q1 = −h
- c112 = ∂M12/∂q1 − ½ ∂M11/∂q2 = +h, c122 = c212 = c222 = 0

Toplarsak:

- [C q̇]_1 = −h (2 q̇1 q̇2 + q̇2²) = **−h q̇2 (2 q̇1 + q̇2)**
- [C q̇]_2 = **h q̇1²**

Fiziksel anlamı: q̇1² merkezkaç, q̇1 q̇2 Coriolis terimidir.

### 2.6 Yerçekimi vektörü G = ∂V/∂q

- G1 = (m1 lc1 + m2 l1) g c1 + m2 lc2 g c12
- G2 = m2 lc2 g c12

### 2.7 Simülasyonda nasıl kullanılıyor

M'nin tersi 2×2 için kapalı biçimde yazılır. n = C q̇ + G + B q̇ dersek:

det = M11 M22 − M12²
q̈1 = (M22 (τ1 − n1) − M12 (τ2 − n2)) / det
q̈2 = (M11 (τ2 − n2) − M12 (τ1 − n1)) / det

Robot Kolu alt sisteminde her biri bir Fcn bloğu: M11, M12, M22, n1, n2, sonra q̈1, q̈2 ve iki integratör (q̇, sonra q).
M her zaman pozitif tanımlı olduğu için (kinetik enerji pozitif) det > 0'dır, bölmede sorun çıkmaz.

### 2.8 Uçtaki yük (paralel eksen teoremi)

Robot "gerçek" parametrelerle çalışır. Uçtaki noktasal m_yuk, 2. bağlantıyı değiştirir:

- m2g = m2 + m_yuk
- lc2g = (m2 lc2 + m_yuk l2) / m2g  (yeni kütle merkezi)
- I2g = I2 + m2 (lc2 − lc2g)² + m_yuk (l2 − lc2g)²  (yeni kütle merkezine taşınmış atalet)

Kontrolcü ise m2, lc2, I2 nominal değerlerini kullanır. Aradaki fark kontrolcünün yenmesi gereken model hatasıdır.

---

## 3. Sayısal örnek

Varsayılan değerler: m1 = 1 kg, m2 = 0,8 kg, l1 = 0,5 m, l2 = 0,4 m, lc = l/2, I = m l²/12 (ince çubuk), g = 9,81 m/s², b1 = b2 = 0,1 N·m·s/rad.
Ara değerler: lc1 = 0,25, lc2 = 0,20 m; I1 = 0,02083, I2 = 0,01067 kg·m².

Durum: q = [0,8; −1,2] rad (modelin başlangıç pozu), q̇ = [0,5; −0,3] rad/s.

Trigonometri: c2 = cos(−1,2) = 0,36236; s2 = −0,93204; c1 = cos 0,8 = 0,69671; c12 = cos(−0,4) = 0,92106.

**Kütle matrisi**

- M11 = 1·0,25² + 0,02083 + 0,8·(0,25 + 0,04 + 2·0,5·0,2·0,36236) + 0,01067
  = 0,0625 + 0,02083 + 0,8·0,36247 + 0,01067 = **0,38398 kg·m²**
- M12 = 0,8·(0,04 + 0,1·0,36236) + 0,01067 = 0,06099 + 0,01067 = **0,07166 kg·m²**
- M22 = 0,8·0,04 + 0,01067 = **0,04267 kg·m²**
- det M = 0,38398·0,04267 − 0,07166² = **0,01125**

**Coriolis/merkezkaç**

- h = 0,8·0,5·0,2·(−0,93204) = −0,07456
- [C q̇]_1 = −(−0,07456)·(−0,3)·(2·0,5 − 0,3) = **−0,01566 N·m**
- [C q̇]_2 = −0,07456·0,5² = **−0,01864 N·m**

**Yerçekimi**

- G1 = (0,25 + 0,4)·9,81·0,69671 + 0,8·0,2·9,81·0,92106 = 4,44253 + 1,44570 = **5,888 N·m**
- G2 = **1,446 N·m**

**Yorum**

1. Kolu bu pozda hareketsiz tutmak için motorların G kadar tork vermesi gerekir: τ ≈ [5,89; 1,45] N·m. Yerçekimi bu kolda baskın terimdir; bu hızlarda C yerçekiminin yüzde 1'inden bile az.
2. Motorlar kapatılırsa (τ = 0): n = [−0,01566 + 5,888 + 0,05; −0,01864 + 1,446 − 0,03] = [5,923; 1,397], ve
   q̈1 = (0,04267·(−5,923) − 0,07166·(−1,397)) / 0,01125 = **−13,57 rad/s²**,
   q̈2 = (0,38398·(−1,397) − 0,07166·(−5,923)) / 0,01125 = **−9,96 rad/s²**. Kol aşağı düşer, beklenen bu.
3. Uç nokta: x = 0,5·0,69671 + 0,4·0,92106 = 0,717 m, y = 0,5·sin 0,8 + 0,4·sin(−0,4) = 0,203 m.
4. 0,2 kg yükle: m2g = 1,0 kg, lc2g = (0,8·0,2 + 0,2·0,4)/1,0 = 0,24 m, I2g = 0,01067 + 0,8·0,04² + 0,2·0,16² = 0,01707 kg·m².

---

## 4. Referans yörünge ve ters kinematik

**Yumuşak kalkış:** φ(t) = w_c (t − T_rampa (1 − e^(−t/T_rampa))), w_c = 2π/T_tur.
Türevi φ̇ = w_c (1 − e^(−t/T_rampa)) sıfırdan başlar, yani robot sıçramadan hızlanır. φ̈ = (w_c/T_rampa) e^(−t/T_rampa).

**Çember:** x = xc + r cos φ, y = yc + r sin φ; hız ve ivme zincir kuralıyla (ẋ = −r sin φ · φ̇ ...).

**Ters kinematik (kosinüs teoremi):** x² + y² = l1² + l2² + 2 l1 l2 cos q2 olduğundan
D = (x² + y² − l1² − l2²)/(2 l1 l2),  q2 = atan2(dirsek·√(1 − D²), D),  q1 = atan2(y, x) − atan2(l2 s2, l1 + l2 c2).
`dirsek = −1` dirsek yukarı çözümü seçer.

**Hız:** ẋ = J(q) q̇,  J = [−l1 s1 − l2 s12, −l2 s12; l1 c1 + l2 c12, l2 c12],  det J = l1 l2 s2.
Buradan q̇ = J⁻¹ ẋ.

**İvme:** ẍ = J q̈ + J̇ q̇  →  q̈ = J⁻¹ (ẍ − J̇ q̇), burada
ẍ − J̇ q̇ = [ax + l1 c1 q̇1² + l2 c12 (q̇1+q̇2)²;  ay + l1 s1 q̇1² + l2 s12 (q̇1+q̇2)²].

Çember tümüyle erişim alanında (orijine uzaklık 0,365 ile 0,665 m arası, erişim 0,1 ile 0,9 m arası), bu yüzden s2 hiç sıfır olmaz ve J tekil olmaz.

Referans alt sisteminde sinyaller bir vektörde birikir (F = [x y vx vy ax ay q2 q1 dq1 dq2 ddq1 ddq2]); sondaki Selector'lar q_ref = F([8 7]) gibi gereken parçaları ayırır.

---

## 5. Kontrol

### Mod 1: hesaplanmış tork + PID (varsayılan)

τ = M̂(q) v + Ĉ(q,q̇) q̇ + Ĝ(q) + B̂ q̇,  v = q̈_ref + Kd ė + Kp e + Ki ∫e,  e = q_ref − q

Model tam doğruysa M̂ = M, ... olur ve hareket denklemine konunca q̈ = v kalır. Bu da her eklem için
ë + Kd ė + Kp e + Ki ∫e = 0
demektir. Bir kez türev alınca karakteristik denklem s³ + Kd s² + Kp s + Ki = 0. Üç kutbu da −wn'ye koymak için (s + wn)³ = s³ + 3wn s² + 3wn² s + wn³ ile eşleştirilir:

**Kd = 3 wn, Kp = 3 wn², Ki = wn³.**  wn = 10 rad/s için Kd = 30, Kp = 300, Ki = 1000.

Neden integral? Uçtaki yük kontrolcüde yok, bu yüzden q̈ = v tam tutmaz. Hatanın büyük kısmı yavaş değişen bir bozucu gibi davranır ve integral bunu siler. İntegratörün çıkışı ±`ei_max` = 0,5 ile sınırlı (anti-windup): başta hata büyükken integral şişmesin diye.

### Mod 2: PD + yerçekimi kompanzasyonu

τ = Kp_pd e + Kd_pd ė + G(q)

Daha basit, modelin yalnızca G kısmını kullanır. Sabit hedefe kararlı gider, ama hareketli yörüngede kalıcı takip hatası bırakır. Karşılaştırma için konuldu.

---

## 6. Sonuçlar (dosyanın kendisinden simülasyon, uçta 0,2 kg yük)

| Mod | t > 4 s en büyük eklem hatası | t > 4 s en büyük uç nokta hatası |
|---|---|---|
| 1: hesaplanmış tork + PID | 0,45° | 3,1 mm |
| 2: PD + yerçekimi | 0,65° | 10,9 mm |
| 1, yük yok (`m_yuk = 0`) | ~0 | ~0 |
| 2, yük yok | 0,14° | 1,1 mm |

Tork yalnızca kalkışta, başlangıç pozu referanstan farklı olduğu için kısa bir an 25 N·m sınırına değiyor. Yarım saniyeden sonra iki modda da τ1 yaklaşık 1,2 ile 6 N·m, τ2 yaklaşık 1,2 ile 2,2 N·m arasında kalıyor. Grafikler: `sonuc_mod1.png`, `sonuc_mod2.png`.

---

## 7. Denemeye değer değişiklikler (InitFcn içinde)

- `kontrol_modu = 2;` iki kontrolcüyü karşılaştır.
- `m_yuk = 0;` model birebir bilinirse mod 1'de hata sıfıra iner; `m_yuk = 0.5;` ile zorlaştır.
- `wn = 5;` veya `wn = 20;` daha yumuşak ya da daha sert kontrol; tork grafiğini izle.
- `tau_max = 8;` motor sınırı daralınca kalkışta doyma uzar.
- `T_tur = 2;` daha hızlı çember, Coriolis terimi büyür.
- `dirsek = 1;` dirsek aşağı çözüm (q0'ı da buna uygun seç, örneğin `q0 = [0; 1.2]`).

Simülasyon ayarları: ode45, durma zamanı 12 s, en büyük adım 1 ms, bağıl tolerans 1e-6.

---

## 8. Klasördeki diğer dosyalar

- `dogrulama/` : modeli üreten ve kontrol eden Python dosyaları (bilgi için; MATLAB tarafında gerekmez) ; alt sistemlerin yerleşim önizlemeleri `media/` içinde.

---

## 9. CAD parçalı Simscape Multibody sürümü (`simscape_cad/robot_kol_2dof_cad.slx`)

Bu sürümde kolun kendisi 3B CAD parçalarından oluşuyor ve Simscape Multibody'de hareket ediyor. Referans yörünge, kontrolcü, tork sınırı, ileri kinematik, Scope'lar ve `kayit` değişkeni ilk modelle aynı. Değişen tek şey "Robot Kolu" alt sistemi: Fcn bloklarıyla yazılmış M(q), C, G denklemleri yerine, Simscape Multibody bu denklemleri CAD gövdelerinden kendisi kuruyor.

**Gereken ürünler:** Simulink, Simscape, Simscape Multibody (öğrenci sürümünde üçü de var).

### 9.1 Nasıl açılır

1. Repoyu indir (Code > Download ZIP) ya da `simulink/simscape_cad/` klasörünü olduğu gibi kopyala. `.slx` ile altı `.stl` dosyası (taban, motor1, kol1, motor2, kol2, yuk) **aynı klasörde** olmalı.
2. MATLAB'de o klasöre geç (Current Folder) ve `open_system('robot_kol_2dof_cad.slx')` yaz, ya da dosyaya çift tıkla.
3. **Run.** Mechanics Explorer penceresi açılır ve kol çemberi çizerken 3B görünür. Simülasyon bitince ilk modeldeki sonuç penceresi yine açılır.

InitFcn modelin bulunduğu klasörü MATLAB yoluna ekliyor (`addpath`), bu yüzden STL'ler başka bir klasörden çalıştırınca da bulunmalı. Yine de "file not found / kol1.stl" gibi bir hata alırsan Current Folder'ı modelin klasörü yap ve tekrar çalıştır.

### 9.2 Gövde zinciri (Robot Kolu alt sistemi)

Her parça kendi koordinat sisteminde çizildi: eklem ekseni +z, bağlantı +x yönünde. Dünya'da yerçekimi −y yönünde (Mechanism Configuration: `[0 -g 0]`), kol xy düzleminde hareket ediyor; yani ilk modeldeki düzlemle birebir aynı.

```
World ─ Taban ─ Motor 1 ─ Eklem 1 (omuz, q1, tork girişli)
                              └─ kol1 ─ Motor 2 ─ öteleme x = l1 ─ Eklem 2 (dirsek, q2, tork girişli)
                                                                       └─ kol2 ─ öteleme x = l2 ─ Uçtaki yük
```

| Gövde | CAD dosyası | Kütle | Kütle merkezi (gövde çerçevesinde) | Atalet [Ixx Iyy Izz] |
|---|---|---|---|---|
| 1. bağlantı | `kol1.stl` | `m1` = 1 kg | `[lc1 0 0]` = 0,25 m | `[1e-5 I1 I1]` |
| 2. bağlantı (yük dahil) | `kol2.stl` | `m2g` = 1,0 kg | `[lc2g 0 0]` = 0,24 m | `[1e-5 I2g I2g]` |
| Taban, Motor 1, Motor 2, Uçtaki yük | ilgili `.stl` | `m_gorsel` = 1e-6 kg | 0 | `I_gorsel` |

Neden kütleyi CAD hacminden almadım: CAD'den hesaplasaydım (alüminyumla kol1 ≈ 1,4 kg), sonuçlar türettiğimiz denklemlerden ve ilk modelden farklı çıkardı, karşılaştırma yapılamazdı. Bu yüzden kütle ve atalet InitFcn'deki aynı parametrelerden geliyor: m2g, lc2g, I2g, 2.8 bölümündeki paralel eksen teoremiyle 0,2 kg yükü 2. bağlantıya ekliyor. Motor gövdeleri, taban ve yük kutusu yalnızca görünüm için var (neredeyse sıfır kütle), yükün kütlesi zaten `m2g` içinde. Böylece Simscape'in kurduğu dinamik, 2. bölümdeki M(q) q̈ + C q̇ + G + B q̇ = τ denkleminin aynısı oluyor. İstersen gövdelerin `Mass` alanına başka değer yazarak CAD'e daha gerçekçi kütle verebilirsin; kontrolcü yine `m1, m2, l1, l2` ile hesap yaptığı için bu, kontrolcünün bilmediği bir model hatası gibi davranır.

Eklemlerde:
- **Actuation > Torque: Provided by Input.** Kontrolcünün torku Simulink-PS Converter (birim N·m) ile eklemin `t` portuna giriyor.
- **Sensing: Position, Velocity.** `q` ve `w` portları PS-Simulink Converter ile (rad, rad/s) Mux'a, oradan alt sistemin `q` ve `dq` çıkışlarına gidiyor.
- **Internal Mechanics > Damping:** `b1`, `b2` (0,1 N·m·s/rad), ilk modeldeki B matrisiyle aynı.
- **State Targets:** başlangıç açısı `q0(k)`, başlangıç hızı `dq0(k)`, öncelik High.

Çözücü: Simscape için ode23t (fiziksel ağ içeren modellerde önerilen sert çözücü), en büyük adım 1 ms, bağıl tolerans 1e-6, durma zamanı 12 s.

### 9.3 Kontrol sonuçları

.slx dosyasını okuyup Multibody alt sistemini kendi bağlantılarından yeniden kuran bağımsız bir simülasyon yazdım: gövde zincirini World'den başlayıp eklemlere doğru izliyor, her gövdenin kütle ve ataletinden M(q) = Σ (m Jvᵀ Jv + Jωᵀ R I Rᵀ Jω) ve G(q) matrislerini sayısal olarak kuruyor, C terimini M'nin türevlerinden (Christoffel) çıkarıyor. Yani Fcn denklemlerini değil, bloklara yazılmış kütleleri, ötelemeleri ve eklem bağlantılarını kullanıyor.

| Mod | t > 4 s en büyük eklem hatası | t > 4 s en büyük uç nokta hatası | En büyük tork |
|---|---|---|---|
| 1: hesaplanmış tork + PID | 0,45° | 3,1 mm | 25 N·m (yalnızca kalkışta, sınırda) |
| 2: PD + yerçekimi | 0,65° | 10,9 mm | 25 N·m (yalnızca kalkışta, sınırda) |

Bu sonuçlar ilk modelin (Fcn denklemleri) sonuçlarıyla aynı çıktı: iki modelin kayıtları arasındaki en büyük fark tork sütunlarında yaklaşık 1e-5 N·m, açılarda 3e-7 rad. Bu da gövde zincirinin, kütle merkezlerinin ve eklem yönlerinin doğru bağlandığını gösteriyor.

> **Doğrulama notu:** Simscape Multibody bloklarının XML biçimi (Revolute Joint, File Solid, Rigid Transform, World, Mechanism ve Solver Configuration, dönüştürücüler, fiziksel bağlantı çizgileri) MathWorks'ün R2025a ile kaydettiği örnek modellerden alındı; bağlantılar ve her portun tek bir ağa bağlı olduğu kontrol edildi. Simscape'te açarken bir uyarı çıkarsa en olası iki neden: üç ve daha fazla bloğu birleştiren fiziksel bağlantı çizgileri ve STL dosyalarının bulunamaması (9.1'e bak).

### 9.4 CAD dosyaları

`simscape_cad/` içinde:
- `taban.stl`, `motor1.stl`, `kol1.stl`, `motor2.stl`, `kol2.stl`, `yuk.stl`: modelin kullandığı görsel geometri (birim mm).
- Aynı parçaların `.step` sürümleri ve `robot_kol_montaj.step` (q0 pozunda, renkli montaj). SolidWorks, Fusion veya Onshape'te açıp değiştirebilirsin. Değiştirdiğin parçayı aynı adla STL olarak dışa aktarırsan model yeni geometriyi kullanır. Parçanın çerçevesini (eklem ekseni z, bağlantı +x) korumayı unutma.
- `media/cad_onizleme.png`: parçaların q0 pozundaki görünümü.

Ölçüler: 1. bağlantı eksenler arası 500 mm, 60 mm genişlik, 20 mm kalınlık, üç hafifletme yuvası. 2. bağlantı eksenler arası 400 mm, 16 mm kalınlık, ucunda iki parmaklı tutucu. Motorlar silindirik gövde ve flanşla gösterildi. Taban, 320 mm kare plaka, kolon ve takviye kaburgasından oluşuyor.

Modeli ve CAD parçalarını üreten Python dosyaları `dogrulama/` içinde (`cad_parts.py`, `mb_plant.py`, `build_model.py`). README'deki animasyonlar `dogrulama/anim.py` ile simülasyon kaydından çizildi.
