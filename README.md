# Öğrenme Tabanlı (YSA + Diferansiyel Evrim) Parametre Optimizasyonu ile Endüstriyel Robot Kolların Kinematik Kalibrasyonu

**Yüksek Lisans Tezi** · Hazal Kara · Ondokuz Mayıs Üniversitesi, Lisansüstü Eğitim Enstitüsü, Elektrik-Elektronik Mühendisliği ABD · 2026
Danışman: Dr. Öğr. Üyesi İdris Sancaktar · YÖK Ulusal Tez Merkezi, Tez No: **1034222**

Bu çalışma, TÜBİTAK 1501 programı kapsamında desteklenen 3240668 numaralı "Tarım Seraları için Otonom Sebze Hasat ve Budama Robotu" projesi ile desteklenmiştir.

## Özet

Üretim toleransları, montaj hataları ve bağlantı elemanlarındaki geometrik sapmalar, endüstriyel robot kolların nominal kinematik modelleri ile gerçek mekanik yapıları arasında farklılıklar oluşturur ve bu farklılıklar uç işlevcide birikimli konumlandırma hatalarına yol açar. Bu tezde, söz konusu hataları azaltmak için öğrenme tabanlı ve optimizasyon temelli bileşenleri birleştiren **hibrit bir kinematik kalibrasyon yöntemi** önerilmiştir.

Önerilen yaklaşımda Çok Katmanlı Algılayıcı (MLP) mimarisindeki yapay sinir ağı, eklem açılarına karşılık gelen nominal ve gerçek uç işlevci konumları arasındaki sistematik hata örüntüsünü öğrenir; **Diferansiyel Evrim (DE)** algoritması ise öğrenilen bu bilgiyi rehber alarak Denavit-Hartenberg (DH) parametrelerine ait en uygun düzeltmeleri belirler. Yöntem UR5 robot kolu üzerinde benzetim ortamında değerlendirilmiş; 19.186 konfigürasyon kullanılmış ve çözümün kararlılığı 87 bağımsız test kümesinde sınanmıştır.

| Metrik | Kalibrasyon öncesi | Kalibrasyon sonrası | İyileşme |
|---|---|---|---|
| 3B konum hatası (RMSE) | 2,8653 mm | **1,0718 mm** | **%62,60** (~2,7×) |
| DH parametre ortalama mutlak tahmin hatası | — | 0,3098 mm | — |

**Anahtar sözcükler:** kinematik kalibrasyon, endüstriyel robot, yapay sinir ağı, diferansiyel evrim, Denavit-Hartenberg parametreleri

## Yöntem

Çevrimdışı (*offline*) kalibrasyon mimarisi iki aşamadan oluşur: (i) gürültülü ölçümlerdeki karakteristik hata örüntüsünün YSA ile öğrenilmesi, (ii) bu hata profili rehberliğinde robotun matematiksel modelindeki eksen bazlı fiziksel sapmaların DE ile optimize edilmesi.

<p align="center">
  <img src="docs/images/genel_akis.png" width="80%" alt="Tez çalışması genel akış şeması">
</p>
<p align="center"><i>Şekil 1. Tez çalışmasının genel akış şeması</i></p>

### 1. Kinematik Modelleme

DH yöntemine göre her eklem üzerine yerel bir koordinat sistemi yerleştirilir ve ardışık koordinat sistemleri arasındaki homojen dönüşüm, bağlantı uzunluğu $`a_i`$, burulma açısı $`\alpha_i`$, bağlantı ofseti $`d_i`$ ve eklem açısı $`\theta_i`$ ile tanımlanır:

```math
{}^{i-1}T_i =
\begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0 & \sin\alpha_i & \cos\alpha_i & d_i \\
0 & 0 & 0 & 1
\end{bmatrix} \qquad\qquad (1)
```

Ardışık dönüşüm matrislerinin çarpımı, uç işlevcinin tabana göre konum ve yönelimini verir:

```math
{}^{0}T_6 = {}^{0}T_1\,{}^{1}T_2\,{}^{2}T_3\,{}^{3}T_4\,{}^{4}T_5\,{}^{5}T_6 =
\begin{bmatrix}
n_x & o_x & a_x & p_x \\
n_y & o_y & a_y & p_y \\
n_z & o_z & a_z & p_z \\
0 & 0 & 0 & 1
\end{bmatrix} \qquad\qquad (2)
```

| Eklem $`i`$ | $`a_i`$ (mm) | $`\alpha_i`$ (rad) | $`d_i`$ (mm) | $`\theta_i`$ |
|---|---|---|---|---|
| 1 | 0 | $`\pi/2`$ | $`d_1`$ | $`\theta_1`$ |
| 2 | $`-a_2`$ | 0 | 0 | $`\theta_2`$ |
| 3 | $`-a_3`$ | 0 | 0 | $`\theta_3`$ |
| 4 | 0 | $`\pi/2`$ | $`d_4`$ | $`\theta_4`$ |
| 5 | 0 | $`-\pi/2`$ | $`d_5`$ | $`\theta_5`$ |
| 6 | 0 | 0 | $`d_6`$ | $`\theta_6`$ |

<p align="center"><i>Tablo 1. UR5 robot kolunun DH parametreleri</i></p>

Optimizasyon döngüsünde, konuma en baskın katkıyı yapan beş DH parametresi ($`d_1, d_2, a_3, a_4, d_5`$) cinsinden analitik olarak türetilmiş kapalı form ileri kinematik alt modeli kullanılmıştır:

```math
p_x = -d_5\cos q_1 \sin(q_2+q_3+q_4) - a_4\cos q_1 \sin(q_2+q_3) - a_3\cos q_1 \sin q_2 + d_2\sin q_1 \qquad\qquad (3)
```

```math
p_y = -d_5\sin q_1 \sin(q_2+q_3+q_4) - a_4\sin q_1 \sin(q_2+q_3) - a_3\sin q_1 \sin q_2 - d_2\cos q_1 \qquad\qquad (4)
```

```math
p_z = d_5\cos(q_2+q_3+q_4) + a_4\cos(q_2+q_3) + a_3\cos q_2 + d_1 \qquad\qquad (5)
```

### 2. Veri Üretimi

Eklem uzayı, klasik rastgele örneklemedeki yerel kümelenmeleri önlemek için **Latin Hiperküp Örnekleme (LHS)** ile her eklemin mekanik sınırları içinde homojen biçimde taranmıştır. Üretilen 19.200 konfigürasyon çarpışma kontrolünden geçirilmiş ve fiziksel olarak imkânsız durumlar ayıklanarak **19.186 geçerli konfigürasyon** elde edilmiştir. Sıralama yanlılığını önlemek ve tekrarlanabilirliği sağlamak için veri seti sabit bir tohum (*seed*) ile karıştırılmıştır.

Her konfigürasyon için nominal DH parametreleriyle $`P_{nom}`$, gerçek sistemi temsil eden hedef DH parametreleriyle $`P_{gerçek,saf}`$ konumları hesaplanmış; dış ölçüm sistemlerinin belirsizliğini temsil etmek amacıyla gerçek konumlara Gauss gürültüsü eklenmiştir:

```math
P_{gerçek} = P_{gerçek,saf} + \mathcal{N}(0, \sigma^2), \qquad \sigma = 0{,}02\ \text{mm} \qquad\qquad (6)
```

<p align="center">
  <img src="docs/images/veri_uretim_akisi.png" width="55%" alt="Veri üretim algoritması akış şeması">
</p>
<p align="center"><i>Şekil 2. Veri üretim algoritmasının akış şeması</i></p>

### 3. YSA ile Hata Örüntüsünün Öğrenilmesi

Ağın girdisi eklem açısı konfigürasyonu $`Q_i`$, hedefi ise nominal ve gürültülü gerçek konumlar arasındaki fark vektörüdür ($`\Delta P_i = P_{gerçek,i} - P_{nom,i}`$). Giriş ve çıkışlar Min-Max yöntemiyle $`[-1, 1]`$ aralığına ölçeklenmiştir:

```math
x_{norm} = 2\,\frac{x - x_{min}}{x_{max} - x_{min}} - 1 \qquad\qquad (7)
```

Ağ, 6 nöronlu giriş katmanı (eklem açıları), *tanh* aktivasyonlu ve 10'ar nöronlu iki gizli katman ile 3 nöronlu çıkış katmanından ($`\Delta P_x, \Delta P_y, \Delta P_z`$) oluşan bir MLP'dir. Ağırlıklar, ortalama karesel hatayı en küçükleyecek şekilde L-BFGS algoritmasıyla güncellenmiştir:

```math
\mathcal{L} = \frac{1}{N}\sum_{i=1}^{N}\left\lVert \Delta P_i - \Delta\hat{P}_i \right\rVert^2 \qquad\qquad (8)
```

| Hiperparametre | Değer |
|---|---|
| Gizli katman sayısı / nöron sayısı | 2 / 10 |
| Aktivasyon fonksiyonu | tanh |
| Optimizasyon algoritması | L-BFGS |
| Maksimum iterasyon | 3.000 |
| Yakınsama toleransı | 1×10⁻⁸ |
| Giriş / çıkış ölçekleme | Min-Max [−1, 1] |

### 4. Diferansiyel Evrim ile DH Parametre Kalibrasyonu

Beş DH parametresindeki sapma vektörü $`\Delta p = [\Delta d_1, \Delta d_2, \Delta a_3, \Delta a_4, \Delta d_5]`$, her parametre için ±5 mm sınır içinde aranır. Kalibre edilmiş parametre vektörü:

```math
p_{kal} = p_{nom} + \Delta p^{*} \qquad\qquad (9)
```

YSA'nın her konfigürasyon için tahmin ettiği hata, DE için hedef konumu tanımlar:

```math
P_{hedef,i} = FK(Q_i;\, p_{nom}) + \Delta\hat{P}_i \qquad\qquad (10)
```

Maliyet fonksiyonu, aday DH parametreleriyle hesaplanan konumlar ile hedef konumlar arasındaki toplam Öklid uzaklığıdır:

```math
f(\Delta p) = \sum_{i=1}^{N}\left\lVert FK(Q_i;\, p_{nom} + \Delta p) - P_{hedef,i} \right\rVert_2 \qquad\qquad (11)
```

DE, *best1bin* stratejisinde her nesilde mevcut en iyi çözüm $`x_{best}`$ etrafında mutasyon ve binom çaprazlama ile aday vektörler üretir; daha düşük maliyetli aday bir sonraki nesle aktarılır:

```math
v_i = x_{best} + F\,(x_{r_1} - x_{r_2}), \qquad
u_{i,j} =
\begin{cases}
v_{i,j}, & \text{rand}_j \le CR \ \text{veya}\ j = j_{rand} \\
x_{i,j}, & \text{aksi halde}
\end{cases} \qquad\qquad (12)
```

| DE parametresi | Değer |
|---|---|
| Strateji | best1bin |
| Maksimum iterasyon | 150 |
| Popülasyon büyüklüğü | 15 |
| Yakınsama toleransı | 1×10⁻⁷ |
| Arama sınırı (her parametre) | ±5 mm |

## Bulgular

### Parametre Tahmini

| Parametre | Nominal (mm) | Tahmin (mm) | Gerçek (mm) | Tahmin hatası (mm) |
|---|---|---|---|---|
| $`d_1`$ | 89,159 | 88,7532 | 88,81 | 0,0568 |
| $`d_2`$ | 109,15 | 107,4979 | 107,5 | **0,0021** |
| $`a_3`$ | 425 | 426,1791 | 427 | 0,8209 |
| $`a_4`$ | 392,25 | 392,4657 | 392,4788 | 0,0131 |
| $`d_5`$ | 90,3 | 90,6439 | 91,3 | 0,6561 |

$`d_1`$, $`d_2`$ ve $`a_4`$ milimetrenin yüzde biri mertebesinde kestirilmiş; algoritma tüm parametrelerde sapmanın yönünü doğru belirlemiştir. $`a_3`$ ve $`d_5`$'teki görece yüksek hata, bu iki parametrenin birden fazla eklemde konuma katkı yapmasından kaynaklanan kısmi kolineariteye (parametre etkileşimine) bağlanmaktadır.

<p align="center">
  <img src="docs/images/dh_kayma.png" width="70%" alt="DH parametre kaymaları: gerçek ve tahmin">
</p>
<p align="center"><i>Şekil 3. DH parametrelerinde gerçek ve YSA + DE ile tahmin edilen kaymalar</i></p>

### Uç İşlevci Konum Doğruluğu

Rastgele seçilen 200 test konfigürasyonunda konum hatası eksen bazlı ve üç boyutlu RMSE ile değerlendirilmiştir:

```math
\text{RMSE}_{3B} = \sqrt{\frac{1}{N}\sum_{i=1}^{N}\left\lVert P_{gerçek,i} - \hat{P}_i \right\rVert^2} \qquad\qquad (13)
```

| Eksen | Öncesi RMSE (mm) | Sonrası RMSE (mm) | İyileşme | Azalma faktörü |
|---|---|---|---|---|
| X | 1,5615 | 0,5401 | %65,42 | ~2,9× |
| Y | 1,7142 | 0,5305 | %69,06 | ~3,2× |
| Z | 1,6833 | 0,7587 | %54,91 | ~2,2× |
| **3B** | **2,8653** | **1,0718** | **%62,60** | **~2,7×** |

<p align="center">
  <img src="docs/images/rmse_eksen.png" width="70%" alt="Eksen bazlı RMSE karşılaştırması">
</p>
<p align="center"><i>Şekil 4. Kalibrasyon öncesi ve sonrası eksen bazlı RMSE değerleri</i></p>

### Tutarlılık ve Tekrarlanabilirlik

Yöntemin örneklem seçimine duyarlılığı, 87 farklı rastgele tohumla oluşturulan bağımsız test kümelerinde incelenmiştir. Kalibrasyon sonrası 3B RMSE değerlerinin büyük çoğunluğu 1,0–1,2 mm bandında kümelenmiştir. $`d_1`$, $`d_2`$ ve $`a_4`$ tahminlerinin dağılımı dar; $`a_3`$ ve $`d_5`$'inki ise maliyet yüzeyindeki "sırt" (*ridge*) yapısı nedeniyle daha geniştir.

<p align="center">
  <img src="docs/images/dh_tahmin_dagilimi.png" width="60%" alt="87 test kümesinde DH parametre tahmin dağılımı">
</p>
<p align="center"><i>Şekil 5. 87 test kümesi genelinde DH parametre kayma tahminlerinin dağılımı</i></p>

### Bileşen Katkı (Ablasyon) Analizi

| Yapılandırma | 3B RMSE (mm) | İyileşme |
|---|---|---|
| Nominal (kalibrasyonsuz) | 2,8653 | — |
| Yalnızca DE | 1,80 | ~%37,2 |
| Yalnızca YSA | 1,42 | ~%50,4 |
| **YSA + DE (önerilen)** | **1,0718** | **%62,60** |

<p align="center">
  <img src="docs/images/ablasyon.png" width="70%" alt="Ablasyon analizi">
</p>
<p align="center"><i>Şekil 6. Hibrit yapının bileşenlerinin 3B RMSE'ye katkısı</i></p>

Önerilen yöntemin sağladığı %62,60'lık bağıl iyileşme, literatürde Levenberg–Marquardt tabanlı kapalı çevrim yaklaşımlarıyla benzer, hibrit yapay zekâ temelli yöntemlerin bir bölümünün ulaştığı %73–75 bandına ise yakın düzeydedir. Daha yüksek oranlar raporlayan çalışmalar, geometrik kalibrasyona ek olarak geometrik olmayan hataları da modellemektedir.

## Sınırlılıklar ve Gelecek Çalışmalar

- Veri seti ve kalibrasyon aynı analitik ileri kinematik model üzerinden yürütüldüğünden sonuçlar iyimser olabilir; yöntemin fiziksel bir UR5 robotu ve lazer izleyici ile deneysel olarak doğrulanması planlanmaktadır.
- Yalnızca beş DH parametresi ele alınmış; bilek eklemlerine ait parametreler ve termal genleşme, elastostatik deformasyon gibi geometrik olmayan hatalar kapsam dışında bırakılmıştır.
- Ölçüm gürültüsü ideal Gauss gürültüsüyle (σ = 0,02 mm) temsil edilmiştir.
- MLP yerine LSTM gibi daha derin mimariler ve paralelleştirilmiş DE stratejileri gelecek çalışmalar olarak önerilmektedir.

## İlgili Yayın

Kara, H., & Sancaktar, İ. (2025). *Reduction of Forward Kinematic Errors Arising from Nominal DH Parameters of a 6-Axis Robotic Arm Using Artificial Neural Networks.* 18th International İstanbul Scientific Research Congress Proceedings Book, Vol. 3. ISBN: 978-9952-610-19-2. [https://doi.org/10.30546/19023.978-9952-610-19-2.2025.5114](https://doi.org/10.30546/19023.978-9952-610-19-2.2025.5114)

## Atıf

Tez metnine [YÖK Ulusal Tez Merkezi](https://tez.yok.gov.tr/UlusalTezMerkezi/) üzerinden **1034222** numarasıyla erişilebilir.

> Kara, H. (2026). *Öğrenme tabanlı (YSA + diferansiyel evrim) parametre optimizasyonu ile endüstriyel robot kolların kinematik kalibrasyonu* (Tez No. 1034222) [Yüksek lisans tezi, Ondokuz Mayıs Üniversitesi]. Ulusal Tez Merkezi.

```bibtex
@mastersthesis{kara2026kinematik,
  author  = {Kara, Hazal},
  title   = {{\"O}{\u{g}}renme Tabanl{\i} (YSA + Diferansiyel Evrim) Parametre Optimizasyonu ile End{\"u}striyel Robot Kollar{\i}n Kinematik Kalibrasyonu},
  school  = {Ondokuz May{\i}s {\"U}niversitesi, Lisans{\"u}st{\"u} E{\u{g}}itim Enstit{\"u}s{\"u}},
  address = {Samsun, T{\"u}rkiye},
  year    = {2026},
  type    = {Y{\"u}ksek Lisans Tezi},
  note    = {YÖK Ulusal Tez Merkezi, Tez No: 1034222}
}

@inproceedings{kara2025reduction,
  author    = {Kara, Hazal and Sancaktar, {\.I}dris},
  title     = {Reduction of Forward Kinematic Errors Arising from Nominal {DH} Parameters of a 6-Axis Robotic Arm Using Artificial Neural Networks},
  booktitle = {18th International {\.I}stanbul Scientific Research Congress Proceedings Book},
  volume    = {3},
  year      = {2025},
  isbn      = {978-9952-610-19-2},
  doi       = {10.30546/19023.978-9952-610-19-2.2025.5114}
}
```

---

**[Hazal Kara](https://github.com/hazalkara)** · Danışman: Dr. Öğr. Üyesi İdris Sancaktar
