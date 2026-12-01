# Öğrenme Tabanlı (YSA + Diferansiyel Evrim) Parametre Optimizasyonu ile Endüstriyel Robot Kolların Kinematik Kalibrasyonu

**Yüksek Lisans Tezi** · Hazal Kara · Ondokuz Mayıs Üniversitesi, Elektrik-Elektronik Mühendisliği ABD · 2026
Danışman: Dr. Öğr. Üyesi İdris Sancaktar · YÖK Ulusal Tez Merkezi, Tez No: **1034222**

Bu çalışma, TÜBİTAK 1501 programı kapsamında desteklenen 3240668 numaralı "Tarım Seraları için Otonom Sebze Hasat ve Budama Robotu" projesi ile desteklenmiştir.

## Amaç

Üretim toleransları ve montaj hataları, endüstriyel robot kolların nominal Denavit-Hartenberg (DH) parametreleri ile gerçek mekanik yapıları arasında sapmalara ve uç işlevcide konum hatalarına yol açar. Bu tezde, yapay sinir ağı (YSA) ile Diferansiyel Evrim (DE) algoritmasını birleştiren hibrit bir kinematik kalibrasyon yöntemiyle bu sapmaların belirlenmesi ve konum hatasının azaltılması amaçlanmıştır.

## Yöntem

<p align="center">
  <img src="docs/images/genel_akis.png" width="75%" alt="Genel akış şeması">
</p>

- **Veri:** UR5 robot kolu için Latin Hiperküp Örnekleme ile 19.186 geçerli eklem konfigürasyonu üretilmiş, gerçek konumlara σ = 0,02 mm Gauss ölçüm gürültüsü eklenmiştir.
- **YSA:** MLP (6–10–10–3, tanh, L-BFGS), eklem açılarından nominal ve gerçek konum arasındaki hata vektörünü ($`\Delta \hat{P}`$) öğrenir.
- **DE:** Beş DH parametresindeki sapma ($`\Delta d_1, \Delta d_2, \Delta a_3, \Delta a_4, \Delta d_5`$), ±5 mm sınır içinde *best1bin* stratejisiyle, YSA'nın tahmin ettiği hedef konumlara en yakın ileri kinematiği verecek şekilde aranır:

```math
\Delta p^{*} = \arg\min_{\Delta p} \sum_{i=1}^{N} \left\lVert FK(Q_i;\, p_{nom} + \Delta p) - \big(FK(Q_i;\, p_{nom}) + \Delta\hat{P}_i\big) \right\rVert_2
```

<p align="center">
  <img src="docs/images/veri_uretim_akisi.png" width="45%" alt="Veri üretim akış şeması">
</p>

## Sonuçlar

Önerilen yöntem, 3B konum hatasını (RMSE) **2,8653 mm'den 1,0718 mm'ye** indirerek **%62,60** iyileşme sağlamıştır. Kalibrasyon sonrası hatalar, 87 bağımsız test kümesinde 1,0–1,2 mm bandında kararlı biçimde kümelenmiştir. Hibrit yapı, yalnızca DE (1,80 mm) ve yalnızca YSA (1,42 mm) yapılandırmalarından daha iyi sonuç vermiştir.

| Eksen | Öncesi RMSE (mm) | Sonrası RMSE (mm) | İyileşme |
|---|---|---|---|
| X | 1,5615 | 0,5401 | %65,42 |
| Y | 1,7142 | 0,5305 | %69,06 |
| Z | 1,6833 | 0,7587 | %54,91 |
| **3B** | **2,8653** | **1,0718** | **%62,60** |

<p align="center">
  <img src="docs/images/rmse_eksen.png" width="48%" alt="Eksen bazlı RMSE">
  <img src="docs/images/dh_kayma.png" width="48%" alt="DH parametre kaymaları">
</p>
<p align="center">
  <img src="docs/images/ablasyon.png" width="48%" alt="Ablasyon analizi">
  <img src="docs/images/dh_tahmin_dagilimi.png" width="48%" alt="87 test kümesinde DH tahmin dağılımı">
</p>

## Yayın ve Atıf

Tezin tam metnine [YÖK Ulusal Tez Merkezi](https://tez.yok.gov.tr/UlusalTezMerkezi/) üzerinden **1034222** numarasıyla erişilebilir.

**İlgili yayın:** Kara, H., & Sancaktar, İ. (2025). *Reduction of Forward Kinematic Errors Arising from Nominal DH Parameters of a 6-Axis Robotic Arm Using Artificial Neural Networks.* 18th International İstanbul Scientific Research Congress Proceedings Book, Vol. 3. ISBN: 978-9952-610-19-2. [https://doi.org/10.30546/19023.978-9952-610-19-2.2025.5114](https://doi.org/10.30546/19023.978-9952-610-19-2.2025.5114)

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
