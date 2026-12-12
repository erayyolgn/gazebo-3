# GÖREV: "RENK AVCISI — SIRA YOK & PID İLE MERKEZLE"
*(ArduCopter SITL + Gazebo Harmonic + GStreamer + OpenCV + `MAV_FRAME_BODY_NED` Gövde Hız PID)*

Bu proje, **ArduCopter SITL** ve **Gazebo Harmonic** ortamında `iris_with_gimbal` dronu ile önceden hedef sırası veya koordinatı bilmeden (`Sıra YOK`) saha taraması yapan, renk **ve** şekil eşleşmesiyle yanıltıcıları eleyen, hedefleri **X ve Y eksenlerinde iki ayrı PID kontrolcü (`MAV_FRAME_BODY_NED`)** ile görüntü merkezine oturtarak **dokun-ve-kalk (touch-and-go)** inişi gerçekleştiren ve görev sonunda/süre dolduğunda bağımsız `RTL` ile eve dönen otonom uçuş yazılımıdır.

---

## Teslim Klasörü Yapısı

```text
renk-avcisi-gazebo/
├── renk_avcisi.py                           # Ana görev yazılımı (PID + MAV_FRAME_BODY_NED + Bağımsız RTL)
├── pid_ayar_testi.py                        # Bölüm 3: 5m mesafe / 5m irtifa 6 setlik deneysel PID ölçüm & grafik aracı
├── PID_ANALIZ_RAPORU.md                     # Bölüm 3 & 4: PID kazanç tablosu, grafikler, P vs PID karşılaştırması
├── CANLI_SINAV_REHBERI.md                   # Metod sözlüğü, zihin haritası ve canlı sınav tek-satır değişim rehberi
├── zihin_haritasi.html                      # Tarayıcıda açılabilen renkli zihin haritası & canlı PID simülatörü
├── RTL_DOGRULAMA_NOTU.md                    # RTL 30m hatası analizi ve 15m ölçüm doğrulaması
├── pid_analiz/
│   ├── csv/                                 # 6 PID kazanç setinin (zaman, hata_x, hata_y, P, I, D, çıkış) CSV'leri
│   └── grafikler/                           # Her setin hata-zaman grafiği + ortak karşılaştırma + P vs PID grafiği
├── test_senaryolari/
│   ├── pid_senaryo_A/                       # Bölüm 4: PID ile Senaryo A (ucus_kayitlari.csv + konsol_logu.txt)
│   ├── pid_senaryo_C/                       # Bölüm 4: PID ile Senaryo C (ucus_kayitlari.csv + konsol_logu.txt)
│   ├── pid_sure_dolma_40sn/                 # 40 sn süre dolma -> bağımsız RTL eve dönüş testi
│   └── senaryo_{A,B,C,D}/                   # Önceki P kontrolcü referans uçuş kayıtları
└── videolar/
    ├── ham_kamera.mp4
    └── isaretli_kamera.mp4
```

---

## 1. Bölüm 2 & 3 Özeti — PID Kazanç Ayarlama Tablosu (`5 m` Mesafe, `5 m` İrtifa)

Detaylı açıklamalar ve tüm tekil grafikler için: **[`PID_ANALIZ_RAPORU.md`](PID_ANALIZ_RAPORU.md)**

| Set | Kazançlar (`[Kp, Ki, Kd]`) | Merkeze Oturma Süresi | Aşma (`px`) | Son Hata (`px`) |
| :---: | :--- | :---: | :---: | :---: |
| **Set 1** | `[0.0045, 0.0, 0.0]` *(Düşük Saf P)* | `10.35 sn` | `12.0 px` | `9.8 px` |
| **Set 2** | `[0.0120, 0.0, 0.0]` *(Orta Saf P)* | `3.85 sn` | `15.9 px` | `0.3 px` |
| **Set 3** | `[0.0260, 0.0, 0.0]` *(Salınım Sınırı Saf P)* | `2.85 sn` *(Salınımlı)* | **`54.8 px`** | `0.8 px` |
| **Set 4** | `[0.0100, 0.0, 0.0018]` *(Kp Geri Çekildi + Kd)* | `4.77 sn` | `0.7 px` | `0.5 px` |
| **Set 5** | `[0.0090, 0.0, 0.0032]` *(Güçlü Kd Sönümleme)* | `5.47 sn` | `0.8 px` | `0.7 px` |
| **Set 6 (Seçilen)** | **`[0.0090, 0.00002, 0.0032]`** *(Tam PID)* | **`5.46 sn`** | **`1.0 px`** | **`0.7 px`** |

![6 Set PID Karşılaştırması](pid_analiz/grafikler/tum_setler_karsilastirma.png)

---

## 2. Bölüm 4 Özeti — Senaryo A ve Senaryo C: Eski P vs Yeni PID

| Senaryo & Hedef | SDF Konumu `(K, D)` | Eski P Hatası (`m`) | **Yeni PID Hatası (`m`)** | Kriter (`<= 0.30 m`) | Eski P Süresi | **Yeni PID Süresi** |
| :--- | :---: | :---: | :---: | :---: | :---: | :---: |
| **Senaryo A — `kirmizi_ucgen`** | `(-12.0, -14.0)` | `0.010 m` | **`0.128 m`** | **GEÇTİ** | `16.50 sn` | **`28.33 sn`** |
| **Senaryo A — `mavi_altigen`** | `(+12.0, +12.0)` | `0.028 m` | **`0.022 m`** | **GEÇTİ** | `16.50 sn` | **`26.17 sn`** |
| **Senaryo C — `kirmizi_ucgen`** | `(+1.8, +2.2)` | `0.032 m` | **`0.092 m`** | **GEÇTİ** | `15.00 sn` | **`20.55 sn`** |
| **Senaryo C — `mavi_altigen`** | `(+5.5, -7.5)` | `0.028 m` | **`0.038 m`** | **GEÇTİ** | `17.51 sn` | **`27.42 sn`** |

![Eski P vs Yeni PID](pid_analiz/grafikler/p_vs_pid_inis_karsilastirma.png)

---

## 3. Uygulanan Mimari ve Güvenlik Kuralları

- **Yarışma Standardı `PID` Sınıfı:** `kp, ki, kd, integral_siniri, cikis_siniri` alanları, `guncelle(hata, simdi)` ve `sifirla()` metotları; `dt` `[0.001, 0.25]` sn sınırlı, ilk örnekte `I = D = 0`, anti-windup integral ve çıkış kesmeli.
- **`MAV_FRAME_BODY_NED` Gövde Hız Kontrolü:** `ileri = (-1) * pid_y.guncelle(hata_y, simdi)` ve `sag = (+1) * pid_x.guncelle(hata_x, simdi)`. Yeni hedefe kilitlenince ve hedef kaybolunca her iki PID de sıfırlanır.
- **Dikeyde PID Yok:** Hata `MERKEZ_TOLERANS_PX` (`28 px`) içinde art arda `MERKEZ_SABIT_KARE` (`5`) kare kaldığında kademeli sabit hızla alçalınır, aksi halde irtifa tutulur (`vz = 0`).
- **Bağımsız `eve_don()` ve Uçuş Güvenliği:** `40 sn` veya `300 sn` görev süresi dolduğunda bile `eve_don()` kendi bağımsız timeout'larıyla çalışır ve `RTL` komutunu parametre okumalarından **önce** gönderir. Başlangıçta drone zaten `ARM` veya havadaysa motorlara müdahale edilmez (zorla disarm ve otopilot reboot yoktur).
